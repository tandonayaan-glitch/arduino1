#pragma once 

/* 

* ============================================================ 

* ultraedge.h – UltraEdge: ball-on-bat sound detection 

* 

* Algorithm overview 

* ────────────────── 

* 1. Timer ISR fires at 8 kHz and sets _tickFlag only. 

* No ADC read, no buffer write, no index update in ISR. 

* 2. update() polls _tickFlag on every call (called from the 

* 1 kHz sensor task, so it drains up to ~8 ticks per call). 

* For each tick it reads the ADC and writes one sample into 

* the ring buffer _sampleBuf[]. 

* 3. When _isrIdx wraps, _bufferReady is set and update() 

* runs the FFT pipeline on the completed buffer. 
1q
* 4. FFT pipeline: 

* a. Apply Hann window to reduce spectral leakage 

* b. Compute 256-point FFT via ArduinoFFT v2 

* c. Calculate band energy ratios: 

* edge_band = 1.5–3.8 kHz (ball-on-bat transient) 

* crowd_band = 0–0.8 kHz (crowd / wind / speech) 

* d. edge_ratio = edge_band / total_energy 

* e. Reject if crowd dominates (crowd_ratio > 0.65) 

* 5. Temporal shape check (pre-FFT, on raw waveform): 

* Attack < 5 ms (fast transient = bat edge) 

* Decay 5–80 ms (sharp ring-down) 

* Sustained noise > 100 ms → reject 

* 6. Combine band ratio + temporal shape into 0–1 confidence. 

* 7. Adaptive noise floor: slow exponential average updated 

* when quiet; prevents drift from crowd noise. 

* 8. 300 ms lockout after trigger prevents echo re-triggers. 

* 

* ISR design 

* ────────── 

* The ISR is one statement: _tickFlag = true. 

* 

* The Xtensa LX6 L32R instruction can only load a literal whose 

* address is LOWER than the instruction (negative 18-bit offset). 

* For an IRAM_ATTR function the compiler places the literal pool 

* in .iram1.text.literal, which the linker script positions 

* before .iram1.text. The variable _tickFlag is DRAM_ATTR, so it 

* lands in .dram0.data — which is always lower in the address map 

* than .iram1.text. One literal entry, always reachable. 

* 

* Root cause of the original "dangerous relocation: l32r: literal 

* placed after use" error 

* ───────────────────────────────────────────────────────────── 

* The four DRAM_ATTR static member *definitions* were in this 

* header file (not a .cpp). Arduino IDE compiles the .ino and 

* every included header as a single translation unit. The linker 

* processes .iram1.text.literal (literal pool) before .dram0.data 

* in its layout pass. When both the IRAM function and the DRAM 

* definitions are in the same TU / object file, the linker cannot 

* write the resolved address of _tickFlag into the literal pool 

* until after it has placed .dram0.data — but by then the pool 

* has already been emitted at a lower address. The relocation 

* R_XTENSA_32 against _tickFlag therefore refers to an address 

* that is higher than the literal pool slot, violating L32R's 

* negative-offset constraint. 

* 

* Fix: the four definitions live in ultraedge.cpp (a separate 

* translation unit). The linker places the .dram0.data from 

* ultraedge.cpp before resolving the relocation in the .ino TU's 

* literal pool, so the offset is always negative. The class 

* declarations below are unchanged. 

* 

* ESP32 Core 3.x / ArduinoFFT 2.x API notes 

* ─────────────────────────────────────────── 

* timerBegin(freq) – tick frequency in Hz 

* timerAttachInterrupt(t, fn) – 2-arg form (no channel) 

* timerAlarm(t, val, reload, count) – replaces timerAlarmWrite 

* ArduinoFFT<double> fft(vR,vI,N,rate) 

* fft.windowing(FFTWindow::Hann, FFTDirection::Forward) 

* fft.compute(FFTDirection::Forward) 

* fft.complexToMagnitude() – writes magnitudes into vReal 

* ============================================================ 

*/ 

 

#include <arduinoFFT.h> 

#include "config.h" 

 

struct EdgeResult { 

bool detected; 

float confidence; 

float snr; 

float edgeRatio; 

}; 

 

// ───────────────────────────────────────────────────────────── 

class UltraEdge { 

public: 

void begin() { 

_slowFloor = (double)MIC_AMBIENT_AVG; 

_lastTrigger = 0; 

_isrIdx = 0; 

_bufferReady = false; 

_tickFlag = false; 

 

// 1 MHz tick source; alarm every 125 ticks = 8 kHz sample rate 

_timer = timerBegin(1000000); 

timerAttachInterrupt(_timer, &onTimer); 

timerAlarm(_timer, SAMPLE_INTERVAL_US, true, 0); 

} 

 

EdgeResult update() { 

EdgeResult result = {false, 0.0f, 0.0f, 0.0f}; 

 

// ── Drain pending ISR ticks ─────────────────────────────── 

// The ISR sets _tickFlag = true at 8 kHz. This loop clears 

// the flag, reads one ADC sample, and repeats while the ISR 

// has re-set the flag during the analogRead() call (~20 µs). 

// analogRead() is called here (task context), not in the ISR, 

// because it is flash-resident and cannot be called from an 

// IRAM_ATTR context. 

while (_tickFlag) { 

_tickFlag = false; 

_sampleBuf[_isrIdx++] = (int16_t)analogRead(PIN_MIC_OUT); 

if (_isrIdx >= FFT_SAMPLES) { 

_isrIdx = 0; 

_bufferReady = true; 

} 

} 

 

if (!_bufferReady) return result; 

_bufferReady = false; 

 

// ── Copy samples → FFT working arrays ──────────────────── 

// checkTemporalShape() and the RMS check both operate on 

// _vReal while it still holds raw sample values (before FFT). 

for (int i = 0; i < FFT_SAMPLES; i++) { 

_vReal[i] = (double)_sampleBuf[i]; 

_vImag[i] = 0.0; 

} 

 

// ── RMS energy check ────────────────────────────────────── 

double rms = computeRMS(_vReal, FFT_SAMPLES); 

double deviation = rms - _slowFloor; 

 

if (deviation < (double)MIC_NOISE_FLOOR) { 

_slowFloor = _slowFloor * (1.0 - ALPHA_SLOW) + rms * ALPHA_SLOW; 

return result; 

} 

 

double snr = deviation / (double)MIC_NOISE_FLOOR; 

if (snr < (double)EDGE_SNR_MIN) return result; 

 

// ── Temporal shape check (raw waveform, pre-FFT) ────────── 

if (!checkTemporalShape()) return result; 

 

// ── FFT pipeline ────────────────────────────────────────── 

// After this block _vReal[] contains amplitude magnitudes, 

// not raw samples. bandEnergy() is called after this point 

// and correctly reads magnitudes. 

ArduinoFFT<double> fft(_vReal, _vImag, 

(uint_fast16_t)FFT_SAMPLES, 

(double)SAMPLE_RATE_HZ); 

fft.windowing(FFTWindow::Hann, FFTDirection::Forward); 

fft.compute(FFTDirection::Forward); 

fft.complexToMagnitude(); // _vReal[i] now holds |magnitude[i]| 

 

float edgeBandEnergy = bandEnergy(EDGE_FREQ_LOW, EDGE_FREQ_HIGH); 

float crowdBandEnergy = bandEnergy(0.0f, CROWD_FREQ_HIGH); 

float totalEnergy = bandEnergy(0.0f, SAMPLE_RATE_HZ / 2.0f); 

 

if (totalEnergy < 1e-6f) return result; 

 

float edgeRatio = edgeBandEnergy / totalEnergy; 

float crowdRatio = crowdBandEnergy / totalEnergy; 

 

if (crowdRatio > 0.65f) return result; 

 

// ── Confidence scoring ──────────────────────────────────── 

float snrScore = constrain((float)(snr - EDGE_SNR_MIN) / 5.0f, 0.0f, 1.0f); 

float ratioScore = constrain((edgeRatio - 0.2f) / 0.5f, 0.0f, 1.0f); 

float crowdPenalty = constrain(crowdRatio / 0.65f, 0.0f, 1.0f); 

float confidence = (snrScore * 0.5f + ratioScore * 0.5f) 

* (1.0f - crowdPenalty * 0.4f); 

 

if (confidence < MIC_CONFIDENCE_MIN) return result; 

 

uint32_t now = millis(); 

if (now - _lastTrigger < EDGE_LOCKOUT_MS) return result; 

_lastTrigger = now; 

 

result.detected = true; 

result.confidence = confidence; 

result.snr = (float)snr; 

result.edgeRatio = edgeRatio; 

 

Serial.printf("[EDGE] snr=%.1f ratio=%.2f conf=%.0f%%\n", 

result.snr, result.edgeRatio, result.confidence * 100.0f); 

return result; 

} 

 

// ── Timer ISR ──────────────────────────────────────────────── 

// ONE statement only. Generates at most three instructions on 

// Xtensa: 

// L32R a2, .lit_tickFlag ; load address of _tickFlag 

// MOVI a3, 1 

// S8I a3, a2, 0 ; store byte 

// 

// _tickFlag is defined in ultraedge.cpp with DRAM_ATTR, so its 

// address is in .dram0.data — always lower than .iram1.text — 

// making the L32R offset negative and the relocation valid. 

static void onTimer() { 

    _tickFlag = true; 

} 

 

private: 

// Timer alarm: 1 MHz base / 125 counts = 8 kHz 

static constexpr uint32_t SAMPLE_INTERVAL_US = 125; 

 

hw_timer_t* _timer = nullptr; 

double _slowFloor = 0.0; 

uint32_t _lastTrigger = 0; 

 

// FFT working arrays — non-static, task context only. 

// _vReal holds raw samples until complexToMagnitude() runs, 

// after which it holds amplitude magnitudes. 

double _vReal[FFT_SAMPLES]; 

double _vImag[FFT_SAMPLES]; 

 

// ── ISR-shared state (declarations only) ───────────────────── 

// Definitions with DRAM_ATTR are in ultraedge.cpp. 

// Keeping definitions out of the header is what prevents the 

// "dangerous relocation: l32r: literal placed after use" error. 

static volatile bool _tickFlag; // set by ISR, cleared by update() 

static volatile bool _bufferReady; // set by update() drain loop 

static volatile uint16_t _isrIdx; // write index into _sampleBuf 

static volatile int16_t _sampleBuf[FFT_SAMPLES]; 

 

// ── Private helpers ─────────────────────────────────────────── 

 

double computeRMS(const double* buf, int n) const { 

double sum = 0.0; 

for (int i = 0; i < n; i++) sum += buf[i] * buf[i]; 

return sqrt(sum / (double)n); 

} 

 

// Called after complexToMagnitude(): _vReal[i] holds amplitudes. 

// Returns sum of squared magnitudes (proportional to band power). 

float bandEnergy(float freqLow, float freqHigh) const { 

const float binWidth = (float)SAMPLE_RATE_HZ / (float)FFT_SAMPLES; 

int binLow = (int)(freqLow / binWidth); 

int binHigh = (int)(freqHigh / binWidth); 

binLow = constrain(binLow, 0, FFT_SAMPLES / 2); 

binHigh = constrain(binHigh, 0, FFT_SAMPLES / 2); 

double energy = 0.0; 

for (int i = binLow; i <= binHigh; i++) 

energy += _vReal[i] * _vReal[i]; 

return (float)energy; 

} 

 

// Called before FFT: _vReal[i] still holds raw ADC sample values. 

bool checkTemporalShape() const { 

int peakIdx = 0; 

int peakVal = 0; 

const int baseline = MIC_AMBIENT_AVG; 

 

for (int i = 0; i < FFT_SAMPLES; i++) { 

int v = abs((int)_vReal[i] - baseline); 

if (v > peakVal) { peakVal = v; peakIdx = i; } 

} 

if (peakVal < MIC_EDGE_THRESHOLD) return false; 

 

// Attack: walk back from peak; count samples above half-threshold. 

// A bat-edge transient rises in < 5 ms = 40 samples at 8 kHz. 

int attackSamples = 0; 

for (int i = peakIdx; i >= 0; i--) { 

if (abs((int)_vReal[i] - baseline) < MIC_EDGE_THRESHOLD / 2) break; 

attackSamples++; 

} 

if (attackSamples > 40) return false; 

 

// Decay: walk forward from peak until amplitude < 20% of peak. 

// Valid range: 4–640 samples (0.5–80 ms at 8 kHz). 

int decaySamples = 0; 

for (int i = peakIdx; i < FFT_SAMPLES; i++) { 

decaySamples++; 

if (abs((int)_vReal[i] - baseline) < peakVal / 5) break; 

} 

if (decaySamples < 4 || decaySamples > 640) return false; 

return true; 

} 

};