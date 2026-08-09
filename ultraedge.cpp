#include "ultraedge.h"

DRAM_ATTR volatile bool UltraEdge::_tickFlag = false;
DRAM_ATTR volatile bool UltraEdge::_bufferReady = false;
DRAM_ATTR volatile uint16_t UltraEdge::_isrIdx = 0;
DRAM_ATTR volatile int16_t UltraEdge::_sampleBuf[FFT_SAMPLES] = {};