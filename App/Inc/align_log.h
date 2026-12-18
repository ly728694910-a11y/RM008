#ifndef ALIGN_LOG_H
#define ALIGN_LOG_H

#include "bsp_imu.h"

// 1: UART8 debug output. 0: skip initialization and omit the logger.
#ifndef ALIGN_LOG_ENABLE
#define ALIGN_LOG_ENABLE 1U
#endif

extern volatile uint32_t g_align_sent, g_align_dropped;
void AlignLog_Send(const ImuBlock *block, uint32_t number);

#endif
