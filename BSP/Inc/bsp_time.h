#ifndef BSP_TIME_H
#define BSP_TIME_H

#include "tim.h"

// Elapsed time = (uint32_t)(now_us - start_us), for intervals under 2^32 us.
static inline uint32_t BSP_TimeUs(void)
{
    return TIM2->CNT;
}

#endif
