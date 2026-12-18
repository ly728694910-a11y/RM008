#ifndef APP_LQR_H
#define APP_LQR_H

#include "data_align.h"

// Height-scheduled model. All angular states use radians.
typedef struct {
    uint32_t frame, time_us, time_ms, segment;
    float pitch_rad, pitch_rate_rad_s;
    float position_m, velocity_m_s;
    float torque_nm;
    uint8_t valid, held;
} LqrResult;

extern volatile LqrResult g_lqr;
float LQR_Torque(const LqrResult *s, float origin_m);
void LQR_Update(const AlignSnapshot *s, uint32_t now_ms);

#endif
