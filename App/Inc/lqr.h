#ifndef APP_LQR_H
#define APP_LQR_H

#include "data_align.h"

// Height-scheduled model. All angular states use radians.
typedef struct {
    uint32_t frame, time_us, time_ms, segment;
    float pitch_rad, pitch_rate_rad_s;
    float yaw_rate_rad_s;  // Gyro_Z, same frame as pitch rate
    float roll_rad, roll_rate_rad_s;  // Roll and Gyro_X, for VMC roll compensation
    float position_m, velocity_m_s;
    float torque_nm;
    uint8_t valid, held;
} LqrResult;

extern volatile LqrResult g_lqr;
// Errors are taken against the target position and speed (m, m/s).
float LQR_Torque(const LqrResult *s, float target_pos_m, float target_vel_m_s);
void LQR_Update(const AlignSnapshot *s, uint32_t now_ms);

#endif
