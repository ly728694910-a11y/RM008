#include "lqr.h"
#include "leg_height.h"
#include "bsp_m3508.h"
#include "FreeRTOS.h"
#include "task.h"

// Reference model (m=6.25, M=3.7, r=0.07, Q=I, R=1) at 85..285 mm (25 mm step).
// Approximate COM height by FK foot vertical distance until actual mass
// distribution is calibrated.
static const float K[9][4] = {
    {-14.710798f, -2.122789f, -1.0f, -4.483364f}, //  85 mm
    {-14.823341f, -2.395464f, -1.0f, -4.513664f}, // 110 mm
    {-14.928948f, -2.655022f, -1.0f, -4.541914f}, // 135 mm
    {-15.029104f, -2.904370f, -1.0f, -4.568545f}, // 160 mm
    {-15.124834f, -3.145512f, -1.0f, -4.593854f}, // 185 mm
    {-15.216881f, -3.379899f, -1.0f, -4.618058f}, // 210 mm
    {-15.305802f, -3.608620f, -1.0f, -4.641321f}, // 235 mm
    {-15.392032f, -3.832518f, -1.0f, -4.663769f}, // 260 mm
    {-15.475912f, -4.052257f, -1.0f, -4.685502f}  // 285 mm
};
static const float deg_to_rad = 0.01745329252f;
static const float wheel_radius_m = 0.07f;
volatile LqrResult g_lqr;

float LQR_Torque(const LqrResult *s, float target_pos_m, float target_vel_m_s)
{
    float h_mm = g_height.measured_y_mm;
    float index = h_mm > 85.0f ? (h_mm < 285.0f ? (h_mm - 85.0f) * 0.04f : 8.0f) : 0.0f;
    unsigned i = index < 7.0f ? (unsigned)index : 7U;
    float frac = index - (float)i;
    float k[4];
    for (unsigned j = 0; j < 4; ++j)
        k[j] = K[i][j] + frac * (K[i + 1][j] - K[i][j]);
    return -(k[0] * s->pitch_rad + k[1] * s->pitch_rate_rad_s +
             k[2] * (s->position_m - target_pos_m) +
             k[3] * (s->velocity_m_s - target_vel_m_s));
}

static void Publish(const LqrResult *y)
{
    taskENTER_CRITICAL();
    g_lqr = *y;
    taskEXIT_CRITICAL();
}

static int Usable(AlignState state)
{
    return state == ALIGN_FRESH || state == ALIGN_HELD;
}

// Called once per valid attitude frame. Invalid input starts a new odometry
// segment on recovery, without integrating across a feedback gap.
void LQR_Update(const AlignSnapshot *s, uint32_t now_ms)
{
    static uint32_t prev_ms;
    const ImuData *imu = &s->imu;
    static uint32_t segment;
    LqrResult y = {.frame = imu->angle_frames, .time_us = imu->angle_us,
                   .time_ms = imu->angle_ms};
    if (!imu->angle_frames || !imu->gyro_frames ||
        now_ms - imu->angle_ms > 10U ||
        imu->angle_ms - imu->gyro_ms > 10U ||
        imu->angle_us - imu->gyro_us > ALIGN_HOLD_US ||
        !Usable(s->state[ALIGN_LEFT]) || !Usable(s->state[ALIGN_RIGHT])) {
        Publish(&y);
        return;
    }

    y.pitch_rad = imu->Pitch * deg_to_rad;
    y.pitch_rate_rad_s = imu->Gyro_Y * deg_to_rad;
    y.yaw_rate_rad_s = imu->Gyro_Z * deg_to_rad;
    y.roll_rad = imu->Roll * deg_to_rad;
    y.roll_rate_rad_s = imu->Gyro_X * deg_to_rad;
    // Right wheel is mirrored. The feedback reports rotor rpm.
    float rpm = (s->motors[ALIGN_LEFT].speed - s->motors[ALIGN_RIGHT].speed)
                * 0.5f / WHEEL_RATIO;
    y.velocity_m_s = rpm * (6.283185307f / 60.0f) * wheel_radius_m;
    uint32_t dt_us = y.time_us - g_lqr.time_us;
    if (g_lqr.valid && imu->angle_ms - prev_ms <= 10U && dt_us <= ALIGN_HOLD_US) {
        y.position_m = g_lqr.position_m +
            0.5f * (g_lqr.velocity_m_s + y.velocity_m_s) * (dt_us * 1e-6f);
    } else {
        ++segment;
    }
    y.segment = segment;
    prev_ms = imu->angle_ms;
    // Upright, stationary reference at the start of this segment.
    y.torque_nm = LQR_Torque(&y, 0.0f, 0.0f);
    y.held = s->state[ALIGN_LEFT] == ALIGN_HELD ||
             s->state[ALIGN_RIGHT] == ALIGN_HELD ||
             imu->angle_us - imu->gyro_us > 5000U;
    y.valid = 1;
    Publish(&y);
}
