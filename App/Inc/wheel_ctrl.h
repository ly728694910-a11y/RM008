#ifndef WHEEL_CTRL_H
#define WHEEL_CTRL_H

#include "bsp_m3508.h"

// buttons_u: 0xF0 all down, 0xB0 with switch 3 up.
#define RC_SWITCH_3_MASK (1U << 6)
#define RC_SWITCH_2_MASK (1U << 5)

typedef struct {
    uint8_t armed, running, fault;
    uint8_t balancing;
    float balance_nm;
    float target_rpm, rpm[WHEEL_COUNT];
    int16_t iq[WHEEL_COUNT];
    // Stick drive in balance mode (RM_008(1) mapping).
    float drive_v_m_s, drive_pos_m;     // forward speed and position targets
    float yaw_rate_cmd, yaw_rad, yaw_lock_rad; // rad/s, rad (heading from -Gyro_Z)
    int16_t turn_iq;                    // differential current, same sign on both motors
    // Diagnostics (WB_* bits): why balance last exited / why entry is blocked.
    uint16_t exit_reason, start_block;
    uint32_t exits, holds, rebases;     // exits, held cycles on stale data, odometry re-origins
} WheelControl;

enum {
    WB_RC = 1 << 0,      // RC offline
    WB_LEVER2 = 1 << 1,  // lever 2 not down
    WB_LEGS = 1 << 2,    // legs not holding (VMC off / joint check failed)
    WB_IMU = 1 << 3,     // LQR sample invalid or stale beyond hold time
    WB_CAN = 1 << 4,     // wheel TX failed or wheel missing
    WB_PITCH = 1 << 5,   // |pitch| > 5 deg at entry, > 30 deg while running
    WB_WHEEL = 1 << 6,   // wheel feedback stale or over-temperature
    WB_NAN = 1 << 7,     // non-finite torque
    WB_ARM = 1 << 8,     // entry: not armed (toggle lever 3)
    WB_STILL = 1 << 9,   // entry: body or wheels moving
    WB_STICK = 1 << 10,  // entry: sticks not centered
    WB_LEVER3 = 1 << 11, // lever 3 down (normal stop)
};

extern volatile WheelControl g_wheel;
void Wheel_CheckSwitch(int online, uint8_t buttons);
// Raw stick bytes (center 127). ly: forward/back, rx: turn.
void Wheel_SetSticks(uint8_t ly, uint8_t rx);
void Wheel_BalanceRequest(int requested, int can_start, int joints_ok, uint32_t now);
void Wheel_Control(uint32_t now);
#endif
