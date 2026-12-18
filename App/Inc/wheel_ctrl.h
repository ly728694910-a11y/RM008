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
} WheelControl;

extern volatile WheelControl g_wheel;
void Wheel_CheckSwitch(int online, uint8_t buttons);
void Wheel_BalanceRequest(int requested, int can_start, int joints_ok, uint32_t now);
void Wheel_Control(uint32_t now);
#endif
