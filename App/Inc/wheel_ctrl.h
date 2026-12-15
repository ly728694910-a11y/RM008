#ifndef WHEEL_CTRL_H
#define WHEEL_CTRL_H

#include "bsp_m3508.h"

typedef struct {
    uint8_t armed, running, fault;
    float target_rpm, rpm[WHEEL_COUNT];
    int16_t iq[WHEEL_COUNT];
} WheelControl;

extern volatile WheelControl g_wheel;
void Wheel_CheckSwitch(int online, uint8_t buttons);
void Wheel_Control(uint32_t now);
#endif
