#ifndef MOTOR_SCAN_H
#define MOTOR_SCAN_H

#include "bsp_m3508.h"

enum { MOTOR_SCAN_MAX_ID = 5 };

typedef struct {
    int8_t temperature_c;
    int16_t iq_raw;
    int16_t speed_raw;
    uint16_t encoder_raw;
} MotorStatus;

typedef struct {
    uint8_t done, joint_mask, wheel_mask;
    WheelFeedback wheels[WHEEL_COUNT];
} MotorScan;

extern volatile MotorScan g_motor_scan;
void MotorScan_Start(void);
void MotorScan_Poll(uint32_t now);
#endif
