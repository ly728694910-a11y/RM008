#ifndef MOTOR_TORQUE_H
#define MOTOR_TORQUE_H

#include "motor_scan.h"

enum { TORQUE_PERIOD_MS = 4, TORQUE_CMD = 0xA1 };
typedef struct {
    float target_nm;
    int16_t command_raw;
    MotorStatus feedback;
    uint32_t received, last_rx; // last_rx in ms
    uint32_t last_rx_us; // TIM2 at feedback reception
    uint8_t fault;
} MotorTorque;

extern volatile MotorTorque g_torque[MOTOR_SCAN_MAX_ID + 1]; /* ID 1..5, index 0 unused */
void MotorTorque_Begin(uint8_t id, uint32_t now);
void MotorTorque_Feedback(uint8_t id, const uint8_t data[8]);
/* Called every 4 ms from the foreground. Zero until the first reply. */
int MotorTorque_Task(uint8_t id, uint32_t now, int16_t *raw);

#endif

