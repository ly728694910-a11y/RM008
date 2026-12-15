#ifndef MOTOR_SCAN_H
#define MOTOR_SCAN_H

#include <stdint.h>

enum { MOTOR_SCAN_FIRST_ID = 4, MOTOR_SCAN_MAX_ID = 5 };

typedef struct {
    int8_t temperature_c;
    int16_t iq_raw;
    int16_t speed_raw;
    uint16_t encoder_raw;
} MotorStatus;

typedef struct {
    uint8_t done;
    uint8_t failed_id; /* Nonzero if transmission failed or timed out. */
    uint8_t count;
    uint8_t ids[MOTOR_SCAN_MAX_ID];
    MotorStatus status[MOTOR_SCAN_MAX_ID + 1]; /* Indexed by motor ID, slot zero unused. */
    uint32_t can_esr;
} MotorScan;

extern volatile MotorScan g_motor_scan;
void MotorScan_Start(void);
void MotorScan_Poll(void);
int MotorScan_TorqueActive(void);

#endif

