#ifndef BSP_IMU_H
#define BSP_IMU_H

#include <stdint.h>

enum { IMU_RX_SIZE = 64, IMU_MOTOR_COUNT = 6 };
typedef struct {
    uint32_t us, ms, received;
    uint16_t encoder;
    int16_t speed, current; // Joint raw feedback or C620 motor rpm and raw current
} FeedbackStamp;
typedef struct {
    uint8_t data[IMU_RX_SIZE];
    uint16_t size;
    uint32_t tick, sequence, rx_us;
    FeedbackStamp motors[IMU_MOTOR_COUNT];
} ImuBlock;

typedef struct {
    uint32_t bytes, uart_errors, start_errors, dropped;
} ImuRxStats;

extern volatile ImuRxStats g_imu_rx;
void BSP_IMU_CaptureMotors(FeedbackStamp *out);
int BSP_IMU_Init(void);
void BSP_IMU_Wait(void);
void BSP_IMU_OnReceive(uint16_t size);
void BSP_IMU_OnError(void);
int BSP_IMU_Read(ImuBlock *block);

#endif
