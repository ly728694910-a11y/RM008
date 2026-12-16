#ifndef BSP_IMU_H
#define BSP_IMU_H

#include <stdint.h>

enum { IMU_RX_SIZE = 64 };
typedef struct {
    uint8_t data[IMU_RX_SIZE];
    uint16_t size;
    uint32_t tick, sequence;
} ImuBlock;

typedef struct {
    uint32_t bytes, uart_errors, start_errors, dropped;
} ImuRxStats;

extern volatile ImuRxStats g_imu_rx;
int BSP_IMU_Init(void);
void BSP_IMU_Wait(void);
void BSP_IMU_OnReceive(uint16_t size);
void BSP_IMU_OnError(void);
int BSP_IMU_Read(ImuBlock *block);

#endif
