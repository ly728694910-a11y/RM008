#ifndef APP_IMU_H
#define APP_IMU_H

#include <stdint.h>

typedef struct {
    float X_Acc, Y_Acc, Z_Acc;    // g
    float Gyro_X, Gyro_Y, Gyro_Z; // °/s
    float Roll, Pitch, Yaw;       // °
    uint32_t acc_ms, gyro_ms, angle_ms;
    uint32_t acc_us, gyro_us, angle_us; // DMA block containing the checksum byte
    uint32_t acc_frames, gyro_frames, angle_frames, checksum_errors;
} ImuData;

extern volatile ImuData g_imu;
void IMU_TaskCreate(void);

#endif
