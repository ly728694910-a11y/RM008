#include "app_imu.h"
#include "bsp_imu.h"
#include "cmsis_os2.h"
#include "main.h"
#include <string.h>

volatile ImuData g_imu;
static uint8_t frame[11];
static unsigned used;
static uint32_t previous;

static float Axis(unsigned offset, float range)
{
    int16_t raw = (int16_t)(frame[offset] | ((uint16_t)frame[offset + 1] << 8));
    return raw * (range / 32768.0f);
}

static void Decode(uint32_t tick)
{
    switch (frame[1]) {
    case 0x51:
        g_imu.X_Acc = Axis(2, 16);
        g_imu.Y_Acc = Axis(4, 16);
        g_imu.Z_Acc = Axis(6, 16);
        g_imu.acc_ms = tick;
        ++g_imu.acc_frames;
        break;
    case 0x52:
        g_imu.Gyro_X = Axis(2, 2000);
        g_imu.Gyro_Y = Axis(4, 2000);
        g_imu.Gyro_Z = Axis(6, 2000);
        g_imu.gyro_ms = tick;
        ++g_imu.gyro_frames;
        break;
    case 0x53:
        g_imu.Roll = Axis(2, 180);
        g_imu.Pitch = Axis(4, 180);
        g_imu.Yaw = Axis(6, 180);
        g_imu.angle_ms = tick;
        ++g_imu.angle_frames;
        break;
    }
}

static void ReceiveByte(uint8_t byte, uint32_t tick)
{
    if (!used && byte != 0x55) return;
    frame[used++] = byte;
    if (used < sizeof frame) return;

    uint8_t sum = 0;
    for (unsigned i = 0; i < 10; ++i) sum += frame[i];
    if (sum == frame[10]) {
        Decode(tick);
        used = 0;
        return;
    }
    ++g_imu.checksum_errors;
    unsigned skip = 1;
    while (skip < used && frame[skip] != 0x55) ++skip;
    used -= skip;
    if (used) memmove(frame, frame + skip, used);
}

static void APP_IMU_Process(void)
{
    static ImuBlock block;
    while (BSP_IMU_Read(&block)) {
        if (block.sequence != previous + 1U) used = 0;
        previous = block.sequence;
        for (unsigned i = 0; i < block.size; ++i)
            ReceiveByte(block.data[i], block.tick);
    }
}

static void IMU_Task(void *argument)
{
    (void)argument;
    if (!BSP_IMU_Init()) Error_Handler();
    for (;;) {
        BSP_IMU_Wait();
        APP_IMU_Process();
    }
}

void IMU_TaskCreate(void)
{
    static osThreadId_t handle;
    static const osThreadAttr_t attrs = {
        .name = "IMU_Task",
        .stack_size = 1024U,
        .priority = osPriorityHigh,
    };
    if (!handle) {
        handle = osThreadNew(IMU_Task, NULL, &attrs);
        if (!handle) Error_Handler();
    }
}
