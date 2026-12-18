#include "bsp_m3508.h"
#include "bsp_time.h"

static volatile WheelFeedback motors[WHEEL_COUNT];

static uint16_t ReadBE(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | p[1];
}

void M3508_ParseFeedback(uint32_t id, const uint8_t data[8], uint32_t now)
{
    if (id != 0x202 && id != 0x203) return;
    const uint32_t rx_us = BSP_TimeUs();
    uint16_t angle = ReadBE(data);
    if (angle >= 8192) return;
    volatile WheelFeedback *m = &motors[id - 0x202];
    m->encoder = angle;
    m->speed_rpm = (int16_t)ReadBE(data + 2);
    m->current = (int16_t)ReadBE(data + 4);
    m->temperature = data[6];
    m->last_rx = now;
    m->last_rx_us = rx_us;
    ++m->received;
}

WheelFeedback M3508_Read(unsigned index)
{
    WheelFeedback snapshot;
    uint32_t count;
    do {
        count = motors[index].received;
        snapshot = motors[index];
    } while (count != motors[index].received);
    return snapshot;
}

void M3508_Pack(uint8_t data[8], int16_t left, int16_t right)
{
    // CAN2 的 0x200 是组帧，槽位 1 和 4 保留零电流。
    data[0] = data[1] = data[6] = data[7] = 0;
    data[2] = (uint8_t)((uint16_t)left >> 8);
    data[3] = (uint8_t)left;
    data[4] = (uint8_t)((uint16_t)right >> 8);
    data[5] = (uint8_t)right;
}
