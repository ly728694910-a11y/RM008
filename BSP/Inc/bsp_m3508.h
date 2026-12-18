#ifndef BSP_M3508_H
#define BSP_M3508_H

#include <stdint.h>
enum { WHEEL_LEFT = 0, WHEEL_RIGHT = 1, WHEEL_COUNT = 2, C620_CMD_ID = 0x200 };
#define WHEEL_RATIO (3591.0f / 187.0f)

typedef struct {
    uint16_t encoder;
    int16_t speed_rpm, current;
    uint8_t temperature;
    uint32_t received, last_rx; // last_rx in ms
    uint32_t last_rx_us; // TIM2 at feedback reception
} WheelFeedback;

void M3508_ParseFeedback(uint32_t id, const uint8_t data[8], uint32_t now);
WheelFeedback M3508_Read(unsigned index);
void M3508_Pack(uint8_t data[8], int16_t left, int16_t right);
#endif
