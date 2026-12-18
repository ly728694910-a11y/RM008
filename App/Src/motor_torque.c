#include "motor_torque.h"
#include "bsp_can.h"
#include "bsp_time.h"
#include <math.h>

volatile MotorTorque g_torque[MOTOR_SCAN_MAX_ID + 1]; /* ID 1..5, index 0 unused */

void MotorTorque_Begin(uint8_t id, uint32_t now)
{
    if (!id || id > MOTOR_SCAN_MAX_ID) return;
    g_torque[id] = (MotorTorque){.last_rx = now};
}

static uint16_t LE16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

void MotorTorque_Feedback(uint8_t id, const uint8_t data[8])
{
    if (!id || id > MOTOR_SCAN_MAX_ID) return;
    const uint32_t rx_us = BSP_TimeUs();
    g_torque[id].feedback = (MotorStatus){
        .temperature_c = (int8_t)data[1],
        .iq_raw = (int16_t)LE16(data + 2),
        .speed_raw = (int16_t)LE16(data + 4),
        .encoder_raw = LE16(data + 6)
    };
    g_torque[id].last_rx = HAL_GetTick();
    g_torque[id].last_rx_us = rx_us;
    ++g_torque[id].received;
}

int MotorTorque_Task(uint8_t id, uint32_t now, int16_t *raw)
{
    /* RM_008 nominal conversion. Limit the per-motor target to
       +/- 0.25 Nm. Torque mode does not regulate shaft speed. */
    if (!id || id > MOTOR_SCAN_MAX_ID || !raw) return 0;
    float nm = g_torque[id].target_nm;
    uint32_t last = g_torque[id].last_rx;
    if ((int32_t)(now - last) > 50) g_torque[id].fault = 1;
    else if (!(nm >= -0.25f && nm <= 0.25f)) g_torque[id].fault = 2;
    else if (g_torque[id].feedback.temperature_c >= 60) g_torque[id].fault = 4;

    *raw = 0;
    if (!g_torque[id].fault && g_torque[id].received)
        *raw = (int16_t)roundf(nm * 39.0625f);
    g_torque[id].command_raw = *raw;
    return !g_torque[id].fault;
}

