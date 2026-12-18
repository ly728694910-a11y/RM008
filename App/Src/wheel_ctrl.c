#include "wheel_ctrl.h"
#include "motor_scan.h"
#include "can_tx.h"
#include "lqr.h"
#include <math.h>

// 第二杆拨下为 1，推上为 0。转速单位为轮端 rpm。
#define BALANCE_IQ_PER_NM 1422.0f
#define BALANCE_IQ_LIMIT 2000.0f
#define WHEEL_TARGET_RPM 100.0f
#define WHEEL_IQ_LIMIT 16000.0f

volatile WheelControl g_wheel;
static volatile CanTxResult result;
static float integral[WHEEL_COUNT];
static uint32_t started;
static int switch_down, rc_online;
static int balance_requested;
static float balance_origin;
static uint32_t balance_segment;

void Wheel_CheckSwitch(int online, uint8_t buttons)
{
    rc_online = online;
    switch_down = (buttons & RC_SWITCH_2_MASK) != 0;
}

static float Clamp(float x)
{
    return fmaxf(-WHEEL_IQ_LIMIT, fminf(WHEEL_IQ_LIMIT, x));
}

// 以轮端前进为正方向，右电机镜像安装。积分每 4 ms 更新一次。
static int16_t SpeedPI(unsigned i)
{
    float error = g_wheel.target_rpm - g_wheel.rpm[i];
    float p = 35.0f * error;
    float sum = Clamp(integral[i] + 60.0f * 0.004f * error);
    if ((p + sum <= WHEEL_IQ_LIMIT || error < 0) &&
        (p + sum >= -WHEEL_IQ_LIMIT || error > 0))
        integral[i] = sum;
    int16_t raw = (int16_t)lroundf(Clamp(p + integral[i]));
    return i == WHEEL_LEFT ? raw : -raw;
}

static void Wheel_Stop(void)
{
    g_wheel.balancing = 0;
    g_wheel.balance_nm = 0;
    g_wheel.running = g_wheel.armed = 0;
    g_wheel.target_rpm = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        integral[i] = 0;
        g_wheel.iq[i] = 0;
    }
}

// Same MotorCtrl_Task as Wheel_Control, before sending the joint frames.
void Wheel_BalanceRequest(int requested, int can_start, int joints_ok, uint32_t now)
{
    balance_requested = requested;
    if (!requested) {
        if (g_wheel.balancing) Wheel_Stop();
        return;
    }
    // MotorCtrl_Task has higher priority than the IMU publisher.
    LqrResult s = g_lqr;
    int starting = !g_wheel.balancing;
    int ok = rc_online && switch_down && joints_ok && s.valid &&
             now - s.time_ms <= 10U && result == CAN_TX_OK &&
             g_motor_scan.wheel_mask == 3 && isfinite(s.pitch_rad) &&
             fabsf(s.pitch_rad) <= (starting ? 0.0872665f : 0.2617994f) &&
             (starting ? (can_start && g_wheel.armed && !s.held &&
                          fabsf(s.pitch_rate_rad_s) < 0.5f)
                       : (s.segment == balance_segment));
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        WheelFeedback m = g_motor_scan.wheels[i];
        if (m.temperature >= 60 || (int32_t)(now - m.last_rx) > 10 ||
            (starting && fabsf(m.speed_rpm / WHEEL_RATIO) > 5.0f))
            ok = 0;
    }
    if (!ok) {
        Wheel_Stop();
        g_wheel.fault = 5;
        return;
    }
    if (starting) {
        Wheel_Stop();
        balance_origin = s.position_m;
        balance_segment = s.segment;
    }
    float torque = LQR_Torque(&s, balance_origin);
    if (!isfinite(torque)) {
        Wheel_Stop();
        g_wheel.fault = 5;
        return;
    }
    // Reference conversion for common-mode wheel current. K already carries
    // the negative sign relative to the reference's positive gains.
    float iq = fmaxf(-BALANCE_IQ_LIMIT, fminf(BALANCE_IQ_LIMIT, torque * BALANCE_IQ_PER_NM));
    g_wheel.balancing = 1;
    g_wheel.balance_nm = torque;
    g_wheel.iq[WHEEL_LEFT] = (int16_t)lroundf(iq);
    g_wheel.iq[WHEEL_RIGHT] = -g_wheel.iq[WHEEL_LEFT];
}

void Wheel_Control(uint32_t now)
{
    static int detected;
    if (g_motor_scan.wheel_mask)
        detected = 1;
    if (!detected)
        return; // 空总线不反复发送，避免无应答重试。

    uint8_t fault = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        WheelFeedback m = g_motor_scan.wheels[i];
        float rpm = m.speed_rpm / WHEEL_RATIO;
        g_wheel.rpm[i] = i == WHEEL_LEFT ? rpm : -rpm;
        if (m.temperature >= 60)
            fault = 2;
    }
    if (g_motor_scan.wheel_mask != 3)
        fault = 1;
    if (result != CAN_TX_OK && result != CAN_TX_IDLE)
        fault = 3;
    if (!rc_online || fault || (balance_requested ? !switch_down : switch_down))
    {
        Wheel_Stop();
        if (fault)
            g_wheel.fault = fault;
        if (!balance_requested && rc_online && switch_down && !fault && result == CAN_TX_OK)
        {
            g_wheel.fault = 0;
            g_wheel.armed = 1;
        }
    }
    else if (!balance_requested && g_wheel.armed)
    {
        g_wheel.armed = 0;
        g_wheel.running = 1;
        started = now;
    }
    if (!balance_requested && g_wheel.running)
    {
        g_wheel.target_rpm = WHEEL_TARGET_RPM * fminf(1.0f, (now - started) / 500.0f);
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            g_wheel.iq[i] = SpeedPI(i);
    }
    uint8_t data[8];
    M3508_Pack(data, g_wheel.iq[0], g_wheel.iq[1]);
    if (!CanTx_Enqueue(TX_WHEEL, C620_CMD_ID, data, 4U, &result))
    {
        Wheel_Stop();
        g_wheel.fault = 3;
    }
}
