#include "wheel_ctrl.h"
#include "motor_scan.h"
#include "can_tx.h"
#include "lqr.h"
#include <math.h>

// 第二杆拨下为 1，推上为 0。转速单位为轮端 rpm。
#define BALANCE_IQ_PER_NM 1422.0f
#define BALANCE_IQ_LIMIT 16000.0f   // RM_008(1)：18 Nm × 1422 后由 C620 限到 ±16384
#define WHEEL_TARGET_RPM 100.0f
#define WHEEL_IQ_LIMIT 16000.0f
// 平衡运行中容忍短时数据异常：IMU/轮反馈不新鲜时保持上次电流，超过此时长才退出。
#define BALANCE_HOLD_MS 50U
#define BALANCE_PITCH_START 0.0872665f  // 5 deg
#define BALANCE_PITCH_RUN   0.5235988f  // 30 deg，超过视为已倾倒

// 平衡模式摇杆驾驶，按 RM_008(1)：左摇杆前后控制速度，右摇杆左右控制转向。
#define CTRL_DT_S          0.004f      // MotorCtrl_Task 周期
#define STICK_DEADZONE     10          // 127 ± 10 视为居中
#define STICK_FILTER       0.04f       // 每 4 ms 一阶低通，约 0.1 s
#define DRIVE_MAX_V        1.0f        // m/s，满杆（参考工程 2.5）
#define DRIVE_ACCEL        1.0f        // m/s^2，目标速度斜率
#define DRIVE_POS_WINDOW   0.05f       // m，目标位置最多领先实际位置
#define YAW_STICK_MAX      2.6179939f  // rad/s，满杆 150 deg/s
#define YAW_HOLD_MAX       2.0943951f  // rad/s，航向保持外环上限 120 deg/s
#define YAW_KP             3.0f        // 航向误差 -> 目标角速度
#define YAW_RATE_KP        2000.0f     // 角速度误差 -> 电流计数
#define YAW_IQ_LIMIT       8000.0f     // 转向电流限幅（同 RM_008(1)）
#define YAW_GYRO_DEADBAND  0.05235988f // rad/s，3 deg/s
#define WHEEL_TOTAL_LIMIT  16000.0f    // 前进 + 转向后的单轮限幅（C620 ±16384）

volatile WheelControl g_wheel;
static volatile CanTxResult result;
static float integral[WHEEL_COUNT];
static uint32_t started;
static int switch_down, rc_online;
static int balance_requested;
static uint32_t balance_segment;
static uint32_t last_good_ms;
static uint8_t stick_ly = 127, stick_rx = 127;
static float stick_v, stick_w;
static int turning;

void Wheel_CheckSwitch(int online, uint8_t buttons)
{
    rc_online = online;
    switch_down = (buttons & RC_SWITCH_2_MASK) != 0;
}

void Wheel_SetSticks(uint8_t ly, uint8_t rx)
{
    stick_ly = ly;
    stick_rx = rx;
}

// 居中 127，117~137 为死区，输出 -1~1。ly 大于 127 为前进，rx 大于 127 为右转。
static float Stick(uint8_t raw)
{
    int d = (int)raw - 127;
    if (d > -STICK_DEADZONE && d < STICK_DEADZONE)
        return 0.0f;
    return fmaxf(-1.0f, fminf(1.0f, (float)d / 127.0f));
}

static float Limit(float x, float lim)
{
    return fmaxf(-lim, fminf(lim, x));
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
    g_wheel.drive_v_m_s = g_wheel.drive_pos_m = 0;
    g_wheel.yaw_rate_cmd = g_wheel.yaw_rad = g_wheel.yaw_lock_rad = 0;
    g_wheel.turn_iq = 0;
    stick_v = stick_w = 0;
    turning = 0;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i)
    {
        integral[i] = 0;
        g_wheel.iq[i] = 0;
    }
}

// 运行中退出：撤轮子电流并记录原因。需拨下第三杆重新开始。
static void Balance_Exit(uint16_t reason)
{
    Wheel_Stop();
    g_wheel.fault = 5;
    g_wheel.exit_reason = reason;
    ++g_wheel.exits;
}

// Same MotorCtrl_Task as Wheel_Control, before sending the joint frames.
// can_start: 允许进入。进入条件不满足时不解除就绪，可在条件满足后进入。
void Wheel_BalanceRequest(int requested, int can_start, int joints_ok, uint32_t now)
{
    balance_requested = requested;
    if (!requested) {
        if (g_wheel.balancing) {
            Wheel_Stop();
            g_wheel.exit_reason = WB_LEVER3;
        }
        return;
    }
    // MotorCtrl_Task has higher priority than the IMU publisher.
    LqrResult s = g_lqr;
    int starting = !g_wheel.balancing;
    uint16_t hard = 0;
    if (!rc_online) hard |= WB_RC;
    if (!switch_down) hard |= WB_LEVER2;
    if (!joints_ok) hard |= WB_LEGS;
    if (result != CAN_TX_OK || g_motor_scan.wheel_mask != 3) hard |= WB_CAN;
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        WheelFeedback m = g_motor_scan.wheels[i];
        if (m.temperature >= 60 ||
            (int32_t)(now - m.last_rx) > (starting ? 10 : (int32_t)BALANCE_HOLD_MS))
            hard |= WB_WHEEL;
    }
    int fresh = s.valid && now - s.time_ms <= 10U && isfinite(s.pitch_rad) &&
                isfinite(s.pitch_rate_rad_s) && isfinite(s.yaw_rate_rad_s);
    if (fresh && !(fabsf(s.pitch_rad) <= (starting ? BALANCE_PITCH_START : BALANCE_PITCH_RUN)))
        hard |= WB_PITCH;

    if (starting) {
        uint16_t block = hard;
        if (!fresh) block |= WB_IMU;
        if (!can_start || !g_wheel.armed) block |= WB_ARM;
        if (fresh && (s.held || !(fabsf(s.pitch_rate_rad_s) < 0.5f))) block |= WB_STILL;
        for (unsigned i = 0; i < WHEEL_COUNT; ++i)
            if (fabsf(g_motor_scan.wheels[i].speed_rpm / WHEEL_RATIO) > 5.0f) block |= WB_STILL;
        if (Stick(stick_ly) != 0.0f || Stick(stick_rx) != 0.0f) block |= WB_STICK;
        if (block) {
            uint8_t armed = g_wheel.armed;
            Wheel_Stop();
            g_wheel.armed = armed;
            g_wheel.start_block = block;
            return;
        }
        Wheel_Stop();
        g_wheel.start_block = 0;
        g_wheel.drive_pos_m = s.position_m;
        balance_segment = s.segment;
    } else {
        if (hard) {
            Balance_Exit(hard);
            return;
        }
        if (!fresh) {
            // 保持上次电流，超时才退出。
            if (now - last_good_ms > BALANCE_HOLD_MS)
                Balance_Exit(WB_IMU);
            else
                ++g_wheel.holds;
            return;
        }
        // IMU/轮反馈中断后里程计重新起算：目标位置跟着重定原点，继续平衡。
        if (s.segment != balance_segment) {
            balance_segment = s.segment;
            g_wheel.drive_pos_m = s.position_m;
            ++g_wheel.rebases;
        }
    }
    last_good_ms = now;

    // 前后：摇杆低通 -> 速度斜率 -> 积分目标位置，位置目标限制在实际位置 ±0.05 m。
    float v_in = Stick(stick_ly);
    stick_v += STICK_FILTER * (v_in - stick_v);
    if (v_in == 0.0f && fabsf(stick_v) < 0.002f) stick_v = 0.0f;
    float dv = Limit(stick_v * DRIVE_MAX_V - g_wheel.drive_v_m_s, DRIVE_ACCEL * CTRL_DT_S);
    g_wheel.drive_v_m_s += dv;
    g_wheel.drive_pos_m += g_wheel.drive_v_m_s * CTRL_DT_S;
    g_wheel.drive_pos_m = s.position_m + Limit(g_wheel.drive_pos_m - s.position_m, DRIVE_POS_WINDOW);

    float torque = LQR_Torque(&s, g_wheel.drive_pos_m, g_wheel.drive_v_m_s);
    if (!isfinite(torque)) {
        Balance_Exit(WB_NAN);
        return;
    }

    // 转向：航向角 -Gyro_Z 积分。摇杆拨动时跟踪目标角速度，回中后锁存当前航向并保持。
    float gz = s.yaw_rate_rad_s;
    if (fabsf(gz) < YAW_GYRO_DEADBAND) gz = 0.0f;
    float yaw_rate = -gz;
    g_wheel.yaw_rad += yaw_rate * CTRL_DT_S;
    float w_in = Stick(stick_rx);
    stick_w += STICK_FILTER * (w_in - stick_w);
    float w_cmd = stick_w * YAW_STICK_MAX;
    if (w_in == 0.0f && fabsf(w_cmd) < YAW_GYRO_DEADBAND) w_cmd = stick_w = 0.0f;
    float rate_target;
    if (w_cmd != 0.0f) {
        turning = 1;
        rate_target = w_cmd;
    } else {
        if (turning || starting) g_wheel.yaw_lock_rad = g_wheel.yaw_rad;
        turning = 0;
        rate_target = Limit(YAW_KP * (g_wheel.yaw_lock_rad - g_wheel.yaw_rad), YAW_HOLD_MAX);
    }
    float turn = Limit(YAW_RATE_KP * (rate_target - yaw_rate), YAW_IQ_LIMIT);

    // Reference conversion for common-mode wheel current. K already carries
    // the negative sign relative to the reference's positive gains.
    // 右电机镜像：前进分量左右反号，转向分量左右同号（同 RM_008(1)）。
    float fwd = Limit(torque * BALANCE_IQ_PER_NM, BALANCE_IQ_LIMIT);
    g_wheel.balancing = 1;
    g_wheel.balance_nm = torque;
    g_wheel.yaw_rate_cmd = rate_target;
    g_wheel.turn_iq = (int16_t)lroundf(turn);
    g_wheel.iq[WHEEL_LEFT] = (int16_t)lroundf(Limit(fwd + turn, WHEEL_TOTAL_LIMIT));
    g_wheel.iq[WHEEL_RIGHT] = (int16_t)lroundf(Limit(-fwd + turn, WHEEL_TOTAL_LIMIT));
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
