#include "motor_ctrl.h"

#include "cmsis_os2.h"
#include "can_tx.h"
#include "bsp_rc.h"
#include "wheel_ctrl.h"
#include "main.h"
#include <stddef.h>

#include "motor_torque.h"
#include "left_foot_path.h"
#include "leg_height.h"
#include "lqr.h"
#include "vmc.h"
#include <math.h>
#include <stdlib.h>

// 实测第一杆拨下为 1，推上为 0。正常遥控帧间隔约 73 ms。
#define RC_SWITCH_1_MASK (1U << 4)
#define RC_TIMEOUT_MS 300U
// VMC 平衡：0xA1 扭矩换算同 RM_008(1)，原始值 ±375 约 ±9.6 Nm。
#define TORQUE_RAW_PER_NM 39.0625f
#define TORQUE_RAW_LIMIT 375L
#define JOINT_FEEDBACK_MS 50  // VMC 腿运行中关节反馈/发送超时

// 第三杆推上后腿由 VMC 扭矩撑住（1），与轮子 LQR 是否运行无关。
volatile uint8_t g_legs_vmc;
// 最近一次腿撤扭原因：1 第三杆拨下，2 遥控失联，3 拨杆模式冲突或轨迹运行，
// 4 关节反馈/发送异常或过温，5 VMC 或运动学无解。g_leg_exits 为非拨杆撤扭次数。
volatile uint8_t g_leg_exit;
volatile uint32_t g_leg_exits;

typedef struct
{
    uint16_t first_encoder, last_encoder;
    int32_t turns;
    float angle_rad, startup_rad;
    uint32_t feedback_count;
} JointState;

/* 电机 ID -> 关节：左腿 1=beta、2=alpha（参考 dir -1）；右腿 3=alpha、5=beta（参考 dir +1）。
   At arm: beta = -0.363 rad, alpha = -2.657 rad. */
enum
{
    JOINT_COUNT = 4
};
static const uint8_t joint_ids[JOINT_COUNT] = {1, 2, 3, 5};
static const uint8_t joint_col[6] = {[1] = 1, [2] = 0, [3] = 0, [5] = 1}; /* 0=alpha, 1=beta */
static const int8_t joint_dir[6] = {
    [1] = BETA_DIRECTION, [2] = ALPHA_DIRECTION, [3] = ALPHA_DIRECTION_R, [5] = BETA_DIRECTION_R};
static const float startup_rad[6] = {
    [1] = -0.363f, [2] = -2.657f, [3] = -2.657f, [5] = -0.363f};
volatile JointState g_joint[6];

static void UpdateAngle(uint8_t id)
{
    volatile JointState *joint = &g_joint[id];
    uint32_t count = g_torque[id].received;
    if (!count || count == joint->feedback_count)
        return;
    uint16_t enc = g_torque[id].feedback.encoder_raw;
    int32_t diff = (int32_t)enc - joint->last_encoder;
    int speed = g_torque[id].feedback.speed_raw;
    if (!joint->feedback_count)
        joint->first_encoder = enc;
    else if ((speed > 300 && diff < -10000) || diff < -32768)
        ++joint->turns;
    else if ((speed < -300 && diff > 10000) || diff > 32768)
        --joint->turns;
    joint->last_encoder = enc;
    joint->feedback_count = count;
}

// 双腿运行状态。调试时写 0 可停止，启动必须拨动第一杆。
volatile uint8_t g_left_path_run = 0;
enum
{
    IDLE,
    APPROACH,
    FORWARD,
    REVERSE
};
volatile uint32_t g_path_fault, g_path_cycles, g_path_stage;
volatile float g_joint_error_deg[6];
volatile uint32_t g_left_path_point;

static int Calibrated(void)
{
    return (ALPHA_DIRECTION == 1 || ALPHA_DIRECTION == -1) &&
           (BETA_DIRECTION == 1 || BETA_DIRECTION == -1) &&
           (ALPHA_DIRECTION_R == 1 || ALPHA_DIRECTION_R == -1) &&
           (BETA_DIRECTION_R == 1 || BETA_DIRECTION_R == -1);
}

enum
{
    LAST_POINT = sizeof(left_path_deg) / sizeof(left_path_deg[0]) - 1,
    APPROACH_MS = 11000,
    SEGMENT_MS = 80,
    RAMP_MS = 500,
    TOTAL_MS = LAST_POINT * SEGMENT_MS + RAMP_MS
};
volatile uint32_t g_path_elapsed_ms;
volatile float g_path_peak_error;

// 两关节共用梯形速度曲线，起止各用 0.5 秒加减速。
static float PathPhase(uint32_t ms, float *rate)
{
    if (ms >= TOTAL_MS)
    {
        *rate = 0;
        return LAST_POINT;
    }
    float t = ms;
    float scale = 1000.0f / SEGMENT_MS;
    if (ms < RAMP_MS)
    {
        *rate = scale * t / RAMP_MS;
        return t * t / (2.0f * RAMP_MS * SEGMENT_MS);
    }
    if (ms > TOTAL_MS - RAMP_MS)
    {
        t = TOTAL_MS - ms;
        *rate = scale * t / RAMP_MS;
        return LAST_POINT - t * t / (2.0f * RAMP_MS * SEGMENT_MS);
    }
    *rate = scale;
    return (t - 0.5f * RAMP_MS) / SEGMENT_MS;
}

static int64_t EncoderCount(uint8_t id)
{
    return (int64_t)g_joint[id].turns * 65536 + g_joint[id].last_encoder;
}

static osThreadId_t s_motor_ctrl_task_handle;
static const osThreadAttr_t s_motor_ctrl_task_attributes = {
    .name = "motorCtrlTask",
    .stack_size = 512U * 4U,
    .priority = (osPriority_t)osPriorityRealtime,
};

static void MotorCtrl_Task(void *argument);

void MotorCtrl_TaskCreate(void)
{
    if (s_motor_ctrl_task_handle == NULL)
    {
        s_motor_ctrl_task_handle = osThreadNew(MotorCtrl_Task, NULL, &s_motor_ctrl_task_attributes);
        if (s_motor_ctrl_task_handle == NULL)
            Error_Handler();
    }
}

typedef struct
{
    uint8_t enabled[6], active, switch_armed;
    int64_t origin[6];
    uint32_t stage, point, since, settled, duration;
    float phase, rate, feed[6];
    int16_t torque_raw[6];  // VMC 0xA1 关节扭矩原始值（已乘安装方向）
    int reached;
} MotorControlState;

// 仅由电机控制任务读写，跨周期保存。
static MotorControlState ctrl;
static volatile CanTxResult joint_tx[6];
static uint8_t balance_armed;

#if BALANCE_JOINT_VMC
// 输出轴广义角速度，rad/s。反馈为转子 1 dps/LSB，减速比 8。
static float JointRate(uint8_t id)
{
    return joint_dir[id] * g_torque[id].feedback.speed_raw * (0.01745329252f / 8.0f);
}

// 以指令足端位置为目标计算双腿 VMC，写入四关节扭矩。输入或几何无效时返回 0。
static int Balance_Vmc(void)
{
    static const uint8_t leg_of[6] = {[1] = VMC_LEFT, [2] = VMC_LEFT, [3] = VMC_RIGHT, [5] = VMC_RIGHT};
    LqrResult s = g_lqr;
    VmcInput in = {
        .leg = {
            [VMC_LEFT]  = {g_joint[2].angle_rad, g_joint[1].angle_rad, JointRate(2), JointRate(1)},
            [VMC_RIGHT] = {g_joint[3].angle_rad, g_joint[5].angle_rad, JointRate(3), JointRate(5)},
        },
        .target_x_mm = g_height.command_x_mm,
        .target_y_mm = g_height.command_y_mm,
        .wheel_rad_s = (g_wheel.rpm[WHEEL_LEFT] + g_wheel.rpm[WHEEL_RIGHT]) * (0.5f * 6.283185307f / 60.0f),
        .roll_rad = s.roll_rad,
        .roll_rate_rad_s = s.roll_rate_rad_s,
        .pitch_rad = s.pitch_rad,
    };
    if (!VMC_Update(&in))
        return 0;
    for (unsigned k = 0; k < JOINT_COUNT; ++k) {
        uint8_t id = joint_ids[k];
        unsigned leg = leg_of[id];
        float tau = joint_col[id] == 0 ? g_vmc.tau_alpha[leg] : g_vmc.tau_beta[leg];
        long raw = lroundf(joint_dir[id] * tau * TORQUE_RAW_PER_NM);
        ctrl.torque_raw[id] = (int16_t)(raw > TORQUE_RAW_LIMIT ? TORQUE_RAW_LIMIT :
                                        raw < -TORQUE_RAW_LIMIT ? -TORQUE_RAW_LIMIT : raw);
    }
    return 1;
}

static void Legs_Off(uint8_t reason)
{
    if (g_legs_vmc) {
        g_leg_exit = reason;
        if (reason != 1) ++g_leg_exits;
    }
    g_legs_vmc = 0;
}

// RM_008(1) 接入方式：第三杆推上即由 VMC 把腿撑到 120 mm + 旋钮，不加起立斜坡。
// 腿只因拨杆、遥控失联、关节反馈异常或 VMC 无解撤扭；轮子 LQR 退出不影响腿。
// 机械零位每次上电只取一次，再次进入需回到折叠位 2° 以内。
static void Balance_Check(int online, uint8_t buttons, uint8_t knob, int ready, uint32_t now)
{
    static int64_t home[6];
    static int calibrated;
    int requested = !(buttons & RC_SWITCH_3_MASK);
    int neutral = (buttons & RC_SWITCH_1_MASK) && (buttons & RC_SWITCH_2_MASK);
    int feedback = ready;
    for (unsigned k = 0; k < JOINT_COUNT; ++k) {
        uint8_t id = joint_ids[k];
        if (joint_tx[id] != CAN_TX_OK || (int32_t)(now - g_torque[id].last_rx) > JOINT_FEEDBACK_MS)
            feedback = 0;
    }
    uint8_t reason = !requested ? 1 : !online ? 2 :
                     (!neutral || ctrl.active || g_path_fault) ? 3 : !feedback ? 4 : 0;
    int entry = !reason && balance_armed && knob <= HEIGHT_KNOB_ZERO;
    for (unsigned k = 0; k < JOINT_COUNT; ++k) {
        uint8_t id = joint_ids[k];
        if (!requested) continue;
        if (!calibrated) home[id] = EncoderCount(id);
        float actual = (EncoderCount(id) - home[id]) * (360.0f / (65536.0f * 8.0f));
        g_joint[id].angle_rad = startup_rad[id] + joint_dir[id] * actual * 0.01745329252f;
        g_joint_error_deg[id] = 0;
        ctrl.feed[id] = 0;
        if (fabsf(actual) > 2.0f || abs((int)g_torque[id].feedback.speed_raw) > 480)
            entry = 0;
    }
    if (g_legs_vmc && reason) {
        Legs_Off(reason);
    } else if (!g_legs_vmc && entry) {
        g_legs_vmc = 1;
        calibrated = 1;
        Height_Reset(knob);
        VMC_Reset();
    }
    if (g_legs_vmc && !(Height_Track(knob, g_joint[2].angle_rad, g_joint[1].angle_rad,
                                     g_joint[3].angle_rad, g_joint[5].angle_rad) &&
                        Balance_Vmc()))
        Legs_Off(5);
    if (!g_legs_vmc) {
        for (unsigned k = 0; k < JOINT_COUNT; ++k)
            ctrl.torque_raw[joint_ids[k]] = 0;
        Height_Reset(knob);
        VMC_Reset();
    }
    // 轮子 LQR 只在腿已撑起时运行，腿撑着期间可在机身扶正、静止时自行进入。
    Wheel_BalanceRequest(requested, g_legs_vmc, g_legs_vmc, now);
    balance_armed = online && !requested && neutral && !ctrl.active && !g_path_fault &&
                    feedback && knob <= HEIGHT_KNOB_ZERO;
}
#else
// Capture the mechanical datum once per boot, never re-zero at a raised pose.
static void Balance_Check(int online, uint8_t buttons, uint8_t knob, int ready, uint32_t now)
{
    static int64_t home[6];
    static int calibrated;
    int requested = !(buttons & RC_SWITCH_3_MASK);
    int neutral = (buttons & RC_SWITCH_1_MASK) && (buttons & RC_SWITCH_2_MASK);
    int ok = ready && !g_path_fault && !ctrl.active && neutral;
    int starting = !g_wheel.balancing;
    if (!requested || starting) Height_Reset(knob);
    if (starting && knob > HEIGHT_KNOB_ZERO) ok = 0;
    float actual[6] = {0};
    for (unsigned k = 0; k < JOINT_COUNT; ++k) {
        uint8_t id = joint_ids[k];
        if (joint_tx[id] != CAN_TX_OK || (int32_t)(now - g_torque[id].last_rx) > 10)
            ok = 0;
        if (!requested) continue;
        if (!calibrated) home[id] = EncoderCount(id);
        actual[id] = (EncoderCount(id) - home[id]) * (360.0f / (65536.0f * 8.0f));
        g_joint[id].angle_rad = startup_rad[id] + joint_dir[id]*actual[id]*0.01745329252f;
        if ((starting && fabsf(actual[id]) > 2.0f) || abs((int)g_torque[id].feedback.speed_raw) > 480)
            ok = 0;
    }
    if (requested && ok) {
        if (!Height_Update(knob, g_joint[2].angle_rad, g_joint[1].angle_rad,
                           g_joint[3].angle_rad, g_joint[5].angle_rad))
            ok = 0;
        for (unsigned k = 0; k < JOINT_COUNT; ++k) {
            uint8_t id = joint_ids[k];
            unsigned col = joint_col[id];
            float target = joint_dir[id] * g_height.delta_deg[col];
            g_joint_error_deg[id] = target - actual[id];
            ctrl.feed[id] = joint_dir[id] * 8.0f * g_height.rate_dps[col];
            if (fabsf(g_joint_error_deg[id]) > 5.0f) ok = 0;
        }
    }
    Wheel_BalanceRequest(requested, balance_armed, ok, now);
    if (g_wheel.balancing) calibrated = 1;
    else if (requested) Height_Reset(knob);
    balance_armed = online && !requested && neutral && ok;
}
#endif

// 更新编码器圈数，确认四台电机均已使能、反馈正常且未过温。
static int Motor_GetFeedback(uint32_t now)
{
    int ready = Calibrated();
    for (uint8_t k = 0; k < JOINT_COUNT; ++k)
    {
        uint8_t id = joint_ids[k];
        CanTxResult tx = joint_tx[id];
        if (tx == CAN_TX_OK)
            ctrl.enabled[id] = 1;
        else if (ctrl.active)
            g_path_fault = 4;
        UpdateAngle(id);
        if (!ctrl.enabled[id] || !g_torque[id].received ||
            (int32_t)(now - g_torque[id].last_rx) > 50 ||
            g_torque[id].feedback.temperature_c >= 60)
            ready = 0;
    }
    return ready;
}

static void Trajectory_Start(uint32_t now)
{
    ctrl.point = ctrl.settled = 0;
    g_path_peak_error = 0;
    ctrl.since = now;
    for (uint8_t k = 0; k < JOINT_COUNT; ++k)
    {
        uint8_t id = joint_ids[k];
        ctrl.origin[id] = EncoderCount(id);
    }
    ctrl.active = 1;
    ctrl.stage = APPROACH;
    g_path_cycles = 0;
}

// 上电、失联或故障后，先看到第一杆拨下才接受下一次推上。
static void Motor_CheckState(int ready, uint32_t now)
{
    // 串口中断可能在读取期间发布新帧，确保按键和时间来自同一帧。
    uint32_t frames, last_rx;
    uint8_t buttons, knob, ly, rx;
    do
    {
        frames = g_rc.frames;
        last_rx = g_rc.last_rx_ms;
        buttons = g_rc.buttons_u;
        knob = g_rc.pot_l;
        ly = g_rc.ly;
        rx = g_rc.rx;
    } while (frames != g_rc.frames);
    int online = frames && HAL_GetTick() - last_rx <= RC_TIMEOUT_MS;
    uint8_t down = buttons & RC_SWITCH_1_MASK;
    Wheel_CheckSwitch(online, buttons);
    Wheel_SetSticks(ly, rx);
    Balance_Check(online, buttons, knob, ready, now);
    if (!(buttons & RC_SWITCH_3_MASK)) {
        ctrl.active = ctrl.switch_armed = 0;
        g_left_path_run = 0;
        return;
    }

    if (ctrl.active && !ready)
        g_path_fault = 1;
    if (!ready || g_path_fault || !online || down)
    {
        ctrl.switch_armed = ready && !g_path_fault && online && down;
        ctrl.active = 0;
        g_left_path_run = 0;
    }
    else if (ctrl.switch_armed)
    {
        ctrl.switch_armed = 0;
        Trajectory_Start(now);
        g_left_path_run = 1;
    }
    else if (!g_left_path_run || !ctrl.active)
    {
        ctrl.active = 0;
        g_left_path_run = 0;
    }
}

// 计算四个关节共用的轨迹进度和速率。
static void Trajectory_Update(uint32_t now)
{
    ctrl.duration = ctrl.stage == APPROACH ? APPROACH_MS : TOTAL_MS;
    if (!ctrl.active)
        return;

    ctrl.phase = ctrl.rate = 0;
    g_path_elapsed_ms = now - ctrl.since;
    if (ctrl.stage != APPROACH)
    {
        ctrl.phase = PathPhase(g_path_elapsed_ms, &ctrl.rate);
        if (ctrl.stage == REVERSE)
        {
            ctrl.phase = LAST_POINT - ctrl.phase;
            ctrl.rate = -ctrl.rate;
        }
    }
    ctrl.point = (uint32_t)ctrl.phase;
}

// 对单个关节进行插值，计算跟踪误差和前馈速度。
static void Motor_UpdateJoint(uint8_t id)
{
    unsigned col = joint_col[id];
    int sign = joint_dir[id];
    float actual = (EncoderCount(id) - ctrl.origin[id]) * (360.0f / (65536.0f * 8.0f));
    float from = left_path_deg[ctrl.point][col];
    float step = ctrl.point < LAST_POINT ? left_path_deg[ctrl.point + 1][col] - from : 0;
    // alpha 经 -180° 连续过渡到 -192.85°。
    float start = startup_rad[id] * (180.0f / 3.14159265f);
    float first = left_path_deg[0][col] - (col == 0 ? 360.0f : 0.0f);
    float travel = first - start;
    float target = travel + (from - left_path_deg[0][col]) + (ctrl.phase - ctrl.point) * step;
    float velocity = step * ctrl.rate;
    if (ctrl.stage == APPROACH)
    {
        float u = fminf(1.0f, (float)g_path_elapsed_ms / APPROACH_MS);
        target = travel * u * u * (3.0f - 2.0f * u);
        velocity = travel * 6.0f * u * (1.0f - u) * (1000.0f / APPROACH_MS);
    }
    g_joint[id].startup_rad = startup_rad[id];
    g_joint[id].angle_rad = startup_rad[id] + sign * actual * (3.14159265f / 180.0f);
    target *= sign;
    float error = target - actual;
    ctrl.feed[id] = sign * 8.0f * velocity;
    if (fabsf(error) > g_path_peak_error)
        g_path_peak_error = fabsf(error);
    g_joint_error_deg[id] = error;
    if (fabsf(error) > 0.25f)
        ctrl.reached = 0;
    if (fabsf(error) > 5.0f || abs((int)g_torque[id].feedback.speed_raw) > 480)
        g_path_fault = 2;
}

static void Motor_Control(uint32_t now)
{
    ctrl.reached = 1;
    if (ctrl.active)
    {
        for (uint8_t k = 0; k < JOINT_COUNT; ++k)
            Motor_UpdateJoint(joint_ids[k]);
        if (now - ctrl.since > ctrl.duration + 2500U)
            g_path_fault = 3;
    }
    if (g_path_fault)
    {
        ctrl.active = 0;
        g_left_path_run = 0;
    }
    g_path_stage = ctrl.active ? ctrl.stage : IDLE;
    g_left_path_point = ctrl.point;
}

// 按电机 ID 顺序发送使能、零扭矩或速度指令。
static void Motor_Send(void)
{
    const uint8_t enable[8] = {0x88};
    const uint8_t zero_iq[8] = {0xA1};
    for (uint8_t k = 0; k < JOINT_COUNT; ++k)
    {
        uint8_t id = joint_ids[k];
        const uint8_t *cmd = ctrl.enabled[id] ? zero_iq : enable;
        uint8_t speed_frame[8] = {0xA2};
        uint8_t torque_frame[8] = {0xA1};
        if (BALANCE_JOINT_VMC && g_legs_vmc)
        {
            uint16_t raw = (uint16_t)ctrl.torque_raw[id];
            torque_frame[4] = (uint8_t)raw;
            torque_frame[5] = (uint8_t)(raw >> 8);
            cmd = torque_frame;
        }
        else if (ctrl.active || (!BALANCE_JOINT_VMC && g_wheel.balancing))
        {
            float limit = g_wheel.balancing ? 360.0f : 144.0f;
            float speed_dps = fmaxf(-limit, fminf(limit, ctrl.feed[id] + 40.0f * g_joint_error_deg[id]));
            uint32_t raw = (uint32_t)(int32_t)lroundf(100.0f * speed_dps);
            for (unsigned i = 0; i < 4; ++i)
                speed_frame[4 + i] = (uint8_t)(raw >> (8 * i));
            cmd = speed_frame;
        }
        if (!CanTx_Enqueue(TX_JOINT, 0x140U + id, cmd, 4U, &joint_tx[id])) {
            if (ctrl.active) g_path_fault = 4;
            if (g_wheel.balancing) Wheel_BalanceRequest(1, 0, 0, HAL_GetTick());
        }
        if (g_path_fault)
        {
            ctrl.active = 0;
            g_left_path_run = 0;
        }
    }
}

// 到达阶段终点并连续稳定 25 个周期后切换方向。
static void Trajectory_Advance(uint32_t now)
{
    if (ctrl.active && g_path_elapsed_ms >= ctrl.duration && ctrl.reached)
    {
        if (++ctrl.settled >= 25)
        {
            if (ctrl.stage == REVERSE)
                ++g_path_cycles;
            ctrl.stage = ctrl.stage == FORWARD ? REVERSE : FORWARD;
            ctrl.since = now;
            ctrl.settled = 0;
        }
    }
    else
    {
        ctrl.settled = 0;
    }
}

static void MotorCtrl_Task(void *argument)
{
    (void)argument;
    MotorScan_Start();

    uint32_t next = osKernelGetTickCount();
    for (;;)
    {
        uint32_t now = HAL_GetTick();
        MotorScan_Poll(now);
        int ready = Motor_GetFeedback(now);
        Motor_CheckState(ready, now);
        Trajectory_Update(now);
        Motor_Control(now);
        Motor_Send();
        Wheel_Control(now);
        Trajectory_Advance(now);

        next += 4U;
        if (osDelayUntil(next) != osOK)
        {
            osDelay(4U);
            next = osKernelGetTickCount();
        }
    }
}
