#include "motor_scan.h"
#include "motor_torque.h"
#include "bsp_can.h"
#include "can_tx.h"

enum
{
    BASE_ID = 0x140,
    READ_STATUS = 0x9C,
    STARTUP_MS = 1000,
    SLOT_MS = 20
};
volatile MotorScan g_motor_scan;

static uint32_t started;
static volatile CanTxResult scan_tx, motor_tx[MOTOR_SCAN_MAX_ID + 1];
static uint8_t next_id;
static volatile uint8_t waiting_id;

enum
{
    STOP = 0x81,
    STOP_KEY = 0x53540004u
};
enum
{
    IDLE_PHASE = 0,
    STOP_PHASE = 3,
    VERIFY_PHASE,
    STOPPED_PHASE,
    TORQUE_PHASE
};
typedef struct
{
    uint32_t command, phase, fault, stopped;
} MotorRun;
volatile MotorRun motor_run;
static uint32_t begin, last_tx;
static volatile uint32_t active_mask, ack_mask, stopped_mask;
static volatile uint32_t stop_rx[MOTOR_SCAN_MAX_ID + 1];

static int Send(uint8_t id, uint8_t cmd, uint16_t value)
{
    uint8_t bytes[8] = {cmd, 0, 0, 0, (uint8_t)value, (uint8_t)(value >> 8), 0, 0};
    return CanTx_Enqueue(BASE_ID + id, bytes, TORQUE_PERIOD_MS, &motor_tx[id]);
}

static void RunPoll(void)
{
    if (!active_mask || g_motor_scan.failed_id || motor_run.phase == STOPPED_PHASE)
        return;

    uint32_t now = HAL_GetTick();
    if (motor_run.phase == IDLE_PHASE)
    {
        for (uint8_t i = 0; i < g_motor_scan.count; ++i)
            MotorTorque_Begin(g_motor_scan.ids[i], now);
        motor_run.phase = TORQUE_PHASE;
    }

    if (motor_run.phase == TORQUE_PHASE)
    {
        /* The task sends the checked command. Only scan and stop frames are sent here. */
        int16_t iq;
        if (motor_run.command != STOP_KEY && MotorTorque_Task(4, now, &iq))
            return;
        if (g_torque[4].fault)
            motor_run.fault = 10 + g_torque[4].fault;
        /* Stop the entire group on command or fault. */
        motor_run.command = 0;
        for (uint8_t i = 0; i < g_motor_scan.count; ++i)
        {
            uint8_t id = g_motor_scan.ids[i];
            CanTx_Cancel(&motor_tx[id]);
            g_torque[id].target_nm = 0;
            g_torque[id].command_raw = 0;
        }
        ack_mask = stopped_mask = 0;
        motor_run.phase = STOP_PHASE;
        begin = now;
        last_tx = now - 10;
    }

    if (now - last_tx < 10)
        return;
    last_tx = now;
    uint32_t t = now - begin;
    if (t < 800)
    {
        uint8_t command = t < 200 ? TORQUE_CMD : t < 400 ? STOP
                                                         : READ_STATUS;
        if (command == READ_STATUS)
            motor_run.phase = VERIFY_PHASE;
        for (uint8_t i = 0; i < g_motor_scan.count; ++i)
            (void)Send(g_motor_scan.ids[i], command, 0);
    }
    else
    {
        motor_run.stopped = stopped_mask == active_mask && ack_mask == active_mask;
        for (uint8_t i = 0; i < g_motor_scan.count; ++i)
        {
            if ((int32_t)(now - stop_rx[g_motor_scan.ids[i]]) > 50)
                motor_run.stopped = 0;
        }
        if (!motor_run.stopped)
            motor_run.fault = 5;
        motor_run.phase = STOPPED_PHASE;
    }
}

int MotorScan_TorqueActive(void)
{
    return motor_run.phase == TORQUE_PHASE && !motor_run.fault;
}

void MotorScan_Start(void)
{
    waiting_id = 0;
    active_mask = ack_mask = stopped_mask = 0;
    motor_run = (MotorRun){0};
    for (uint8_t id = 1; id <= MOTOR_SCAN_MAX_ID; ++id)
        motor_tx[id] = CAN_TX_IDLE;
    g_motor_scan = (MotorScan){0};
    started = HAL_GetTick();
    next_id = MOTOR_SCAN_FIRST_ID;
}

static void Fail(uint8_t id)
{
    waiting_id = 0;
    g_motor_scan.can_esr = hcan1.Instance->ESR;
    g_motor_scan.failed_id = id;
    g_motor_scan.done = 1;
}

void MotorScan_Poll(void)
{
    if (g_motor_scan.done)
    {
        RunPoll();
        return;
    }
    if (!next_id)
    {
        return;
    }
    uint32_t now = HAL_GetTick();
    if (now - started < (next_id == MOTOR_SCAN_FIRST_ID ? STARTUP_MS : SLOT_MS))
    {
        return;
    }
    waiting_id = 0;
    if (next_id > MOTOR_SCAN_FIRST_ID && scan_tx != CAN_TX_OK)
    {
        Fail(next_id - 1);
        return;
    }
    if (next_id > MOTOR_SCAN_MAX_ID)
    {
        g_motor_scan.done = 1;
        return;
    }

    uint8_t data[8] = {READ_STATUS};
    started = now;
    waiting_id = next_id;
    if (!CanTx_Enqueue(BASE_ID + next_id, data, SLOT_MS, &scan_tx))
    {
        Fail(next_id);
        return;
    }
    ++next_id;
}

static uint16_t ReadLE16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

void BSP_CAN_OnRxFrame(CAN_HandleTypeDef *hcan,
                       const CAN_RxHeaderTypeDef *header, const uint8_t *data)
{
    /* Joint startup receives A1/A2 replies without starting the scanner.
       Left leg: ID 1 (beta), ID 2 (alpha); right leg: ID 3 (alpha), ID 5 (beta). */
    if (motor_run.phase == IDLE_PHASE && hcan == &hcan1 && header->DLC == 8 &&
        (header->StdId == BASE_ID + 1 || header->StdId == BASE_ID + 2 ||
         header->StdId == BASE_ID + 3 || header->StdId == BASE_ID + 5) &&
        (data[0] == TORQUE_CMD || data[0] == 0xA2U || data[0] == 0xA4U)) {
        MotorTorque_Feedback((uint8_t)(header->StdId - BASE_ID), data);
        return;
    }
    /* BSP already checks for standard data frames. Accept one reply per slot. */
    uint8_t id = waiting_id;
    if (hcan != &hcan1 || header->DLC != 8 || header->StdId < BASE_ID + MOTOR_SCAN_FIRST_ID ||
        header->StdId > BASE_ID + MOTOR_SCAN_MAX_ID)
        return;
    uint8_t node = (uint8_t)(header->StdId - BASE_ID);
    uint32_t bit = 1U << node;
    if (motor_run.phase && !(active_mask & bit))
        return;
    /* Direct Iq mode sends A1 without starting the scan. */
    if ((motor_run.phase == TORQUE_PHASE || motor_run.phase == IDLE_PHASE) &&
        data[0] == TORQUE_CMD)
    {
        MotorTorque_Feedback(node, data);
        return;
    }
    if (motor_run.phase == STOP_PHASE || motor_run.phase == VERIFY_PHASE)
    {
        if (data[0] == STOP)
        {
            ack_mask |= bit;
        }
        if (motor_run.phase == VERIFY_PHASE && data[0] == READ_STATUS)
        {
            int16_t speed = (int16_t)ReadLE16(data + 4);
            if (speed >= -2 && speed <= 2)
                stopped_mask |= bit;
            else
                stopped_mask &= ~bit;
            stop_rx[node] = HAL_GetTick();
        }
    }
    if (!id || node != id || (active_mask & bit) || data[0] != READ_STATUS)
    {
        return;
    }
    waiting_id = 0;
    g_motor_scan.status[id] = (MotorStatus){
        .temperature_c = (int8_t)data[1],
        .iq_raw = (int16_t)ReadLE16(data + 2),
        .speed_raw = (int16_t)ReadLE16(data + 4),
        .encoder_raw = ReadLE16(data + 6)};
    active_mask |= bit;
    g_motor_scan.ids[g_motor_scan.count] = id;
    ++g_motor_scan.count;
}
