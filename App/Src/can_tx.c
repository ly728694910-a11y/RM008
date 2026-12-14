#include "can_tx.h"

#include "bsp_can.h"
#include "cmsis_os2.h"
#include <string.h>

enum
{
    TX_QUEUE_DEPTH = 32,
    TX_MAILBOX_FLAGS = 7U
};

typedef struct
{
    uint16_t id;
    uint8_t data[8];
    uint32_t started, timeout_ms;
    volatile CanTxResult *result;
} CanTxFrame;

volatile CanTxStats g_can_tx;
static osMessageQueueId_t s_queue;
static osThreadId_t s_sender;

int CanTx_Init(void)
{
    static const osMessageQueueAttr_t attrs = {.name = "canTxQueue"};
    if (s_queue == NULL)
    {
        s_queue = osMessageQueueNew(TX_QUEUE_DEPTH, sizeof(CanTxFrame), &attrs);
    }
    if (s_queue == NULL)
        return 0;
    s_sender = osThreadGetId();
    return s_sender != NULL &&
           HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY) == HAL_OK;
}

int CanTx_Enqueue(uint16_t id, const uint8_t data[8], uint32_t timeout_ms,
                    volatile CanTxResult *result)
{
    if (!s_queue || !result || !data || id > 0x7FFU || !timeout_ms ||
        *result == CAN_TX_PENDING || *result == CAN_TX_CANCELLING)
    {
        ++g_can_tx.rejected;
        return 0;
    }
    CanTxFrame frame = {.id = id, .started = HAL_GetTick(), .timeout_ms = timeout_ms, .result = result};
    memcpy(frame.data, data, sizeof(frame.data));
    *result = CAN_TX_PENDING;
    if (osMessageQueuePut(s_queue, &frame, 0U, 0U) != osOK)
    {
        *result = CAN_TX_FAILED;
        ++g_can_tx.rejected;
        return 0;
    }
    ++g_can_tx.queued;
    return 1;
}

/* 同一任务在处理队列前标记取消，避免发出本周期已入队的旧指令。 */
void CanTx_Cancel(volatile CanTxResult *result)
{
    if (result && *result == CAN_TX_PENDING)
        *result = CAN_TX_CANCELLING;
}

static void TxComplete(CAN_HandleTypeDef *hcan, uint32_t mask)
{
    if (hcan == &hcan1 && s_sender)
        (void)osThreadFlagsSet(s_sender, mask);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan)
{
    TxComplete(hcan, CAN_TX_MAILBOX0);
}
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan)
{
    TxComplete(hcan, CAN_TX_MAILBOX1);
}
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan)
{
    TxComplete(hcan, CAN_TX_MAILBOX2);
}

static int Transmit(CanTxFrame *frame)
{
    CAN_TxHeaderTypeDef header = {.StdId = frame->id, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8};
    uint32_t mailbox;
    (void)osThreadFlagsClear(TX_MAILBOX_FLAGS);
    uint32_t age = HAL_GetTick() - frame->started;
    if (age >= frame->timeout_ms || *frame->result == CAN_TX_CANCELLING)
    {
        ++g_can_tx.expired;
        return 0;
    }
    if (HAL_CAN_AddTxMessage(&hcan1, &header, frame->data, &mailbox) != HAL_OK)
        return 0;

    /* 发送中断通知对应邮箱。超时撤销硬件自动重发。 */
    age = HAL_GetTick() - frame->started;
    if (age < frame->timeout_ms)
    {
        uint32_t ticks = ((frame->timeout_ms - age) * osKernelGetTickFreq() + 999U) / 1000U;
        uint32_t flags = osThreadFlagsWait(mailbox, osFlagsWaitAny, ticks);
        if (!(flags & osFlagsError) && (flags & mailbox))
            return 1;
    }
    (void)HAL_CAN_AbortTxRequest(&hcan1, mailbox);
    return 0;
}

static void ProcessFrame(CanTxFrame *frame)
{
    int ok = Transmit(frame);
    if (ok)
        ++g_can_tx.completed;
    else
        ++g_can_tx.errors;
    *frame->result = ok ? CAN_TX_OK : CAN_TX_FAILED;
}

void CanTx_Process(void)
{
    CanTxFrame frame;
    /* No wait for new messages. Transmit still waits for a bounded TX IRQ. */
    while (osMessageQueueGet(s_queue, &frame, NULL, 0U) == osOK)
        ProcessFrame(&frame);
}
