#include "can_tx.h"
#include "bsp_can.h"
#include "cmsis_os2.h"
#include <string.h>

enum { TX_WAKE = 1U };

typedef struct {
    uint16_t id;
    uint8_t data[8];
    uint32_t started, timeout_ms;
    volatile CanTxResult *result;
} CanTxFrame;

// 每条总线独立排队，最多有一帧等待硬件完成，两条总线可以并行发送。
typedef struct {
    CAN_HandleTypeDef *can;
    osMessageQueueId_t queue;
    CanTxFrame active;
    uint32_t mailbox;
    volatile uint32_t completed_mailbox;
} TxChannel;

static TxChannel channels[TX_BUS_COUNT] = {
    [TX_JOINT] = {.can = &hcan1},
    [TX_WHEEL] = {.can = &hcan2}
};
volatile CanTxStats g_can_tx[TX_BUS_COUNT];
static osThreadId_t sender;
static void CanTx_Task(void *argument);

int CanTx_Init(void)
{
    static const osThreadAttr_t task = {
        .name = "canTxTask", .stack_size = 1536U, .priority = osPriorityHigh
    };
    static const osMessageQueueAttr_t attrs[] = {
        {.name = "can1TxQueue"}, {.name = "can2TxQueue"}
    };
    if (sender) return 1;
    for (unsigned i = 0; i < TX_BUS_COUNT; ++i) {
        channels[i].queue = osMessageQueueNew(8, sizeof(CanTxFrame), &attrs[i]);
        if (!channels[i].queue ||
            HAL_CAN_ActivateNotification(channels[i].can, CAN_IT_TX_MAILBOX_EMPTY) != HAL_OK)
            return 0;
    }
    sender = osThreadNew(CanTx_Task, NULL, &task);
    return sender != NULL;
}

int CanTx_Enqueue(CanTxBus bus, uint16_t id, const uint8_t data[8],
                  uint32_t timeout_ms, volatile CanTxResult *result)
{
    if ((unsigned)bus >= TX_BUS_COUNT) return 0;
    if (!sender || !data || !result || id > 0x7ffU || !timeout_ms) {
        ++g_can_tx[bus].rejected;
        return 0;
    }
    if (*result == CAN_TX_PENDING) {
        ++g_can_tx[bus].pending_rejected;
        ++g_can_tx[bus].rejected;
        return 0;
    }
    CanTxFrame frame = {.id = id, .started = HAL_GetTick(),
                        .timeout_ms = timeout_ms, .result = result};
    memcpy(frame.data, data, sizeof frame.data);
    *result = CAN_TX_PENDING;
    if (osMessageQueuePut(channels[bus].queue, &frame, 0, 0) != osOK) {
        *result = CAN_TX_FAILED;
        ++g_can_tx[bus].queue_full;
        ++g_can_tx[bus].rejected;
        return 0;
    }
    ++g_can_tx[bus].queued;
    (void)osThreadFlagsSet(sender, TX_WAKE);
    return 1;
}

// 每条总线最多一帧在途。先保存完成邮箱，再唤醒任务，合并唤醒不会丢失完成状态。
static void TxComplete(CAN_HandleTypeDef *can, uint32_t mailbox)
{
    if (!sender || (can != &hcan1 && can != &hcan2)) return;
    CanTxBus bus = can == &hcan1 ? TX_JOINT : TX_WHEEL;
    channels[bus].completed_mailbox = mailbox;
    ++g_can_tx[bus].complete_irq;
    (void)osThreadFlagsSet(sender, TX_WAKE);
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *can) { TxComplete(can, CAN_TX_MAILBOX0); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *can) { TxComplete(can, CAN_TX_MAILBOX1); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *can) { TxComplete(can, CAN_TX_MAILBOX2); }

static void Finish(CanTxBus bus, CanTxResult status)
{
    TxChannel *ch = &channels[bus];
    if (status == CAN_TX_OK) ++g_can_tx[bus].completed;
    else ++g_can_tx[bus].errors;
    *ch->active.result = status;
    ch->active.result = NULL;
}

// 不在任何一条总线上阻塞等待，超时后等硬件释放邮箱再处理下一帧。
static int Service(CanTxBus bus)
{
    TxChannel *ch = &channels[bus];
    CanTxFrame *f = &ch->active;
    if (f->result) {
        if (ch->completed_mailbox != ch->mailbox &&
            HAL_GetTick() - f->started < f->timeout_ms) return 1;
        if (ch->completed_mailbox == ch->mailbox) {
            Finish(bus, CAN_TX_OK);
        } else {
            g_can_tx[bus].timeout_tsr = ch->can->Instance->TSR;
            g_can_tx[bus].timeout_esr = ch->can->Instance->ESR;
            (void)HAL_CAN_AbortTxRequest(ch->can, ch->mailbox);
            ++g_can_tx[bus].mailbox_expired;
            ++g_can_tx[bus].expired;
            Finish(bus, CAN_TX_FAILED);
        }
    }
    if (ch->mailbox && HAL_CAN_IsTxMessagePending(ch->can, ch->mailbox)) return 1;
    while (osMessageQueueGet(ch->queue, f, NULL, 0) == osOK) {
        if (HAL_GetTick() - f->started >= f->timeout_ms) {
            ++g_can_tx[bus].queue_expired;
            ++g_can_tx[bus].expired;
            Finish(bus, CAN_TX_FAILED);
            continue;
        }
        CAN_TxHeaderTypeDef header = {.StdId = f->id, .IDE = CAN_ID_STD,
                                     .RTR = CAN_RTR_DATA, .DLC = 8};
        // 旧邮箱已释放，在提交前仅清除本总线的记录，不改写线程通知。
        ch->completed_mailbox = 0;
        if (HAL_CAN_AddTxMessage(ch->can, &header, f->data, &ch->mailbox) == HAL_OK)
            return 1;
        ++g_can_tx[bus].submit_failed;
        Finish(bus, CAN_TX_FAILED);
    }
    return 0;
}

static void CanTx_Task(void *argument)
{
    (void)argument;
    uint32_t wait = osWaitForever;
    for (;;) {
        (void)osThreadFlagsWait(TX_WAKE, osFlagsWaitAny, wait);
        int busy = Service(TX_JOINT);
        busy |= Service(TX_WHEEL);
        wait = busy ? 1U : osWaitForever;
    }
}
