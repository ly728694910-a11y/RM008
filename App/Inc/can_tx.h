#ifndef CAN_TX_H
#define CAN_TX_H

#include <stdint.h>

typedef enum {
    CAN_TX_IDLE, CAN_TX_PENDING, CAN_TX_OK, CAN_TX_FAILED
} CanTxResult;

typedef struct {
    uint32_t queued, completed, rejected, expired, errors;
    uint32_t queue_expired, mailbox_expired, complete_irq;
    uint32_t pending_rejected, queue_full, submit_failed;
    uint32_t timeout_tsr, timeout_esr;
} CanTxStats;

typedef enum { TX_JOINT, TX_WHEEL, TX_BUS_COUNT } CanTxBus;
extern volatile CanTxStats g_can_tx[TX_BUS_COUNT];
int CanTx_Init(void);
// 每个周期指令使用独立的静态 result，在发送结束前不能复用。
int CanTx_Enqueue(CanTxBus bus, uint16_t id, const uint8_t data[8],
                  uint32_t timeout_ms, volatile CanTxResult *result);
#endif
