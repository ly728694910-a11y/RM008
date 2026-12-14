#ifndef CAN_TX_H
#define CAN_TX_H

#include <stdint.h>

typedef enum {
    CAN_TX_IDLE, CAN_TX_PENDING, CAN_TX_OK, CAN_TX_FAILED, CAN_TX_CANCELLING
} CanTxResult;

typedef struct {
    uint32_t queued, completed, rejected, expired, errors;
} CanTxStats;

extern volatile CanTxStats g_can_tx;
int CanTx_Init(void);
/* Call from the same motor task that initialized the queue. */
void CanTx_Process(void);

/* 仅由电机任务调用。每帧独占一个静态 result，完成前不可复用。 */
int CanTx_Enqueue(uint16_t id, const uint8_t data[8], uint32_t timeout_ms,
                  volatile CanTxResult *result);
void CanTx_Cancel(volatile CanTxResult *result);

#endif
