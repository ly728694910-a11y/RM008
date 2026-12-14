#include "bsp_can.h"

enum { CAN2_FILTER_BANK = 14 };

static HAL_StatusTypeDef StartWithRxNotification(CAN_HandleTypeDef *hcan)
{
    HAL_StatusTypeDef status = HAL_CAN_Start(hcan);
    if (status != HAL_OK) {
        return status;
    }

    status = HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
    if (status != HAL_OK) {
        (void)HAL_CAN_Stop(hcan);
    }

    return status;
}

HAL_StatusTypeDef BSP_CAN_Start(void)
{
    /* A zero ID and mask accept all frames into FIFO0. */
    CAN_FilterTypeDef filter = {
        .FilterBank = 0,
        .FilterMode = CAN_FILTERMODE_IDMASK,
        .FilterScale = CAN_FILTERSCALE_32BIT,
        .FilterFIFOAssignment = CAN_FILTER_FIFO0,
        .FilterActivation = ENABLE,
        .SlaveStartFilterBank = CAN2_FILTER_BANK,
    };

    /* Both instances share the filter registers on CAN1. */
    HAL_StatusTypeDef status = HAL_CAN_ConfigFilter(&hcan1, &filter);
    if (status != HAL_OK) {
        return status;
    }

    filter.FilterBank = CAN2_FILTER_BANK;
    status = HAL_CAN_ConfigFilter(&hcan1, &filter);
    if (status != HAL_OK) {
        return status;
    }

    status = StartWithRxNotification(&hcan1);
    if (status != HAL_OK) {
        return status;
    }

    status = StartWithRxNotification(&hcan2);
    if (status != HAL_OK) {
        (void)HAL_CAN_DeactivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
        (void)HAL_CAN_Stop(&hcan1);
    }

    return status;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, data) == HAL_OK &&
        header.IDE == CAN_ID_STD && header.RTR == CAN_RTR_DATA &&
        header.DLC <= sizeof(data)) {
        BSP_CAN_OnRxFrame(hcan, &header, data);
    }
}

__weak void BSP_CAN_OnRxFrame(CAN_HandleTypeDef *hcan,
                              const CAN_RxHeaderTypeDef *header,
                              const uint8_t *data)
{
    (void)hcan;
    (void)header;
    (void)data;
}
