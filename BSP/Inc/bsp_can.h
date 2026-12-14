#ifndef BSP_CAN_H
#define BSP_CAN_H

#include "can.h"

/* Call once after MX_CAN1_Init() and MX_CAN2_Init(). */
HAL_StatusTypeDef BSP_CAN_Start(void);

/* Optional application hook for standard data frames, called from the RX ISR.
 * The header and payload are valid only during the call.
 */
void BSP_CAN_OnRxFrame(CAN_HandleTypeDef *hcan,
                       const CAN_RxHeaderTypeDef *header,
                       const uint8_t *data);

#endif
