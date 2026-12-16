#include "usart.h"
#include "bsp_rc.h"
#include "bsp_imu.h"

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;
    if (uart == &huart2) BSP_RC_OnReceive(size);
    else if (uart == &huart6) BSP_IMU_OnReceive(size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart2) BSP_RC_OnError();
    else if (uart == &huart6) BSP_IMU_OnError();
}
