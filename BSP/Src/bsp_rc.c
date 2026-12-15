#include "bsp_rc.h"
#include "usart.h"
#include <string.h>

volatile RcReceiver g_rc;
static uint8_t buffers[2][64];
static uint8_t current;
static uint8_t frame[RC_FRAME_SIZE];
static unsigned used;

// CRC-8，初值 0，多项式 0x07，高位在前。
static uint8_t FrameCRC(void)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < RC_FRAME_SIZE - 1; ++i) {
        crc ^= frame[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x07 : 0));
    }
    return crc;
}

static void SaveFrame(void)
{
    for (unsigned i = 0; i < RC_FRAME_SIZE; ++i) g_rc.raw[i] = frame[i];
    g_rc.lx = frame[2];
    g_rc.ly = frame[3];
    g_rc.rx = frame[4];
    g_rc.ry = frame[5];
    g_rc.pot_l = frame[6];
    g_rc.pot_r = frame[7];
    g_rc.buttons_u = frame[8];
    g_rc.buttons_l = frame[9];
    g_rc.mode = frame[10];
    g_rc.last_rx_ms = HAL_GetTick();
    ++g_rc.frames;
}

// 空闲中断可能落在一帧中间。保留残帧，校验失败时从下一个可能的帧头继续。
static void ReceiveByte(uint8_t byte)
{
    if (!used && byte != 0x12) return;
    if (used == 1 && byte != 0x13) {
        used = (byte == 0x12);
        return;
    }
    frame[used++] = byte;
    if (used < RC_FRAME_SIZE) return;
    if (FrameCRC() == frame[RC_FRAME_SIZE - 1]) {
        SaveFrame();
        used = 0;
        return;
    }
    ++g_rc.crc_errors;
    unsigned i = 1;
    while (i < used) {
        if (frame[i] == 0x12 && (i + 1 == used || frame[i + 1] == 0x13)) break;
        ++i;
    }
    used -= i;
    if (used) memmove(frame, frame + i, used);
}

void BSP_RC_Start(void)
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, buffers[current], sizeof buffers[0]) == HAL_OK)
        __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    else
        ++g_rc.start_errors;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != &huart2 || HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;
    const uint8_t *data = buffers[current];
    current ^= 1U;
    BSP_RC_Start();
    g_rc.bytes += size;
    for (unsigned i = 0; i < size; ++i) ReceiveByte(data[i]);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart2) return;
    ++g_rc.uart_errors;
    used = 0;
    BSP_RC_Start();
}
