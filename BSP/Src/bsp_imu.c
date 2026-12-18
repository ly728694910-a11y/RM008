#include "bsp_imu.h"
#include "bsp_time.h"
#include "usart.h"
#include "cmsis_os2.h"
#include <string.h>

volatile ImuRxStats g_imu_rx;
static uint8_t dma[2][IMU_RX_SIZE];
static unsigned active;
static volatile uint8_t retry;
static uint32_t sequence;

// 二值信号量只通知任务，实际数据保存在队列中，IMU_Task 每次读空队列。
static osSemaphoreId_t rx_ready;
enum { BLOCKS = 8 };
static ImuBlock queue[BLOCKS];
static volatile unsigned head, tail;

static void StartDMA(void)
{
    retry = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart6, dma[active], IMU_RX_SIZE) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart6.hdmarx, DMA_IT_HT);
    } else {
        ++g_imu_rx.start_errors;
        retry = 1;
    }
}

int BSP_IMU_Init(void)
{
    static const osSemaphoreAttr_t attrs = {.name = "imuRxReady"};
    rx_ready = osSemaphoreNew(1U, 0U, &attrs);
    if (!rx_ready) return 0;
    StartDMA();
    return 1;
}

void BSP_IMU_Wait(void)
{
    // 正常时阻塞等待，仅在 DMA 启动失败时定时重试。
    (void)osSemaphoreAcquire(rx_ready, retry ? 1U : osWaitForever);
    if (retry) StartDMA();
}

void BSP_IMU_OnReceive(uint16_t size)
{
    const uint32_t rx_us = BSP_TimeUs();
    const uint32_t tick = HAL_GetTick();
    const uint8_t *src = dma[active];
    active ^= 1U;
    StartDMA();
    ++sequence;
    g_imu_rx.bytes += size;
    unsigned next = (head + 1U) % BLOCKS;
    if (next == tail || size > IMU_RX_SIZE) {
        ++g_imu_rx.dropped;
        (void)osSemaphoreRelease(rx_ready);
        return;
    }
    ImuBlock *slot = &queue[head];
    memcpy(slot->data, src, size);
    slot->size = size;
    slot->tick = tick;
    slot->rx_us = rx_us;
    BSP_IMU_CaptureMotors(slot->motors);
    slot->sequence = sequence;
    __DMB();
    head = next;
    (void)osSemaphoreRelease(rx_ready);
}

void BSP_IMU_OnError(void)
{
    ++g_imu_rx.uart_errors;
    ++sequence; // 下一批数据不能拼接到出错前的半帧。
    StartDMA();
    (void)osSemaphoreRelease(rx_ready);
}

int BSP_IMU_Read(ImuBlock *block)
{
    if (head == tail) return 0;
    __DMB();
    *block = queue[tail];
    __DMB();
    tail = (tail + 1U) % BLOCKS;
    return 1;
}
