#ifndef BSP_RC_H
#define BSP_RC_H

#include <stdint.h>

enum { RC_FRAME_SIZE = 12 };

typedef struct {
    uint8_t raw[RC_FRAME_SIZE];  // 最近一帧通过 CRC 校验的原始数据
    uint8_t lx, ly, rx, ry;
    uint8_t pot_l, pot_r, buttons_u, buttons_l, mode;
    uint32_t bytes, frames, crc_errors, uart_errors, start_errors;
    uint32_t last_rx_ms;
} RcReceiver;

// 停止接收时保留上次的值，控制任务需检查有效帧时间。
extern volatile RcReceiver g_rc;
void BSP_RC_Start(void);
void BSP_RC_OnReceive(uint16_t size);
void BSP_RC_OnError(void);

#endif
