#include "motor_scan.h"
#include "motor_torque.h"
#include "bsp_can.h"

volatile MotorScan g_motor_scan;
static uint32_t started;

void MotorScan_Start(void)
{
    g_motor_scan = (MotorScan){0};
    started = HAL_GetTick();
}

// 关节用现有零电流应答，C620 主动广播。首轮扫描后持续刷新在线状态。
void MotorScan_Poll(uint32_t now)
{
    uint8_t joints = 0, wheels = 0;
    for (unsigned id = 1; id <= MOTOR_SCAN_MAX_ID; ++id) {
        if (id != 4 && g_torque[id].received && (int32_t)(now - g_torque[id].last_rx) <= 50)
            joints |= 1U << id;
    }
    for (unsigned i = 0; i < WHEEL_COUNT; ++i) {
        WheelFeedback m = M3508_Read(i);
        g_motor_scan.wheels[i] = m;
        if (m.received >= 3 && (int32_t)(now - m.last_rx) <= 20)
            wheels |= 1U << i;
    }
    g_motor_scan.joint_mask = joints;
    g_motor_scan.wheel_mask = wheels;
    if ((joints == 0x2E && wheels == 3) || now - started >= 1000U)
        g_motor_scan.done = 1;
}

void BSP_CAN_OnRxFrame(CAN_HandleTypeDef *hcan,
                       const CAN_RxHeaderTypeDef *header, const uint8_t *data)
{
    if (header->DLC != 8) return;
    uint32_t id = header->StdId;
    if (hcan == &hcan2) {
        M3508_ParseFeedback(id, data, HAL_GetTick());
    } else if (hcan == &hcan1 &&
               (id == 0x141 || id == 0x142 || id == 0x143 || id == 0x145) &&
               (data[0] == TORQUE_CMD || data[0] == 0xA2 || data[0] == 0xA4)) {
        MotorTorque_Feedback((uint8_t)(id - 0x140), data);
    }
}
