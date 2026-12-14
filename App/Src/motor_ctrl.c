#include "motor_ctrl.h"

#include "cmsis_os2.h"
#include "can_tx.h"
#include "main.h"
#include "motor_torque.h"
#include <stddef.h>

static osThreadId_t s_motor_ctrl_task_handle;
static const osThreadAttr_t s_motor_ctrl_task_attributes = {
    .name = "motorCtrlTask",
    .stack_size = 512U * 4U,
    .priority = (osPriority_t)osPriorityRealtime,
};

static void MotorCtrl_Task(void *argument);

void MotorCtrl_TaskCreate(void)
{
    if (s_motor_ctrl_task_handle == NULL)
    {
        s_motor_ctrl_task_handle = osThreadNew(MotorCtrl_Task, NULL, &s_motor_ctrl_task_attributes);
        if (s_motor_ctrl_task_handle == NULL)
            Error_Handler();
    }
}

static void MotorCtrl_Task(void *argument)
{
    const uint32_t period = 4;
    uint32_t next = osKernelGetTickCount();
    (void)argument;

    // 初始化CAN发送队列
    if (!CanTx_Init())
    {
        Error_Handler();
    }

    // 发送状态
    static volatile CanTxResult result = CAN_TX_IDLE;

    int16_t iq = 0;

    // CAN发送数据
    uint8_t data[8] = {0xA1, 0, 0, 0, 0, 0, 0, 0};

    for (;;)
    {
        int16_t speed = g_torque[4].feedback.speed_raw;

        // 转换为输出轴转速 rpm，按8:1减速比计算
        float rpm = speed / 48.0f;
        int got_feedback = (g_torque[4].received > 0);
        int feedback_timeout = ((int32_t)(HAL_GetTick() - g_torque[4].last_rx) > 50);
        if (got_feedback && feedback_timeout)
            g_torque[4].fault = 1;

        int feedback_ok = got_feedback && (g_torque[4].fault == 0);

        if (feedback_ok && (rpm <= 40) && (rpm >= -40))
            iq = 40; // 通信正常：持续发 iq=4
        else
            iq = 0; // 没通过信或出过故障：不发扭矩

        // 打包Iq数据
        data[4] = (uint16_t)iq & 0xFF;
        data[5] = (uint16_t)iq >> 8;

        // 将4号电机的数据写入队列
        CanTx_Enqueue(0x144, data, 4, &result);

        // 从队列取出数据，发送到CAN邮箱
        CanTx_Process();

        // 4ms周期调度
        next += period;

        if (osDelayUntil(next) != osOK)
        {
            osDelay(period);
            next = osKernelGetTickCount();
        }
    }
}
