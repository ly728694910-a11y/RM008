#include "app_tasks.h"
#include "motor_ctrl.h"
#include "can_tx.h"
#include "main.h"

#define APP_ENABLE_MOTOR_CTRL 1U

void App_Tasks_Init(void)
{
#if APP_ENABLE_MOTOR_CTRL != 0U
    if (!CanTx_Init())
        Error_Handler();
    MotorCtrl_TaskCreate();
#endif
}
