#include "app_tasks.h"
#include "motor_ctrl.h"

#define APP_ENABLE_MOTOR_CTRL 1U

void App_Tasks_Init(void)
{
#if APP_ENABLE_MOTOR_CTRL != 0U
    MotorCtrl_TaskCreate();
#endif
}
