/**
*@file RobotState.c
*@brief 轮腿整车状态机
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-12-5
*
*第一级：无力或工作。第二级：正常或自救。第三级：正常时选底盘运动模式。
**/
#include "RobotState.h"
#include "Remote_control.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

#define RC_ROBOT_MODE_CHANNEL 0

RobotFSM_t RobotFSM = {
    .robotState  = RobotState_e_Powerless,
    .workState   = WorkState_e_Normal,
    .chassisMode = ChassisMode_e_GimbalCar
};

extern volatile uint8_t rc_online;

// 读取一次完整状态供本周期使用
RobotFSM_t RobotFSM_GetState(void)
{
    RobotFSM_t state;
    taskENTER_CRITICAL();
    state = RobotFSM;
    taskEXIT_CRITICAL();
    return state;
}

// 收集状态切换输入
static void GetFSM_Input(RobotFSM_Input_t *input, const RC_ctrl_t *rc_p)
{
    RC_OnlineCheck();
    input->rcOnline = rc_online;
    input->RobotState_Channel = rc_p->rc.s[RC_ROBOT_MODE_CHANNEL];

    // TODO(姿态检测): 在这里写入已确认的翻倒与直立结果。
    // input->isFallen  = ...;
    // input->isUpright = ...;
}

/**
 * @brief 按遥控与姿态输入更新三级状态
 * @param fsm   整车状态
 * @param input 本周期判定输入
 * @return 无
 */
static void RobotFSM_Update(RobotFSM_t *fsm, const RobotFSM_Input_t *input)
{
    bool up = switch_is_up(input->RobotState_Channel);
    bool down = switch_is_down(input->RobotState_Channel);

    // 遥控离线、拨杆回中或拨杆值无效时回到无力态
    if (!input->rcOnline || (!up && !down))
    {
        fsm->robotState = RobotState_e_Powerless;
        fsm->workState = WorkState_e_Normal;
        return;
    }

    // 一级：姿态确认后才允许从无力进入工作
    switch (fsm->robotState)
    {
        case RobotState_e_Powerless:
            if (!input->isFallen && !input->isUpright) return;
            fsm->robotState = RobotState_e_Working;
            fsm->workState = input->isFallen ? WorkState_e_Recovery : WorkState_e_Normal;
            break;

        case RobotState_e_Working:
            break;

        default:
            fsm->robotState = RobotState_e_Powerless;
            fsm->workState = WorkState_e_Normal;
            return;
    }

    // 二级：翻倒进自救，确认直立后回正常
    switch (fsm->workState)
    {
        case WorkState_e_Normal:
            if (input->isFallen) fsm->workState = WorkState_e_Recovery;
            break;

        case WorkState_e_Recovery:
            if (input->isUpright && !input->isFallen) fsm->workState = WorkState_e_Normal;
            break;

        default:
            fsm->robotState = RobotState_e_Powerless;
            fsm->workState = WorkState_e_Normal;
            return;
    }

    // 三级：正常运行时，向上跟随云台，向下小陀螺
    if (fsm->workState == WorkState_e_Normal)
    {
        fsm->chassisMode = up ? ChassisMode_e_GimbalCar : ChassisMode_e_Spinner;
        // TODO(键鼠): 在这里将键鼠模式请求映射到 chassisMode。
    }
}

void RobotTotalState_Task(void *argument)
{
    (void)argument;
    const RC_ctrl_t *rc_p = get_remote_control_point();
    RobotFSM_Input_t input = {0};
    RobotFSM_t state = RobotFSM_GetState();

    while (1)
    {
        GetFSM_Input(&input, rc_p);
        RobotFSM_Update(&state, &input);

        taskENTER_CRITICAL();
        RobotFSM = state;
        taskEXIT_CRITICAL();

        osDelay(1);
    }
}
