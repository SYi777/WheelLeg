/**
*@file RobotState.c
*@brief 整车状态任务，目前更新遥控器在线状态
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#include "RobotState.h"
#include "Leg_Tasks.h"
#include "Remote_control.h"
#include "DM8009.h"
#include "3508_CtrlApplications.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>


static RobotState_t robot_state;
extern volatile uint8_t rc_online;
extern INS_t INS;

// 初始化整车状态机
void RobotState_Init(void)
{
    robot_state.power = ROBOT_POWERLESS;
    robot_state.mode = ROBOT_BALANCE;
    robot_state.yaw_mode = YAW_DEPART;
}



void RobotTotalState_Task(void *argument)
{
    (void)argument;
	RobotState_Init();
	const RC_ctrl_t *rc = get_remote_control_point();

    while (1)
    {
        RC_OnlineCheck();
		if(HardwareReady())
		{
		
		}
		else
		{
			robot_state.power = ROBOT_POWERLESS;
		}
		
		
        osDelay(1U);
    }
}
// 检查遥控在线、电机反馈和双腿几何
bool HardwareReady(void)
{
    return rc_online && Leg_MotorsReady();
}
// 翻倒检测，返回值为0：未翻倒 1：翻倒
bool Tipping_detection(INS_t *ins)
{
    // TODO 接入实车翻倒判据
    (void)ins;
    return false;
}
// 整车状态机结构体指针
const RobotState_t* get_robotstate_point(void)
{
	return &robot_state;
}
