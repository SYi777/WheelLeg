/**
*@file RobotState.h
*@brief 整车状态任务入口
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#ifdef __cplusplus
extern "C" {
#endif
	
#include <stdint.h>
#include <stdbool.h>
#include "INS_task.h"
	
typedef enum
{
    ROBOT_POWERLESS = 0,   	// 第一层：无力
    ROBOT_WORKING          	// 第一层：执行选中的模式
} RobotPower_e;
	
typedef enum
{
    ROBOT_BALANCE = 0,    	// 正常站立、移动、转向和升降
    ROBOT_RECOVERY,      	// 翻身、双腿归位，完成后切到 BALANCE
    ROBOT_SINGLE_SUPPORT, 	// 单轮接地时的支撑控制
    ROBOT_FLIGHT,        	// 双轮被动离地时的姿态控制
    ROBOT_JUMP          	// 主动跳跃：预压、起跳、收腿、落地
} RobotMode_e;

typedef enum
{
    YAW_DEPART = 0,         // 独立转向
    YAW_FOLLOW,             // 跟随云台
    YAW_SPIN                // 小陀螺
} RobotYawMode_e;

//-----------------状态机和腿部状态交换结构体-------------------------
// RobotState写入，leg读取
typedef struct
{
    volatile RobotPower_e 	power;
    volatile RobotMode_e 	mode;
    RobotYawMode_e 			yaw_mode;
} RobotState_t;


void RobotState_Init(void);
bool HardwareReady(void);
bool Tipping_detection(INS_t *ins);
const RobotState_t* get_robotstate_point(void);
void RobotTotalState_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif
