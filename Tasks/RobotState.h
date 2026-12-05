/**
*@file RobotState.h
*@brief 轮腿整车状态机
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-10-13
*
*定义整车模式枚举与状态查询接口。
**/
#ifndef __ROBOTSTATE_H
#define __ROBOTSTATE_H

#include <stdbool.h>
#include <stdint.h>

// 一级：整车状态
typedef enum {
    RobotState_e_Powerless = 0,
    RobotState_e_Working
} RobotState_e;

// 二级：工作状态
typedef enum {
    WorkState_e_Normal = 0,
    WorkState_e_Recovery
} WorkState_e;

// 三级：底盘运动模式
typedef enum {
    ChassisMode_e_GimbalCar = 1,
    ChassisMode_e_Spinner   = 2
} ChassisMode_e;

// 整车状态机
typedef struct {
    RobotState_e   robotState;
    WorkState_e    workState;
    ChassisMode_e  chassisMode;
} RobotFSM_t;

// 整车状态机判定输入结构体
typedef struct {
    bool rcOnline;      		// 遥控器在线情况
	int8_t RobotState_Channel;	// 车辆状态拨杆

    bool isFallen;      		// 已确认翻车
    bool isUpright;     		// 已确认恢复稳定
} RobotFSM_Input_t;

void RobotTotalState_Task(void *argument);

// 一次读取三级状态，供腿任务判断本周期控制模式
RobotFSM_t RobotFSM_GetState(void);

#endif
