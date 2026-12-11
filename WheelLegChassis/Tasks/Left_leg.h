/**
*@file Left_leg.h
*@brief 旧版左腿控制状态结构体
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
*
*定义旧版左腿角度控制状态，当前平衡任务不使用。
**/
#ifndef __LEFT_LEG_H
#define __LEFT_LEG_H
#include "8009_CtrlApplications.h"
#include "pid.h"

// 左腿控制结构体: 角度反馈、目标角度、PID 控制器与输出
typedef struct
{
	// 输入: 传感器角度指针, 用于初始化
	const fp32 *AnglePoint;
	
	// 状态: 当前绝对角度与目标绝对角度
	fp32 Now_AbsoluteAngle;
	fp32 Wanted_AbsoluteAngle;
	
	// PID 控制器
	pid_type_def angle_pid;
	
	// 输出: 力矩指令与无力标志
	int16_t Torque_out;
	uint8_t noPowerflag;
}LeftLegCtrl_s;



#endif
