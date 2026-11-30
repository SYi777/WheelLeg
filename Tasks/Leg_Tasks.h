/**
*@file Leg_Tasks.h
*@brief 左右腿控制任务及横滚、防劈叉接口
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/9/30
**/
#ifndef __LEG_TASKS_H
#define __LEG_TASKS_H
#include "Remote_control.h"
#include "8009_CtrlApplications.h"
#include "DM_motor.h"
#include "VMC.h"
#include "3508_CtrlApplications.h"
#include "balance.h"
#include "slip_detect.h"
#include "INS_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "dwt.h"
#include "RobotState.h"
#include "VOFA_Telemetry.h"
#include "arm_math.h"
#include "struct_typedef.h"

void LLeg_task(void *argument);
void RLeg_task(void *argument);
extern volatile uint8_t leg_ctrl_ok;        // 左任务判定，左右腿共用的控制总闸

// 检查使能并补发
static void checkLegEnable(unsigned first, const DM_state *a, const DM_state *b, uint32_t retry[2]);
// 检查电机在线/使能/无故障/反馈/腿正解与雅可比有效
static int leg_safety_ok(const DM_Motor *m0, const DM_Motor *m1, const vmc_t *vmc);
// 双腿共用的电机、运动学和遥控器条件
static uint8_t controlReady(void);

float Roll_Loop(float roll_set, float roll, float roll_gyro);
float AntiSplit_Loop(float theta_rel_body_L_rad, float theta_rel_body_R_rad);

void GetMotionCtrl(const RC_ctrl_t* rc_p, float dt);

#endif
