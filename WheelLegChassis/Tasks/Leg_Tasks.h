/**
*@file Leg_Tasks.h
*@brief 双腿控制任务接口
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/9/30
**/
#ifndef __LEG_TASKS_H
#define __LEG_TASKS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// 1 ms 双腿控制任务
void Leg_task(void *argument);

// 检查平衡所需的电机反馈和双腿几何
bool Leg_MotorsReady(void);

#ifdef __cplusplus
}
#endif

#endif
