/**
*@file Leg_Tasks.h
*@brief 左右腿任务接口
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/9/30
**/
#ifndef __LEG_TASKS_H
#define __LEG_TASKS_H

#include <stdint.h>

extern volatile uint8_t leg_ctrl_ok; // 双腿正常平衡允许标志

// 1 ms 左右腿控制任务
void LLeg_task(void *argument);
void RLeg_task(void *argument);

#endif
