/**
*@file VOFA_Telemetry.h
*@brief USART1 DMA telemetry for VOFA JustFloat
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#ifndef __VOFA_TELEMETRY_H
#define __VOFA_TELEMETRY_H

#include <stdint.h>
#include "INS_task.h"

// 腿任务本拍使用的输入和目标，只供遥测读取
typedef struct
{
    float ch_move, ch_lt;       // 前进和升降摇杆，死区处理前
    float Lt, dLt;              // 整车目标腿长 [mm]、伸缩速度 [mm/s]
    float x_set, v_set;         // 前进目标 [m]、[m/s]
    float x, v;                 // LQR 使用的位移、速度
    float phi, dphi;            // 俯仰角 [rad]、角速度 [rad/s]
    float roll, droll;          // 横滚角 [rad]、角速度 [rad/s]
    uint8_t rising;             // 本拍结束时的撑起标志
} VOFA_Control_t;

// 双腿指令下发后调用，无力时也记录本拍工作状态、底盘模式和自救阶段
void VOFA_TelemetryTick(const INS_t *ins, uint8_t working, uint8_t mode,
                        uint8_t recovery, const VOFA_Control_t *ctrl);

#endif
