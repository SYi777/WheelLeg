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

// 双腿指令下发后调用，无力时也记录本拍工作状态、底盘模式和自救阶段
void VOFA_TelemetryTick(const INS_t *ins, uint8_t working, uint8_t mode, uint8_t recovery);

#endif
