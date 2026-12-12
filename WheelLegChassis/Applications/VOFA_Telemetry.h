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

// 双腿任务下发指令后调用，balance_ok 为本拍平衡许可
void VOFA_TelemetryTick(const INS_t *ins, uint8_t balance_ok);

#endif
