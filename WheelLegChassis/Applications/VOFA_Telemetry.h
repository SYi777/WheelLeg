/**
*@file VOFA_Telemetry.h
*@brief USART1 DMA telemetry for VOFA JustFloat
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#ifndef __VOFA_TELEMETRY_H
#define __VOFA_TELEMETRY_H

#include "INS_task.h"

/* Called from the left-leg task once per control cycle. */
void VOFA_TelemetryTick(const INS_t *ins);

#endif
