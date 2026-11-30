/**
*@file VOFA_Telemetry.c
*@brief Nonblocking balance telemetry on USART1 TX DMA
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
*
*JustFloat: channel count depends on VOFA_MOTOR_DIAG.
*The channel order and units are in DynamicDesign/VOFA_调试通道.md.
**/
#include "VOFA_Telemetry.h"
#include "usart.h"
#include "VMC.h"
#include "balance.h"
#include "8009_CtrlApplications.h"
#include "3508_CtrlApplications.h"
#include "slip_detect.h"

// Set to 1 only while recording IMU/wheel/leg data for slip-model calibration.
// The slip recording does not change balance or motor commands.
#ifndef VOFA_SLIP_DIAG
#define VOFA_SLIP_DIAG       0
#endif

// 1: 52-channel motor/rise diagnostic at ~45 Hz; 0: 47-channel balance log.
#define VOFA_MOTOR_DIAG      1

#if VOFA_SLIP_DIAG
#define VOFA_CHANNELS   25U
#define VOFA_PERIOD_MS  12U
#elif VOFA_MOTOR_DIAG
#define VOFA_CHANNELS   52U
#define VOFA_PERIOD_MS  22U
#else
#define VOFA_CHANNELS   47U
#define VOFA_PERIOD_MS  20U
#endif

extern volatile uint8_t rc_online;
extern volatile uint8_t leg_ctrl_ok;
extern vmc_t vmc_left_s, vmc_right_s;
extern balance_t bal_left, bal_right;

typedef struct {
    float ch[VOFA_CHANNELS];
    uint32_t tail;
} vofa_frame_t;

/* Match the SBUS DMA buffer's fixed AXI SRAM placement; 0x24000000..47 is SBUS. */
/* DMA1 cannot read the default 0x20000000 DTCM region. */
__attribute__((section(".ARM.__at_0x24000100")))
static vofa_frame_t frame;

static uint32_t last_tick;
static uint32_t dropped;

#if VOFA_MOTOR_DIAG && !VOFA_SLIP_DIAG
static uint32_t hip_state_mask(void)
{
    uint32_t mask = 0U;
    for (uint32_t i = 0U; i < 4U; ++i) {
        if (DM8009_Ctrl[i].fb.enabled) mask |= 1U << i;
        if (DM8009_Ctrl[i].fb.fault) mask |= 1U << (i + 4U);
        if (DM8009_Ctrl[i].online) mask |= 1U << (i + 8U);
    }
    return mask;
}

static uint32_t max_hip_fb_age_ms(uint32_t now)
{
    uint32_t age_max = 0U;
    for (uint32_t i = 0U; i < 4U; ++i) {
        uint32_t age = now - DM8009_Ctrl[i].last_fb_tick;
        if (age > age_max) age_max = age;
    }
    return age_max;
}

static uint32_t hip_error_codes(void)
{
    uint32_t codes = 0U;
    for (uint32_t i = 0U; i < 4U; ++i)
        codes |= ((uint32_t)DM8009_Ctrl[i].fb.err & 0x0FU) << (4U * i);
    return codes;
}

static uint32_t hip_tx_fail_mask(void)
{
    uint32_t mask = 0U;
    for (uint32_t i = 0U; i < 4U; ++i)
        if (DM8009_Ctrl[i].last_tx_status != HAL_OK) mask |= 1U << i;
    return mask;
}

static uint32_t can_error_mask(void)
{
    FDCAN_ProtocolStatusTypeDef hip, wheel;
    HAL_FDCAN_GetProtocolStatus(&hfdcan1, &hip);
    HAL_FDCAN_GetProtocolStatus(&hfdcan2, &wheel);
    return (hip.BusOff ? 1U : 0U) | (wheel.BusOff ? 2U : 0U)
         | (hip.ErrorPassive ? 4U : 0U) | (wheel.ErrorPassive ? 8U : 0U)
         | (hip.Warning ? 16U : 0U) | (wheel.Warning ? 32U : 0U);
}
#endif

#if !VOFA_MOTOR_DIAG && !VOFA_SLIP_DIAG
static uint32_t motor_enable_mask(void)
{
    uint32_t mask = 0U;
    for (unsigned i = 0; i < 4U; ++i)
        if (DM8009_Ctrl[i].fb.enabled) mask |= 1U << i;
    return mask;
}
#endif

/**
 * @brief Publish one balance sample when the telemetry period expires.
 * @param ins INS sample used by this control cycle.
 * @return None. A busy UART drops this sample without delaying control.
 */
void VOFA_TelemetryTick(const INS_t *ins)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_tick) < VOFA_PERIOD_MS) return;
    last_tick = now;

    if (huart1.gState != HAL_UART_STATE_READY) {
        ++dropped;
        return;
    }

#if VOFA_SLIP_DIAG
    frame.ch[0]  = (float)now * 0.001f;
    frame.ch[1]  = (float)leg_ctrl_ok;
    frame.ch[2]  = slip_motion.vL;
    frame.ch[3]  = slip_motion.vR;
    frame.ch[4]  = ins->MotionAccel_b[0];
    frame.ch[5]  = ins->MotionAccel_b[1];
    frame.ch[6]  = ins->MotionAccel_n[0];
    frame.ch[7]  = ins->MotionAccel_n[1];
    frame.ch[8]  = ins->Gyro[PITCH_GYRO_AXIS];
    frame.ch[9]  = ins->Gyro[2];
    frame.ch[10] = vmc_left_s.Lt;
    frame.ch[11] = vmc_right_s.Lt;
    frame.ch[12] = vmc_left_s.dLt;
    frame.ch[13] = vmc_right_s.dLt;
    frame.ch[14] = vmc_left_s.dtheta_b;
    frame.ch[15] = vmc_right_s.dtheta_b;
    frame.ch[16] = LQR_PITCH_SIGN * ins->Pitch;
    frame.ch[17] = bal_left.theta;
    frame.ch[18] = (float)wheel_drive_diag.current_cmd_raw[0];
    frame.ch[19] = (float)wheel_drive_diag.current_cmd_raw[1];
    frame.ch[20] = slip_detect_diag.est_v_m_s;
    frame.ch[21] = slip_detect_diag.est_x_m;
    frame.ch[22] = slip_detect_diag.residual_m_s;
    frame.ch[23] = slip_detect_diag.nis;
    frame.ch[24] = (float)slip_detect_diag.state;
#elif VOFA_MOTOR_DIAG
    // Commands are MIT feedforward torque in motor sign; feedback uses the same sign.
    frame.ch[0]  = (float)now * 0.001f;
    frame.ch[1]  = (float)leg_ctrl_ok;
    frame.ch[2]  = bal_left.T;
    frame.ch[3]  = bal_right.T;
    frame.ch[4]  = (float)hip_state_mask();
    frame.ch[5]  = (float)hip_error_codes();
    frame.ch[6]  = (float)hip_tx_fail_mask();
    frame.ch[7]  = (float)max_hip_fb_age_ms(now);
    uint32_t wheel_age_L = now - wheel_drive_diag.last_fb_tick[0];
    uint32_t wheel_age_R = now - wheel_drive_diag.last_fb_tick[1];
    frame.ch[8]  = (float)(wheel_age_L > wheel_age_R ? wheel_age_L : wheel_age_R);
    frame.ch[9]  = (float)can_error_mask();
    frame.ch[10] = (float)((uint32_t)vmc_left_s.fk_s.fk.status
                         | ((uint32_t)vmc_right_s.fk_s.fk.status << 2U));
    frame.ch[11] = (float)((vmc_left_s.fk_s.jac_ok ? 1U : 0U)
                         | (vmc_right_s.fk_s.jac_ok ? 2U : 0U));
    frame.ch[12] = vmc_left_s.Lt;
    frame.ch[13] = vmc_right_s.Lt;
    frame.ch[14] = vmc_left_s.dLt;
    frame.ch[15] = vmc_right_s.dLt;
    frame.ch[16] = vmc_left_s.F_out;
    frame.ch[17] = vmc_right_s.F_out;
    for (uint32_t i = 0U; i < 4U; ++i) {
        frame.ch[18U + i] = uint_to_float((int)DM8009_Ctrl[i].cmd.t_ff,
                                         DM_TOR_MIN, DM_TOR_MAX, 12);
        frame.ch[22U + i] = DM8009_Ctrl[i].fb.torque;
    }
    frame.ch[26] = (float)wheel_drive_diag.current_cmd_raw[0];
    frame.ch[27] = (float)wheel_drive_diag.current_cmd_raw[1];
    frame.ch[28] = (float)motor_measure_L.given_current;
    frame.ch[29] = (float)motor_measure_R.given_current;
    frame.ch[30] = (float)motor_measure_L.speed_rpm;
    frame.ch[31] = (float)motor_measure_R.speed_rpm;
    frame.ch[32] = LQR_PITCH_SIGN * ins->Pitch;
    frame.ch[33] = LQR_PITCH_SIGN * ins->Gyro[PITCH_GYRO_AXIS];
    frame.ch[34] = bal_left.theta;
    frame.ch[35] = bal_right.theta;
    frame.ch[36] = vmc_left_s.Tp_out * 0.001f;
    frame.ch[37] = bal_left.Tp * 0.001f;
    frame.ch[38] = bal_right.Tp * 0.001f;
    frame.ch[39] = vmc_right_s.Tp_out * 0.001f;
    frame.ch[40] = slip_detect_diag.wheel_x_m;
    frame.ch[41] = slip_detect_diag.est_x_m;
    frame.ch[42] = slip_motion.x;
    frame.ch[43] = (float)(now - DM8009_Ctrl[2].last_fb_tick);
    frame.ch[44] = (float)(now - DM8009_Ctrl[3].last_fb_tick);
    frame.ch[45] = (float)DM8009_Ctrl[2].tx_fail_cnt;
    frame.ch[46] = (float)DM8009_Ctrl[3].tx_fail_cnt;
    frame.ch[47] = (float)((vmc_left_s.axis_force_limited ? 1U : 0U)
                         | (vmc_right_s.axis_force_limited ? 2U : 0U)
                         | (vmc_left_s.hip_moment_limited ? 4U : 0U)
                         | (vmc_right_s.hip_moment_limited ? 8U : 0U));
    frame.ch[48] = vmc_left_s.Lt_set;
    frame.ch[49] = vmc_right_s.Lt_set;
    frame.ch[50] = vmc_left_s.F_gravity;
    frame.ch[51] = vmc_right_s.F_gravity;
#else
    uint32_t fk_mask = (vmc_left_s.fk_s.fk.status == FK_OK ? 1U : 0U)
                     | (vmc_right_s.fk_s.fk.status == FK_OK ? 2U : 0U);
    uint32_t jac_mask = (vmc_left_s.fk_s.jac_ok ? 1U : 0U)
                      | (vmc_right_s.fk_s.jac_ok ? 2U : 0U);
    uint32_t limit_mask = (vmc_left_s.axis_force_limited ? 1U : 0U)
                        | (vmc_right_s.axis_force_limited ? 2U : 0U)
                        | (vmc_left_s.hip_moment_limited ? 4U : 0U)
                        | (vmc_right_s.hip_moment_limited ? 8U : 0U);

    frame.ch[0]  = (float)now * 0.001f;
    frame.ch[1]  = (float)leg_ctrl_ok;
    frame.ch[2]  = (float)rc_online;
    frame.ch[3]  = (float)motor_enable_mask();
    frame.ch[4]  = (float)fk_mask;
    frame.ch[5]  = (float)jac_mask;
    frame.ch[6]  = 0.5f * (bal_left.theta + bal_right.theta);
    frame.ch[7]  = 0.5f * (bal_left.dtheta + bal_right.dtheta);
    frame.ch[8]  = LQR_PITCH_SIGN * ins->Pitch;
    frame.ch[9]  = LQR_PITCH_SIGN * ins->Gyro[PITCH_GYRO_AXIS];
    frame.ch[10] = slip_motion.x;
    frame.ch[11] = slip_motion.v;
    frame.ch[12] = slip_motion.vL;
    frame.ch[13] = slip_motion.vR;
    frame.ch[14] = vmc_left_s.Lt;
    frame.ch[15] = vmc_right_s.Lt;
    frame.ch[16] = vmc_left_s.Lt_set;
    frame.ch[17] = vmc_right_s.Lt_set;
    frame.ch[18] = vmc_left_s.dLt;
    frame.ch[19] = vmc_right_s.dLt;
    frame.ch[20] = vmc_left_s.theta_b;
    frame.ch[21] = vmc_right_s.theta_b;
    frame.ch[22] = bal_left.T;
    frame.ch[23] = bal_right.T;
    frame.ch[24] = vmc_left_s.F_out;
    frame.ch[25] = vmc_right_s.F_out;
    frame.ch[26] = vmc_left_s.Tp_out * 0.001f;
    frame.ch[27] = vmc_right_s.Tp_out * 0.001f;
    frame.ch[28] = vmc_left_s.F_spring;
    frame.ch[29] = vmc_right_s.F_spring;
    frame.ch[30] = vmc_left_s.F_roll;
    frame.ch[31] = (bal_left.Tp - vmc_left_s.Tp) * 0.001f;
    frame.ch[32] = (float)wheel_drive_diag.current_cmd_raw[0];
    frame.ch[33] = (float)wheel_drive_diag.current_cmd_raw[1];
    frame.ch[34] = (float)motor_measure_L.given_current;
    frame.ch[35] = (float)motor_measure_R.given_current;
    frame.ch[36] = DM8009_Ctrl[0].fb.torque;
    frame.ch[37] = DM8009_Ctrl[1].fb.torque;
    frame.ch[38] = DM8009_Ctrl[2].fb.torque;
    frame.ch[39] = DM8009_Ctrl[3].fb.torque;
    frame.ch[40] = (float)limit_mask;
    frame.ch[41] = (float)dropped;
    frame.ch[42] = ins->Roll;
    frame.ch[43] = ins->YawTotalAngle;
    frame.ch[44] = ins->Gyro[0];
    frame.ch[45] = ins->Gyro[1];
    frame.ch[46] = ins->Gyro[2];
#endif
    frame.tail = 0x7F800000U;

    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&frame, sizeof(frame)) != HAL_OK)
        ++dropped;
}
