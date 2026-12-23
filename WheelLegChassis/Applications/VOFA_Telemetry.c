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
#include "DM8009.h"
#include "3508_CtrlApplications.h"
#include "Remote_control.h"
#include "slip_detect.h"
#include "RobotState.h"
#include <math.h>

// Set to 1 only while recording IMU/wheel/leg data for slip-model calibration.
// The slip recording does not change balance or motor commands.
#ifndef VOFA_SLIP_DIAG
#define VOFA_SLIP_DIAG       0
#endif

// 3 升降与平衡，2 电机反馈，1 起身与失力，0 平衡。打滑诊断优先。
#define VOFA_MOTOR_DIAG      3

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

#if VOFA_MOTOR_DIAG == 3 && !VOFA_SLIP_DIAG
// 按腿任务周期统计，成功提交一帧后重新累计
static float peak_dLt[2];
static uint8_t limit_mask;

static void record_leg(const vmc_t *leg, unsigned side, uint8_t balance)
{
    if (leg->fk_s.fk.status != FK_OK || !leg->fk_s.jac_ok) return;

    float speed = fabsf(leg->dLt);
    if (speed > peak_dLt[side]) peak_dLt[side] = speed;

    // 低四位按电机 ID 记录关节请求超限，后两位记录起身比例力受限
    if (fabsf(leg->fk_s.tau_a) > DM_T_LIMIT) limit_mask |= 1U << (2U * side);
    if (fabsf(leg->fk_s.tau_b) > DM_T_LIMIT) limit_mask |= 2U << (2U * side);
    if (balance && leg->axis_force_limited) limit_mask |= 16U << side;
}
#elif VOFA_MOTOR_DIAG && !VOFA_SLIP_DIAG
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

#if VOFA_MOTOR_DIAG == 2
// 先读接收时间再取当前时间，避免跨毫秒中断造成无符号下溢
static float feedback_age_ms(uint32_t count, uint32_t tick)
{
    return count ? (float)(HAL_GetTick() - tick) : -1.0f;
}
#else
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
#endif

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
 * @brief 双腿下发后按周期发送 JustFloat，串口忙时跳过本帧
 * @param ins 姿态数据
 * @param working 本拍走工作分支为 1，无力为 0
 * @param mode 底盘模式
 * @param recovery 自救阶段
 * @param ctrl 本拍控制输入和目标
 */
void VOFA_TelemetryTick(const INS_t *ins, uint8_t working, uint8_t mode,
                        uint8_t recovery, const VOFA_Control_t *ctrl)
{
    uint32_t now = HAL_GetTick();
#if VOFA_MOTOR_DIAG == 3 && !VOFA_SLIP_DIAG
    uint8_t balance = (uint8_t)(working && mode == ROBOT_BALANCE);
    if (working) {
        record_leg(&vmc_left_s, 0U, balance);
        record_leg(&vmc_right_s, 1U, balance);
    }
#else
    (void)ctrl;
#endif
#if (VOFA_MOTOR_DIAG == 2 || VOFA_MOTOR_DIAG == 3) && !VOFA_SLIP_DIAG
    // 每个腿任务周期计数，短暂退出工作也能在下一帧看到
    static uint8_t last_working;
    static uint32_t power_drops;
    if (last_working && !working) ++power_drops;
    last_working = working;
    (void)ins;
#else
    (void)mode;
    (void)recovery;
#endif
    if ((uint32_t)(now - last_tick) < VOFA_PERIOD_MS) return;
    last_tick = now;

    if (huart1.gState != HAL_UART_STATE_READY) {
        ++dropped;
        return;
    }

    frame.ch[0]  = (float)now * 0.001f;
    frame.ch[1]  = (float)working;

#if VOFA_SLIP_DIAG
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
    frame.ch[14] = vmc_left_s.dalpha;
    frame.ch[15] = vmc_right_s.dalpha;
    frame.ch[16] = LQR_PITCH_SIGN * ins->Pitch;
    frame.ch[17] = bal_left.theta;
    frame.ch[18] = (float)wheel_drive_diag.current_cmd_raw[0];
    frame.ch[19] = (float)wheel_drive_diag.current_cmd_raw[1];
    frame.ch[20] = slip_detect_diag.est_v_m_s;
    frame.ch[21] = slip_detect_diag.est_x_m;
    frame.ch[22] = slip_detect_diag.residual_m_s;
    frame.ch[23] = slip_detect_diag.nis;
    frame.ch[24] = (float)slip_detect_diag.state;
#elif VOFA_MOTOR_DIAG == 3
    frame.ch[2]  = (float)rc_online;
    frame.ch[3]  = ctrl->ch_move;
    frame.ch[4]  = (float)mode;
    frame.ch[5]  = (float)recovery;
    frame.ch[6]  = (float)ctrl->rising;
    frame.ch[7]  = balance ? (float)(vmc_left_s.axis_force_limited
                                  | (vmc_right_s.axis_force_limited << 1)) : 0.0f;
    frame.ch[8]  = ctrl->Lt;
    frame.ch[9]  = ctrl->dLt;
    frame.ch[10] = ctrl->roll;
    frame.ch[11] = ctrl->droll;

    // 双腿按左、右排列，四个髋电机按 CAN ID 1～4 排列
    const vmc_t *legs[2] = { &vmc_left_s, &vmc_right_s };
    for (uint32_t i = 0U; i < 2U; ++i) {
        const vmc_t *leg = legs[i];
        frame.ch[12U + i] = leg->Lt;
        frame.ch[14U + i] = leg->dLt;
        frame.ch[16U + i] = working && leg->fk_s.fk.status == FK_OK && leg->fk_s.jac_ok
                          ? leg->F_axis : 0.0f;
        frame.ch[42U + i] = (float)wheel_drive_diag.current_cmd_raw[i];
        frame.ch[44U + i] = peak_dLt[i];
        frame.ch[48U + i] = working ? leg->Lt_set : 0.0f;
    }
    for (uint32_t i = 0U; i < 4U; ++i) {
        const DM_Motor *m = &DM8009_Ctrl[i];
        frame.ch[18U + i] = uint_to_float(m->cmd.t_ff, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
        frame.ch[22U + i] = m->fb.torque;
    }

    // 横滚左加右减，防劈叉左减右加
    frame.ch[26] = balance ? vmc_left_s.F_roll : 0.0f;
    frame.ch[27] = balance ? bal_left.Tp - vmc_left_s.Tp : 0.0f;
    frame.ch[28] = bal_left.theta;
    frame.ch[29] = bal_right.theta;
    frame.ch[30] = bal_left.dtheta;
    frame.ch[31] = bal_right.dtheta;
    frame.ch[32] = ctrl->phi;
    frame.ch[33] = ctrl->dphi;
    frame.ch[34] = ctrl->x;
    frame.ch[35] = ctrl->v;
    frame.ch[36] = ctrl->x_set;
    frame.ch[37] = ctrl->v_set;
    frame.ch[38] = slip_motion.vL;
    frame.ch[39] = slip_motion.vR;
    frame.ch[40] = balance ? bal_left.Tp : 0.0f;
    frame.ch[41] = balance ? bal_right.Tp : 0.0f;
    frame.ch[46] = (float)dropped;
    frame.ch[47] = ctrl->ch_lt;
    frame.ch[50] = (float)power_drops;
    frame.ch[51] = (float)limit_mask;
#elif VOFA_MOTOR_DIAG == 2
    // 总闸输入按发送时刻读取，实际执行分支看通道 1
    uint32_t hip_ready = 0U;
    frame.ch[2] = (float)rc_online;
    frame.ch[3] = (float)remote_ctrl.rc.s[0];
    frame.ch[4] = (float)mode;
    frame.ch[5] = (float)recovery;
    frame.ch[6] = (float)Wheel_FeedbackReady();

    // 电机顺序为 CAN ID 1~4，指令和反馈都用电机原始方向
    for (uint32_t i = 0U; i < 4U; ++i) {
        DM_Motor *m = &DM8009_Ctrl[i];
        if (DM_FeedbackReady(m)) hip_ready |= 1U << i;
        frame.ch[18U + i] = uint_to_float(m->cmd.t_ff, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
        frame.ch[22U + i] = m->fb.torque;
        frame.ch[30U + i] = (float)m->fb.err;
        frame.ch[34U + i] = feedback_age_ms(m->rx_cnt, m->last_fb_tick);
        frame.ch[38U + i] = (float)m->tx_fail_cnt;
    }
    frame.ch[7] = (float)hip_ready;

    // Recovery 直接计算 F_axis 和 tau_a/b，无力时 VMC_Reset 不清 F_axis
    const vmc_t *legs[2] = { &vmc_left_s, &vmc_right_s };
    for (uint32_t i = 0U; i < 2U; ++i) {
        const vmc_t *leg = legs[i];
        const FKSolve *fk = &leg->fk_s;
        const uint32_t count = wheel_drive_diag.rx_cnt[i];
        frame.ch[8U + i]  = feedback_age_ms(count, wheel_drive_diag.last_fb_tick[i]);
        frame.ch[10U + i] = (float)fk->fk.status;
        frame.ch[12U + i] = leg->Lt;
        frame.ch[14U + i] = leg->dLt;
        frame.ch[16U + i] = working && fk->fk.status == FK_OK && fk->jac_ok ? leg->F_axis : 0.0f;
        frame.ch[26U + 2U*i] = fk->tau_a;
        frame.ch[27U + 2U*i] = fk->tau_b;
        frame.ch[42U + i] = (float)count;
        frame.ch[48U + i] = leg->Lt_set;
    }
    frame.ch[44] = (float)((vmc_left_s.fk_s.jac_ok ? 1U : 0U)
                         | (vmc_right_s.fk_s.jac_ok ? 2U : 0U));
    frame.ch[45] = (float)can_error_mask();
    frame.ch[46] = (float)dropped;
    frame.ch[47] = (float)remote_ctrl.rc.ch[1];
    frame.ch[50] = (float)power_drops;
    frame.ch[51] = (float)hip_state_mask();
#elif VOFA_MOTOR_DIAG
    // Commands are MIT feedforward torque in motor sign; feedback uses the same sign.
    frame.ch[2]  = bal_left.T_drive;
    frame.ch[3]  = bal_right.T_drive;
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
    frame.ch[16] = vmc_left_s.F_axis_out;
    frame.ch[17] = vmc_right_s.F_axis_out;
    for (uint32_t i = 0U; i < 4U; ++i) {
        frame.ch[18U + i] = uint_to_float((int)DM8009_Ctrl[i].cmd.t_ff,
                                         DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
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
    frame.ch[36] = vmc_left_s.Tp_out; // 虚拟髋力矩 [N*m]
    frame.ch[37] = bal_left.Tp;
    frame.ch[38] = bal_right.Tp;
    frame.ch[39] = vmc_right_s.Tp_out;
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
    frame.ch[20] = vmc_left_s.alpha;
    frame.ch[21] = vmc_right_s.alpha;
    frame.ch[22] = bal_left.T_drive;
    frame.ch[23] = bal_right.T_drive;
    frame.ch[24] = vmc_left_s.F_axis_out;
    frame.ch[25] = vmc_right_s.F_axis_out;
    frame.ch[26] = vmc_left_s.Tp_out;
    frame.ch[27] = vmc_right_s.Tp_out;
    frame.ch[28] = vmc_left_s.F_spring;
    frame.ch[29] = vmc_right_s.F_spring;
    frame.ch[30] = vmc_left_s.F_roll;
    frame.ch[31] = bal_left.Tp - vmc_left_s.Tp; // 防劈叉修正 [N*m]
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

    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)&frame, sizeof(frame)) != HAL_OK) {
        ++dropped;
        return;
    }
#if VOFA_MOTOR_DIAG == 3 && !VOFA_SLIP_DIAG
    peak_dLt[0] = peak_dLt[1] = 0.0f;
    limit_mask = 0U;
#endif
}
