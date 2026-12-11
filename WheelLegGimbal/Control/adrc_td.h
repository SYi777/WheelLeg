/**
 * @file    adrc_td.h
 * @brief   ADRC 跟踪微分器（TD）：统一处理离散视觉目标的速度估计与大跳变最速过渡规划。
 *
 * 完整 ADRC 由三部分组成：TD（跟踪微分器） + ESO（扰动观测器） + 误差反馈（PD）。
 * 本模块承担循环轴（如 Yaw）的 TD 职责，无硬件依赖：
 *   1. 小幅连续跟踪时：用视觉相邻帧微分提取目标角速度，输出平滑前馈，消除斜坡跟踪滞后；
 *   2. 换板大跳变时：启动加速度受限的时间最优过渡轨迹，同步输出参考角、参考速度和参考加速度，
 *      让电机以最大安全加速度切过去并精准刹车，避免线性 PD 初段偏软或末端过冲。
 */
#ifndef ADRC_TD_H
#define ADRC_TD_H

#include <stdint.h>

typedef struct
{
    float ref;      /* 本拍送入 LADRC 的参考角 (rad) */
    float ref_dot;  /* 本拍送入 LADRC 的参考角速度前馈 (rad/s) */
    float ref_ddot; /* 本拍送入 LADRC 的参考角加速度前馈 (rad/s^2) */
} adrc_td_out_t;

typedef struct
{
    /* 可调参数（按轴/车型配置） */
    float ff_gain;       /* 连续跟踪时的速度前馈比例，1.0 为完全前馈 */
    float ff_speed_max;  /* 超过此速度视为切靶跳变，不按连续帧差估速 (rad/s) */
    float jump_rad;      /* 触发最速换板过渡的最小角度跳变阈值 (rad) */
    float max_accel;     /* 换板最速过渡加减速上限 (rad/s^2) */
    float max_speed;     /* 换板最速过渡最大角速度上限 (rad/s) */

    /* 连续帧微分估速状态 */
    uint8_t frame_valid;
    float frame_angle;
    uint32_t frame_time_ms;
    float frame_speed;

    /* 外部精确速度覆盖（供 VOFA 正弦扫频等台架波形直接给解析速度） */
    uint8_t ext_speed_valid;
    float ext_speed;

    /* 大跳变时间最优过渡轨迹状态 */
    uint8_t traj_active;
    float traj_angle;
    float traj_speed;
    float traj_accel;
    uint32_t traj_start_ms;
    float traj_ref_angle;
} adrc_td_t;

void ADRC_TD_init(adrc_td_t *td, float ff_gain, float ff_speed_max,
                  float jump_rad, float max_accel, float max_speed);

void ADRC_TD_reset(adrc_td_t *td, float ref_angle);

void ADRC_TD_reset_traj(adrc_td_t *td, float ref_angle);

void ADRC_TD_on_frame(adrc_td_t *td, float new_angle, uint32_t now_ms,
                      float actual_angle, float actual_speed);

void ADRC_TD_set_external_speed(adrc_td_t *td, float speed, float ref_angle);

void ADRC_TD_step(adrc_td_t *td, uint8_t active, float target_angle,
                  float actual_angle, uint32_t now_ms, uint32_t dt_ms,
                  adrc_td_out_t *out);

#endif /* ADRC_TD_H */
