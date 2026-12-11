/**
 * @file    ladrc.h
 * @brief   通用云台线性自抗扰控制器（LADRC），无硬件依赖，风格对齐 pid.h。
 *
 * 适用对象：带陀螺仪的二阶云台/关节（统一单位：rad、rad/s、s）。
 * 配合 adrc_td.h 组成完整“TD（跟踪微分器）+ ESO（扰动观测器）+ PD 误差反馈”ADRC 架构。
 * 移植到新车只需重点调 3 个参数：
 *   - b0：控制增益（每 1 单位输出产生的角加速度），先偏大填更保守
 *   - wc：控制器带宽 (rad/s)，越大跟靶越快
 *   - wo：观测器带宽 (rad/s)，越大抗扰越快，一般取 2.5~4 倍 wc
 */
#ifndef LADRC_H
#define LADRC_H

#include <stdint.h>

/* ESO 控制量延迟对齐最大缓存拍数（2 ms 周期下 8 拍 = 16 ms） */
#define LADRC_MAX_DELAY_STEPS 8U

typedef struct
{
    /* LADRC 核心可调参数 */
    float b0;              /* 控制增益：电机指令 -> 角加速度 (rad/s^2 per count) */
    float wc;              /* 控制器带宽 (rad/s)，直接决定等效 PD 刚度 */
    float wo;              /* 观测器带宽 (rad/s)，越大 ESO 对总扰动响应越快 */

    /* 硬件限幅与轴属性（按车型填一次） */
    float max_out;         /* 电机输出上限绝对值 */
    float max_dist_out;    /* 扰动抵消输出上限绝对值（0 或 >= max_out 时按 max_out） */
    float max_speed;       /* 最大跟靶角速度 (rad/s)，0 表示不限速 */
    uint8_t u_delay_steps; /* 控制输出生效延迟拍数（1=上一拍，3=延迟3拍=6ms，对齐CAN/电调/IMU延迟） */
    uint8_t is_circle;     /* 1 = ±π 循环轴(如 Yaw)，0 = 有界轴(如 Pitch) */

    /* 内部状态（同时供调试器在线观察） */
    float z1;                               /* ESO 估计角速度 (rad/s) */
    float z2;                               /* ESO 估计总扰动加速度 (rad/s^2) */
    float u_hist[LADRC_MAX_DELAY_STEPS];    /* 最近几拍限幅后的实际输出队列，u_hist[0] 为上一拍 */
    float target_speed;                     /* 本拍期望角速度 (rad/s) */
    float pd_out;                           /* 本拍纠偏项输出 */
    float dist_out;                         /* 本拍扰动抵消输出 (-z2 / b0) */
    float out;                              /* 本拍最终输出 */
} ladrc_t;

void LADRC_init(ladrc_t *c, float b0, float wc, float wo,
                float max_out, float max_dist_out, float max_speed,
                uint8_t u_delay_steps, uint8_t is_circle);

float LADRC_calc(ladrc_t *c, float ref, float ref_dot, float ref_ddot,
                 float angle, float gyro, float dt);

void LADRC_clear(ladrc_t *c, float gyro);

#endif /* LADRC_H */
