/**
*@file balance.h
*@brief 单腿 LQR 平衡参数、状态与接口声明
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/11
*
*状态顺序为 theta、theta_dot、x、x_dot、phi、phi_dot。
*左右腿各用本腿角度和腿长计算 LQR，整车 x/v 由 slip_detect 统一提供。
**/
#ifndef __BALANCE_H
#define __BALANCE_H
#include <stdint.h>

// 动力学世界系下的平衡腿角 [rad]，不是质心偏移 y [m]
#define THETA_E_RAD         0//(0.065042f)
#define PITCH_GYRO_AXIS     0
// 模型系 -> 传感器/驱动系的符号换算
#define LQR_LEG_SIGN        (1.0f)   // 腿角
#define LQR_PITCH_SIGN      (1.0f)   // 俯仰
#define LQR_TP_SIGN         (1.0f)   // 髋力矩
#define LQR_WHEEL_SIGN      (-1.0f)  // 轮力矩
#define WHEEL_V_SIGN_L      (-1.0f)  // 左轮转速符号
#define WHEEL_V_SIGN_R      (1.0f)   // 右轮转速符号
#define WHEEL_RADIUS_M      0.06f

// 电机转子 RPM -> 轮心线速度换算系数 [m/s/RPM] (沿用现有值)
#define WHEEL_RPM_TO_M_S    0.000327f

// 限幅
#define LQR_T_LIMIT_NM      10.0f     // 轮力矩 [N*m]
#define LQR_TP_LIMIT_NMM    13000.0f // 髋力矩 [N*mm]
// 对 v_R-v_L 的负反馈 (差速阻尼)，以模型前向轮力矩表示
#define WHEEL_DIFF_KD       1.0f     // 阻尼增益 [N*m/(m/s)]
#define WHEEL_DIFF_LIMIT_NM 8.0f     // 差速力矩限幅 [N*m]

// 本腿世界系腿角及本腿 LQR 输出
typedef struct
{
    float theta, dtheta;                   // 世界系腿角 [rad] / 腿角速度 [rad/s]
    float T, Tp;                           // 轮力矩 [N*m] / 髋力矩 [N*mm]
} balance_t;

// 本腿角度更新与单腿 LQR；x/v 是同一份整车估计，不在 balance_t 内重复保存
void Balance_StateUpdate(balance_t *bal, float theta_b, float dtheta_b,
                         float phi, float dphi);
void Balance_LQRCalc(balance_t *bal, float Lt_mm, float x, float v,
                     float phi, float dphi);

float Balance_WheelVelocity(float rpm, float rpm_sign);
void Balance_Reset(balance_t *bal);
#endif
