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
#define PITCH_GYRO_AXIS     0
// 模型系 -> 传感器/驱动系的符号换算
#define LQR_LEG_SIGN        (1.0f)   // 腿角
#define LQR_PITCH_SIGN      (1.0f)   // 俯仰
#define LQR_TP_SIGN         (1.0f)   // 髋力矩
#define LQR_WHEEL_SIGN      (-1.0f)  // 轮力矩

// 本腿世界系腿角及本腿 LQR 输出
typedef struct
{
    float theta, dtheta;                   // 世界系腿角 [rad] / 腿角速度 [rad/s]
    float T_drive, Tp;                     // 驱动符号轮力矩 / 虚拟髋力矩 [N*m]
} balance_t;

// 本腿角度更新与单腿 LQR; x/v 误差由两侧共用的里程和目标计算
float Balance_ThetaE(float Lt_mm);  // 腿长 [mm] 对应的世界系配平角 [rad]
void Balance_StateUpdate(balance_t *bal, float alpha, float dalpha, float phi, float dphi);
void Balance_LQRCalc(balance_t *bal, float Lt_mm, float x_err, float v_err, float phi, float dphi);
float Balance_WheelVelocity(float rpm, float rpm_sign);
void Balance_Reset(balance_t *bal);
#endif
