/**
*@file balance.h
*@brief 对称 LQR 平衡参数、状态与接口声明
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/11
*
*状态顺序为 theta、theta_dot、x、x_dot、phi、phi_dot。
*双任务架构: 共享量由左腿任务集中计算, 右腿任务只读。
**/
#ifndef __BALANCE_H
#define __BALANCE_H
#include <stdint.h>

// 传感器坐标系下的平衡角 [rad], 不是质心偏移 y [m]
#define THETA_E_RAD         0//(0.065042f)
#define PITCH_GYRO_AXIS     0
// 模型系 -> 传感器/驱动系 的符号换算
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
#define LQR_T_LIMIT_NM      5.0f     // 轮力矩 [N*m]
#define LQR_TP_LIMIT_NMM    13000.0f // 髋力矩 [N*mm]
// 对 v_R-v_L 的负反馈 (差速阻尼), 以模型前向轮力矩表示
#define WHEEL_DIFF_KD       0.0f     // 阻尼增益 [N*m/(m/s)]
#define WHEEL_DIFF_LIMIT_NM 0.8f     // 差速阻尼限幅 [N*m]

//动力学世界系：X 向车前、Z 向上；theta = theta_b - phi
//x/v 为共享里程的观察副本，不单独积分；T/Tp 只由 LQR 调用者更新
typedef struct
{
    float theta, dtheta;                   // 世界系腿角 [rad] / 腿角速度 [rad/s]
    float x, v;                            // 镜像共享位移 [m] / 速度 [m/s]
    float phi, dphi;                       // 机身俯仰 [rad] / 角速度 [rad/s]
    float T;                               // 本腿轮扭矩指令 [N*m] (驱动系, 已乘 LQR_WHEEL_SIGN)
    float Tp;                              // 本腿髋力矩指令 [N*mm]
} balance_t;

//双腿合并状态与公共输出：左任务写入，右任务只读
typedef struct
{
    // 左腿任务更新的共享量
    float x;                               // 整车共享位移 [m] (单积分器)
    float v;                               // 整车共享速度 [m/s] (两轮平均)
    float vL, vR;                          // 左/右轮速度 [m/s] (差速阻尼用)
    float theta;                           // 双腿平均腿角 [rad] (世界系, 已减俯仰)
    float dtheta;                          // 双腿平均腿角速度 [rad/s]
    float Tp;                              // 共享髋力矩 [N*mm] (对称 LQR 输出, 双腿同值)
    float F_roll;                          // 共享横滚力差 [N] (左腿 +, 右腿 -)
    float Tp_anti;                         // 共享防劈叉力矩 [N*mm] (左腿 -, 右腿 +)
    uint8_t ctrl_ok;                       // 控制总闸: 电机安全/两腿FK/遥控/模式 (左腿任务判定)
    uint16_t gate_mask;                   // 当前总闸条件位图，定义见 VOFA 通道文档
    uint16_t gate_drop_mask;              // 最近一次 ctrl_ok 从 1 到 0 时的条件位图

} balance_shared_t;

//状态更新与计算分开，角度输入为已完成镜像换算的机体系值
void Balance_StateUpdate(balance_t *bal, const balance_shared_t *sh,
                         float theta_b, float dtheta_b, float phi, float dphi);
void Balance_MeanUpdate(balance_shared_t *sh, const balance_t *left,
                        const balance_t *right);
void Balance_LQRCalc(balance_t *bal, const balance_shared_t *sh, float Lt_mm);

float Balance_WheelVelocity(float rpm, float rpm_sign);
void Balance_SharedUpdate(balance_shared_t *sh, float rpm_left, float rpm_right,
                          float dt);
void Balance_Reset(balance_t *bal);
#endif
