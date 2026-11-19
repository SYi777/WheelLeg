/**
*@file balance.c
*@brief 对称 LQR 平衡状态更新与力矩计算
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/11
*
*左腿任务先更新共享 x/v 与平均腿角, 再调 Balance_LQRCalc 算 LQR
*误差向量对双腿相同, 故双腿髋力矩同值、轮力矩同值(差速阻尼在任务层叠加)
**/
#include "balance.h"
#include <string.h>

// 单侧纵向 LQR 增益 K: 作用于对称状态 (平均腿角 + 共享 x/v)
// Q=diag(10,1,50,10,800,1), R=diag(20,1); 模型输出 u=-K*e
// 第一行为轮力矩, 第二行为髋力矩
// 153 mm 沿用原有固定 K，其他腿长只计算增量。
// 拟合范围 150~220 mm；仅改变 Lt，L、y、Ip 暂保持不变。
static const float K_153[2][6] = {
    {-8.60197f, -1.19550f, -1.38274f, -1.70608f,  5.21923f, 0.91107f},
    {13.54527f,  2.08208f,  3.42935f,  3.90445f, 24.80724f, 2.06992f}
};
// K(s) = K_153 + C1*(s-s0) + C2*(s^2-s0^2) + C3*(s^3-s0^3).
// 第一行为模型轮力矩 T，第二行为模型髋力矩 Tp；列按六个 LQR 状态排列。
static const float K_C[3][2][6] = {
    {
        {-0.488049398f, -0.044427405f, -0.009324498f,  0.001730705f, -0.286988637f, -0.057403374f},
        { 0.429282205f,  0.031454451f, -0.076323794f, -0.104487269f,  0.573510177f,  0.108262000f}
    },
    {
        { 0.020496460f, -0.008200049f, -0.003781021f, -0.008236772f,  0.004442823f,  0.004459427f},
        {-0.165839432f, -0.009361665f, -0.032075345f, -0.028749351f,  0.034587279f,  0.002426042f}
    },
    {
        {-0.002429872f,  0.000599340f,  0.000845168f,  0.001480323f,  0.000348995f, -0.000474392f},
        { 0.021297910f,  0.001575811f,  0.006077607f,  0.005798169f, -0.014122836f, -0.001991704f}
    }
};

// 根据实测平均腿长计算 K，超出拟合范围时使用边界值。
static void gainAtLength(float Lt_mm, float gain[2][6])
{
    const float s0 = (153.0f - 185.0f) / 35.0f;
    float s = (Lt_mm - 185.0f) / 35.0f;
    if (s != s) s = s0; // 运动学长度无效时退回原有 153 mm 增益。
    if (s < -1.0f) s = -1.0f;
    if (s >  1.0f) s =  1.0f;
    const float ds1 = s - s0;
    const float ds2 = s*s - s0*s0;
    const float ds3 = s*s*s - s0*s0*s0;
    for (int row = 0; row < 2; ++row)
        for (int col = 0; col < 6; ++col)
            gain[row][col] = K_153[row][col] + K_C[0][row][col]*ds1
                           + K_C[1][row][col]*ds2 + K_C[2][row][col]*ds3;
}


/**
 * @brief  电机转子 RPM 换算为轮心线速度
 * @param  rpm      电机转子转速 [RPM]
 * @param  rpm_sign 符号 (WHEEL_V_SIGN_L/R)
 * @return 轮心线速度 [m/s]
 */
float Balance_WheelVelocity(float rpm, float rpm_sign)
{
    return rpm * WHEEL_RPM_TO_M_S * rpm_sign;
}

/**
 * @brief  更新整车共享轮速与位移 (左腿任务独占调用)
 * @param  sh        共享状态
 * @param  rpm_left  左轮转速 [RPM]
 * @param  rpm_right 右轮转速 [RPM]
 * @param  dt        控制周期 [s]
 * @return 无
 */
void Balance_SharedUpdate(balance_shared_t *sh, float rpm_left, float rpm_right, float dt)
{
    sh->vL = Balance_WheelVelocity(rpm_left, WHEEL_V_SIGN_L);
    sh->vR = Balance_WheelVelocity(rpm_right, WHEEL_V_SIGN_R);
    sh->v = 0.5f * (sh->vL + sh->vR);
    /* x 为实测位移积分, 不钳位 (钳位会破坏 x_dot=v); 控制复位时原点清零 */
    sh->x += sh->v * dt;
}

/**
 * @brief  复位单腿平衡状态
 * @param  bal  单腿状态
 * @return 无
 */
void Balance_Reset(balance_t *bal)
{
    memset(bal, 0, sizeof(*bal));
}

/**
 * @brief 更新单腿动力学状态，左右腿使用同一接口
 * @param bal 单腿状态
 * @param sh 共享轮心位移和速度 [m, m/s]
 * @param theta_b 机体系腿角 [rad]，等于 theta+phi
 * @param dtheta_b 机体系腿角速度 [rad/s]
 * @param phi 模型机体俯仰 [rad]，由任务层完成 IMU 符号换算
 * @param dphi 模型机体角速度 [rad/s]
 * @return 无
 */
void Balance_StateUpdate(balance_t *bal, const balance_shared_t *sh, float theta_b, float dtheta_b, float phi, float dphi)
{
    // 姿态与本腿世界系腿角 (机体系腿角 - 机身俯仰)
    bal->phi = phi;
    bal->dphi = dphi;
    bal->theta = LQR_LEG_SIGN * theta_b - bal->phi;
    bal->dtheta = LQR_LEG_SIGN * dtheta_b - bal->dphi;

    // 共享位移与速度
    bal->x = sh->x;
    bal->v = sh->v;

}

/**
 * @brief 双腿状态取平均，左腿任务调用一次
 * @param sh 共享动力学状态，x/v 由轮速积分接口维护
 * @param left 左腿动力学状态
 * @param right 右腿动力学状态
 * @return 无
 */
void Balance_MeanUpdate(balance_shared_t *sh, const balance_t *left, const balance_t *right)
{
    sh->theta = 0.5f * (left->theta + right->theta);
    sh->dtheta = 0.5f * (left->dtheta + right->dtheta);
}

/**
 * @brief 根据共享状态计算一次对称 LQR 输出
 * @param bal 提供机体俯仰，接收 T [N*m]、Tp [N*mm]
 * @param sh 共享动力学状态
 * @param Lt_mm 左右腿实测平均长度 [mm]
 * @return 无
 */
void Balance_LQRCalc(balance_t *bal, const balance_shared_t *sh, float Lt_mm)
{
    // LQR 状态顺序: theta, theta_dot, x, x_dot, phi, phi_dot
    float gain[2][6];
    gainAtLength(Lt_mm, gain);
    float err[6] = {
        sh->theta - THETA_E_RAD,
        sh->dtheta,
        sh->x,
        sh->v,
        bal->phi,
        bal->dphi,
    };

    // 第一行轮力矩, 第二行髋力矩, 单位均为 N*m
    float T = 0.0f;
    float Tp = 0.0f;
    for (int j = 0; j < 6; j++)
    {
        T -= gain[0][j] * err[j];
        Tp -= gain[1][j] * err[j];
    }

    // 模型输出 -> 驱动系符号换算 + 限幅
    T *= LQR_WHEEL_SIGN;
    Tp *= LQR_TP_SIGN;
    if (T >  LQR_T_LIMIT_NM) T =  LQR_T_LIMIT_NM;
    if (T < -LQR_T_LIMIT_NM) T = -LQR_T_LIMIT_NM;

    float Tpm = Tp * 1000.0f;
    if (Tpm >  LQR_TP_LIMIT_NMM) Tpm =  LQR_TP_LIMIT_NMM;
    if (Tpm < -LQR_TP_LIMIT_NMM) Tpm = -LQR_TP_LIMIT_NMM;

    bal->T = T;
    bal->Tp = Tpm;
}

