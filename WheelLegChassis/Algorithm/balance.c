/**
*@file balance.c
*@brief 单腿 LQR 平衡状态更新与力矩计算
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/11
*
*左右腿使用各自的腿角和腿长；整车 x/v 由 slip_detect 提供。
**/
#include "balance.h"
#include <string.h>

// 本模块控制参数
#define THETA_E_RAD         0.0f      // 世界系平衡腿角 [rad]
#define LQR_TP_LIMIT_NM     13.0f     // 虚拟髋力矩请求 [N*m]
#define WHEEL_RPM_TO_M_S    0.000327f // 电机转子 RPM 到轮心速度 [m/s/RPM]

// 单侧纵向 LQR 增益 K: 本腿角度 + 整车 x/v + 机身俯仰
// Q=diag(10,1,50,10,800,1), R=diag(20,1); 模型输出 u=-K*e
// 第一行为轮力矩, 第二行为髋力矩
// 拟合范围 150~325 mm，保留 153 mm 的 K；L、y、Ip 按原模型固定。
static const float K_153[2][6] = {
    {-8.60197f, -1.19550f, -1.38274f, -1.70608f,  5.21923f, 0.91107f},
    {13.54527f,  2.08208f,  3.42935f,  3.90445f, 24.80724f, 2.06992f}
};
// K(s) = K_153 + C1*s + ... + C5*s^5，系数由 fit_leg_length_k.py 生成。
static const float K_C[5][2][6] = {
    {
        {-2.613961530f, -0.137071324f, -0.000956779f,  0.101552140f, -1.446023083f, -0.328270193f},
        { 3.871668962f,  0.258959531f, -0.008987448f, -0.180844826f,  2.325152989f,  0.484443617f}
    },
    {
        { 0.685594748f, -0.240970729f, -0.155913304f, -0.311969925f,  0.084787307f,  0.143853260f},
        {-5.592171765f, -0.349518558f, -1.237068906f, -1.137040608f,  1.932656290f,  0.216181296f}
    },
    {
        {-0.444897698f,  0.086583951f,  0.142573816f,  0.251116650f,  0.039042258f, -0.079869399f},
        { 3.409897081f,  0.291106691f,  1.031339672f,  0.995150088f, -2.495914581f, -0.370865519f}
    },
    {
        { 0.260564138f, -0.023118041f, -0.065805041f, -0.120017264f,  0.004616184f,  0.037322975f},
        {-1.391741915f, -0.177221674f, -0.504026069f, -0.503286025f,  1.312121519f,  0.221576674f}
    },
    {
        {-0.069445495f,  0.003656688f,  0.013862802f,  0.027111406f, -0.004375230f, -0.008549110f},
        { 0.297734386f,  0.048959437f,  0.119427990f,  0.122196009f, -0.302344628f, -0.055885683f}
    }
};

// 根据本腿实测腿长计算 K，超出拟合范围时使用边界值。
static void gainAtLength(float Lt_mm, float gain[2][6])
{
    if (Lt_mm != Lt_mm) Lt_mm = 153.0f;
    if (Lt_mm < 150.0f) Lt_mm = 150.0f;
    if (Lt_mm > 325.0f) Lt_mm = 325.0f;
    float s = (Lt_mm - 153.0f) / 172.0f;
    for (int row = 0; row < 2; ++row)
    {
        for (int col = 0; col < 6; ++col)
        {
            float delta = K_C[4][row][col];
            for (int degree = 3; degree >= 0; --degree)
                delta = K_C[degree][row][col] + s * delta;
            gain[row][col] = K_153[row][col] + s * delta;
        }
    }
}


/**
 * @brief  电机转子 RPM 换算为轮心线速度
 * @param  rpm      电机转子转速 [RPM]
 * @param  rpm_sign 轮速符号, 左轮 -1, 右轮 +1
 * @return 轮心线速度 [m/s]
 */
float Balance_WheelVelocity(float rpm, float rpm_sign)
{
    return rpm * WHEEL_RPM_TO_M_S * rpm_sign;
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
 * @brief  将单腿机体系腿角换算为动力学世界系腿角
 * @param  bal       本腿角度状态
 * @param  theta_b   机体系腿角 [rad]
 * @param  dtheta_b  机体系腿角速度 [rad/s]
 * @param  phi       机身俯仰 [rad]
 * @param  dphi      机身俯仰角速度 [rad/s]
 * @return 无
 */
void Balance_StateUpdate(balance_t *bal, float theta_b, float dtheta_b, float phi, float dphi)
{
    bal->theta = LQR_LEG_SIGN * theta_b - phi;
    bal->dtheta = LQR_LEG_SIGN * dtheta_b - dphi;
}

/**
 * @brief  根据本腿角度、腿长和整车状态计算本腿 LQR 输出
 * @param  bal    本腿角度状态，接收 T/Tp [N*m]
 * @param  Lt_mm  本腿实测腿长 [mm]
 * @param  x_err  位置误差 x-x_ref [m]
 * @param  v_err  速度误差 v-v_ref [m/s]
 * @param  phi    机身俯仰 [rad]
 * @param  dphi   机身俯仰角速度 [rad/s]
 * @return 无
 */
void Balance_LQRCalc(balance_t *bal, float Lt_mm, float x_err, float v_err,
                     float phi, float dphi)
{
    // LQR 状态顺序: theta, theta_dot, x, x_dot, phi, phi_dot
    float gain[2][6];
    gainAtLength(Lt_mm, gain);
    float err[6] = {
        bal->theta - THETA_E_RAD,
        bal->dtheta,
        x_err,
        v_err,
        phi,
        dphi,
    };

    // 第一行轮力矩, 第二行髋力矩, 单位均为 N*m
    float T = 0.0f;
    float Tp = 0.0f;
    for (int j = 0; j < 6; j++)
    {
        T -= gain[0][j] * err[j];
        Tp -= gain[1][j] * err[j];
    }

    // 模型输出 -> 驱动系符号换算; 轮矩在双轮合成后统一限幅
    T *= LQR_WHEEL_SIGN;
    Tp *= LQR_TP_SIGN;
    if (Tp >  LQR_TP_LIMIT_NM) Tp =  LQR_TP_LIMIT_NM;
    if (Tp < -LQR_TP_LIMIT_NM) Tp = -LQR_TP_LIMIT_NM;

    bal->T = T;
    bal->Tp = Tp;
}

