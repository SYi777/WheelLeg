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
#define LQR_TP_LIMIT_NM     13.0f     // 虚拟髋力矩请求 [N*m]
#define WHEEL_RPM_TO_M_S    0.000327f // 电机转子 RPM 到轮心速度 [m/s/RPM]

// 有云台，整机体 18.5142 kg。DynamicDesign/dynamics/lqr.py fit --body with-gimbal
// Q = diag(10,1,50,10,800,1)，R = diag(20,1)。每阶的两行分别为 T、Tp。
// 下列范围只限制多项式求值，机械限位和遥控目标另设。
#define LQR_DEGREE  7
static const float LQR_K_C[LQR_DEGREE + 1][2][6] = {
    {
        { -10.5560026f, -0.829790115f, -1.00420117f, -1.20419085f, 4.48582172f, 0.830697179f },
        { 23.146677f, 2.82477474f, 5.46173811f, 6.15031385f, 17.7880859f, 1.96521473f }
    },
    {
        { -3.40927029f, -0.527956307f, -0.478224844f, -0.566065907f, -1.46213341f, -0.278453588f },
        { -4.1365366f, 0.323432177f, -1.75830626f, -1.84025574f, 7.8726182f, 1.42554128f }
    },
    {
        { 1.05476153f, -0.0241107866f, 0.226223096f, 0.231520236f, 0.0930403024f, 0.0414064191f },
        { -1.303406f, -0.218697384f, 0.132940814f, 0.134806782f, -3.68746328f, -0.714172065f }
    },
    {
        { -0.24472867f, 0.0227832999f, -0.0628551096f, -0.0604743138f, 0.188864648f, 0.0121428994f },
        { 1.59370339f, 0.0691481158f, 0.20503895f, 0.207028121f, 0.971566558f, 0.241029799f }
    },
    {
        { -0.0145232519f, -0.0125112375f, 0.00149948965f, -0.00093786465f, -0.133838311f, -0.0118412878f },
        { -0.817055464f, 0.000489039696f, -0.148230419f, -0.146902874f, 0.0237203296f, -0.0466815121f }
    },
    {
        { 0.0477608927f, 0.00404657936f, 0.0109120673f, 0.0122386534f, 0.0475556627f, 0.00315467711f },
        { 0.250781745f, -0.0139740696f, 0.0511619486f, 0.047731474f, -0.212927282f, -0.00511264056f }
    },
    {
        { -0.0268630385f, -0.00010576583f, -0.010589933f, -0.0115537448f, 0.00467831269f, 0.00401132181f },
        { 0.00782917161f, 0.00834068377f, 0.0108321905f, 0.0175370071f, 0.211267516f, 0.0132197971f }
    },
    {
        { 0.00664557982f, -0.000522151007f, 0.00444329577f, 0.00486823125f, -0.00971341692f, -0.00317854271f },
        { -0.0340177156f, -0.00145976536f, -0.0143216643f, -0.0181154627f, -0.0923554078f, -0.0060769557f }
    },
};

// 平衡腿角 [rad] 按升幂存储。机体水平时，每侧配平髋力矩 [N*m] 为常数。
static const float LQR_THETA_E_C[LQR_DEGREE + 1] = {
    0.015837254f, -0.0215617754f, 0.00572050409f, -0.00518543925f,
    0.00374792074f, -0.00144665467f, -0.00255321478f, -0.000152206019f
};
static const float LQR_TP_E_NM = 0.568917392f;

// K 和配平角共用拟合区间
static float lengthScale(float Lt_mm)
{
    if (Lt_mm != Lt_mm) Lt_mm = 153.0f;
    if (Lt_mm < 107.349457f) Lt_mm = 107.349457f;
    if (Lt_mm > 445.164581f) Lt_mm = 445.164581f;
    return (Lt_mm - 276.257019f) * 0.00592039805f;
}

static float thetaAtScale(float s)
{
    float theta_e = LQR_THETA_E_C[LQR_DEGREE];
    for (int i = LQR_DEGREE - 1; i >= 0; --i)
        theta_e = LQR_THETA_E_C[i] + s * theta_e;
    return theta_e;
}

// 自救只取配平角，无需计算整组增益
float Balance_ThetaE(float Lt_mm)
{
    return thetaAtScale(lengthScale(Lt_mm));
}

/**
 * @brief  按本腿实测长度同时求 K 和配平腿角
 * @param  Lt_mm  轮心到髋轴的距离 [mm]
 * @param  gain   本腿的 2 行 6 列反馈增益
 * @return 世界系平衡腿角 [rad]
 */
static float gainAtLength(float Lt_mm, float gain[2][6])
{
    float s = lengthScale(Lt_mm);
    for (int row = 0; row < 2; ++row)
    {
        for (int col = 0; col < 6; ++col)
        {
            float k = LQR_K_C[LQR_DEGREE][row][col];
            for (int i = LQR_DEGREE - 1; i >= 0; --i)
                k = LQR_K_C[i][row][col] + s * k;
            gain[row][col] = k;
        }
    }
    return thetaAtScale(s);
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
 * @param  alpha   机体系腿角 [rad]
 * @param  dalpha  机体系腿角速度 [rad/s]
 * @param  phi       机身俯仰 [rad]
 * @param  dphi      机身俯仰角速度 [rad/s]
 * @return 无
 */
void Balance_StateUpdate(balance_t *bal, float alpha, float dalpha, float phi, float dphi)
{
    bal->theta = LQR_LEG_SIGN * alpha - phi;
    bal->dtheta = LQR_LEG_SIGN * dalpha - dphi;
}

/**
 * @brief  根据本腿角度、腿长和整车状态计算本腿 LQR 输出
 * @param  bal    本腿角度状态，接收 T_drive/Tp [N*m]
 * @param  Lt_mm  本腿实测腿长 [mm]
 * @param  x_err  位置误差 x-x_ref [m]
 * @param  v_err  速度误差 v-v_ref [m/s]
 * @param  phi    机身俯仰 [rad]
 * @param  dphi   机身俯仰角速度 [rad/s]
 * @return 无
 */
void Balance_LQRCalc(balance_t *bal, float Lt_mm, float x_err, float v_err, float phi, float dphi)
{
    // LQR 状态顺序: theta, theta_dot, x, x_dot, phi, phi_dot
    float gain[2][6];
    float theta_e = gainAtLength(Lt_mm, gain);
    float err[6] = {
        bal->theta - theta_e,
        bal->dtheta,
        x_err,
        v_err,
        phi,
        dphi,
    };

    // 第一行轮力矩, 第二行髋力矩, 单位均为 N*m
    float T = 0.0f;
    float Tp = LQR_TP_E_NM;  // 配平输入减去状态反馈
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

    bal->T_drive = T;
    bal->Tp = Tp;
}

