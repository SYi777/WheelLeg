/**
*@file forward_solution.c
*@brief 平面五连杆机构正运动学解算
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-6-17
*
*左侧观察，+x 朝车头，+y 向下。轮心 B 位于等效连杆 AC 的垂直平分线上。
*固定 AC × AB 的符号，主动杆张角经过 180 度时保持同一装配分支。
**/

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "forward_solution.h"

/* ===================== 配置项 ===================== */
/* 是否使用 ARM DSP 库加速三角函数 */
#define USE_ARM_DSP

#ifdef USE_ARM_DSP
# include "arm_math.h"
// 单精度正弦函数封装
static float fsin(float x)  { return arm_sin_f32(x); }
// 单精度余弦函数封装
static float fcos(float x)  { return arm_cos_f32(x); }
#else
// 单精度正弦函数封装
static float fsin(float x)  { return sinf(x); }
// 单精度余弦函数封装
static float fcos(float x)  { return cosf(x); }
#endif

// 单精度反正切函数封装
static float fatan2(float y, float x) { return atan2f(y, x); }
// 单精度平方根函数封装
static float fsqrt(float x)           { return sqrtf(x); }

/* ===================== 角度归算工具 ===================== */

// 将角度归算到 [-pi, pi]
static inline float wrap(float a) {
    const float two_pi = 6.283185307179586f;
    const float pi     = 3.141592653589793f;
    a = fmodf(a, two_pi);
    if (a >  pi) a -= two_pi;
    if (a < -pi) a += two_pi;
    return a;
}

// 将角度归算到 [0, 2*pi)
static inline float wrap_pos(float a) {
    const float two_pi = 6.283185307179586f;
    a = fmodf(a, two_pi);
    return a < 0.0f ? a + two_pi : a;
}

// 主动杆沿收腿方向的有向张角 [rad]，保留超过 pi 的部分
static inline float relative_angle(float qa, float qb)
{
    return wrap_pos(FK_OPEN_SIGN * (qb - qa));
}

/**
 * @brief  由共轴驱动角求轮心，按装配方向取 AC 垂直平分线上的交点
 * @param  qa  OA 极角 [rad]
 * @param  qb  OC 极角 [rad]
 * @return FKResult  关节坐标、从动杆极角、张角及状态
 */
FKResult fivebar_fk(float qa, float qb)
{
    FKResult r = {0};
    const float rad = 0.01745329252f;

    // 等效主动杆端点 [mm]
    r.A.x = L1 * fcos(qa);
    r.A.y = L1 * fsin(qa);
    r.C.x = L2 * fcos(qb);
    r.C.y = L2 * fsin(qb);

    float dx = r.C.x - r.A.x;
    float dy = r.C.y - r.A.y;
    float d2 = dx * dx + dy * dy;
    if (d2 < EPS * EPS)
    {
        r.status = FK_SINGULARITY;
        return r;
    }

    // M 为 AC 中点，h = |MB|。两交点由有向法线 (dy, -dx) 区分。
    float h2 = L3 * L3 - 0.25f * d2;
    if (!(h2 >= 0.0f))
    {
        r.status = FK_NO_SOLUTION;
        return r;
    }

    float scale = FK_OPEN_SIGN * fsqrt(h2 / d2);
    r.B.x = 0.5f * (r.A.x + r.C.x) + scale * dy;
    r.B.y = 0.5f * (r.A.y + r.C.y) - scale * dx;

    // 从动杆极角用于雅可比，干涉检查只取从动杆的小夹角
    r.th1 = wrap_pos(fatan2(r.B.y - r.A.y, r.B.x - r.A.x));
    r.th2 = wrap_pos(fatan2(r.B.y - r.C.y, r.B.x - r.C.x));
    r.delta_input = relative_angle(qa, qb);
    r.delta_passive = fabsf(wrap(r.th2 - r.th1));

    // 允许边界角在单精度归算时有微小舍入误差
    if (r.delta_input < FK_OPEN_MIN_DEG * rad - EPS ||
        r.delta_input > FK_OPEN_MAX_DEG * rad + EPS ||
        r.delta_passive < FK_PASSIVE_MIN_DEG * rad - EPS ||
        r.delta_passive > FK_PASSIVE_MAX_DEG * rad + EPS)
    {
        r.status = FK_OUT_OF_RANGE;
        return r;
    }

    r.status = FK_OK;
    return r;
}

/**
 * @brief  由驱动角速度求轮心速度的雅可比
 * @param  qa  第 1 个驱动角 [rad]
 * @param  qb  第 2 个驱动角 [rad]
 * @param  th1  从动杆 AB 的FK 机体系极角 [rad]
 * @param  th2  从动杆 CB 的FK 机体系极角 [rad]
 * @param  J  输出 2x2 雅可比矩阵 [mm]
 * @return true 可计算; false 分母接近零 (奇异), 此时 J 清零
 *
 * 令 s1=L1*sin(th1-qa)、s2=L2*sin(th2-qb);
 * J=[sin(th2)*s1, -sin(th1)*s2; -cos(th2)*s1, cos(th1)*s2]/sin(th2-th1)。
 */
bool fivebar_jacobian(float qa, float qb, float th1, float th2, Jacobian *J)
{
    float sd = fsin(wrap(th2 - th1));
    if (fabsf(sd) < EPS)
	{
        J->j11 = J->j12 = J->j21 = J->j22 = 0.0f;
        return false;
    }

    float inv_sd = 1.0f / sd;
    float s1 = L1 * fsin(wrap(th1 - qa));
    float s2 = L2 * fsin(wrap(th2 - qb));

    float st2 = fsin(th2), ct2 = fcos(th2);
    float st1 = fsin(th1), ct1 = fcos(th1);

    J->j11 =  inv_sd *  st2 * s1;
    J->j12 =  inv_sd * -st1 * s2;
    J->j21 =  inv_sd * -ct2 * s1;
    J->j22 =  inv_sd *  ct1 * s2;

    return true;
}

// J 的长度单位为 mm, 映射后换算为 N*m
void fivebar_force(const Jacobian *J, float Fx, float Fy, float *tau_a, float *tau_b)
{
    *tau_a = (J->j11 * Fx + J->j21 * Fy) * 0.001f;
    *tau_b = (J->j12 * Fx + J->j22 * Fy) * 0.001f;
}

/**
 * @brief  依次求正解、雅可比和两驱动关节力矩
 * @param  qa  第 1 个驱动角 [rad]
 * @param  qb  第 2 个驱动角 [rad]
 * @param  Fx  轮心局部 x 方向力 [N]
 * @param  Fy  轮心局部 y 方向力 [N]
 * @return FKSolve, 含正解、雅可比及两关节力矩 [N*m]
 */
FKSolve fivebar_solve(float qa, float qb, float Fx, float Fy)
{
    FKSolve s = {0};
    s.fk = fivebar_fk(qa, qb);

    if (s.fk.status == FK_OK)
	{
        s.jac_ok = fivebar_jacobian(qa, qb, s.fk.th1, s.fk.th2, &s.J);
        if (s.jac_ok)
		{
            fivebar_force(&s.J, Fx, Fy, &s.tau_a, &s.tau_b);
        }
    }
    return s;
}
