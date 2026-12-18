/**
*@file inverse_solution.c
*@brief 平面五连杆机构逆运动学解算
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-6-17
*
*OB 为 AC 的垂直平分线，qa、qb 相对 OB 对称，偏角可超过 90 度。
**/

#include "inverse_solution.h"
#include <math.h>

#define IK_POS_TOL  0.5f  // 正解闭环位置容差 [mm]

// 驱动角归算到 [0, 2*pi)
static float wrap_pos(float angle)
{
    const float two_pi = 6.283185307179586f;
    angle = fmodf(angle, two_pi);
    return angle < 0.0f ? angle + two_pi : angle;
}

/**
 * @brief  由轮心位置求共轴驱动角，装配分支及限位与正解一致
 * @param  xb  轮心向车前的坐标 [mm]
 * @param  yb  轮心向车下的坐标 [mm]
 * @return IKResult  驱动角、正解回代坐标与状态
 */
IKResult fivebar_ik(float xb, float yb)
{
    IKResult ik = {IK_OK, 0.0f, 0.0f, {0.0f, 0.0f}, false};
    float Lt = sqrtf(xb * xb + yb * yb);
    if (!(Lt > EPS))
    {
        ik.status = IK_ERROR_UNREACHABLE;
        return ik;
    }

    // 三角形 OAB 的余弦定理，offset 为主动杆有向张角的一半
    float cos_offset = (L1 * L1 + Lt * Lt - L3 * L3) / (2.0f * L1 * Lt);
    if (fabsf(cos_offset) > 1.0f + EPS)
    {
        ik.status = IK_ERROR_TRIANGLE;
        return ik;
    }

    float offset = acosf(fmaxf(-1.0f, fminf(1.0f, cos_offset)));
    float polar = atan2f(yb, xb);
    float qa = wrap_pos(polar - FK_OPEN_SIGN * offset);
    float qb = wrap_pos(polar + FK_OPEN_SIGN * offset);

    // 限位由正解统一检查，同时校验回代的轮心坐标
    FKResult fk = fivebar_fk(qa, qb);
    float dx = fk.B.x - xb;
    float dy = fk.B.y - yb;
    if (fk.status != FK_OK || dx * dx + dy * dy > IK_POS_TOL * IK_POS_TOL)
    {
        ik.status = IK_ERROR_NO_SOLUTION;
        return ik;
    }

    ik.qa = qa;
    ik.qb = qb;
    ik.B = fk.B;
    ik.elbow_down = fk.delta_input < 3.14159265359f - EPS;
    return ik;
}
