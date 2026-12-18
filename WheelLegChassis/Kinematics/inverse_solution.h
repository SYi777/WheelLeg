/**
*@file inverse_solution.h
*@brief 平面五连杆机构逆运动学解算
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-6-17
*
*左侧观察，+x 朝车头，+y 向下。O 是髋轴，B 是目标轮心。
*OA = OC、AB = CB，OB 位于 AC 的垂直平分线上。
*offset = acos((L1*L1 + Lt*Lt - L3*L3) / (2*L1*Lt))
*qa = polar - FK_OPEN_SIGN * offset，qb = polar + FK_OPEN_SIGN * offset。
*主动杆张角 2*offset 可跨过 pi，正解回代核对轮心和限位。
**/

#ifndef INVERSE_SOLUTION_H
#define INVERSE_SOLUTION_H

#include <stdbool.h>
#include <stdint.h>
#include "forward_solution.h"

#ifdef __cplusplus
extern "C" {
#endif

// 逆解状态码
typedef enum {
    IK_OK = 0,
    IK_ERROR_UNREACHABLE,       // B 超出工作空间
    IK_ERROR_TRIANGLE,          // 三角 OAB / OCB 不成立
    IK_ERROR_NO_SOLUTION,       // 超限或正解回代失败
} IKStatus;

// 逆解结果
typedef struct {
    IKStatus status;
    float    qa;             // OA 驱动角[rad]
    float    qb;              // OC 驱动角[rad]
    Point2D  B;                 // 闭环验证末端点[mm]
    bool     elbow_down;        // O、B 在 AC 异侧时为 true，仅供观察
} IKResult;

// 接口

/**
 * @brief  逆运动学核心
 * @param  xb  末端目标 X 坐标[mm]
 * @param  yb  末端目标 Y 坐标[mm]
 * @return IKResult 解算结果 (解选择由 ASSEMBLY_MODE 宏控制)
 */
IKResult fivebar_ik(float xb, float yb);

#ifdef __cplusplus
}
#endif
#endif // INVERSE_SOLUTION_H
