/**
*@file forward_solution.h
*@brief 平面五连杆机构正运动学解算
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-6-17
*
*串联腿的等效传动，O 为共轴髋点，B 为轮心。AB 是虚拟杆。
*左侧观察，+x 朝车头，+y 向下。qa、qb 是 OA、OC 从 +x 逆时针量起的极角。
*主动杆张角沿收腿方向增加，可连续跨过 180 度。装配分支由 AC × AB 的符号固定。
**/

#ifndef FORWARD_SOLUTION_H
#define FORWARD_SOLUTION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 等效杆长 [mm]，OA = OC，AB = CB
#define L1  210.0f
#define L2  L1
#define L3  250.0f
#define L4  L3

// 正逆解允许的主动杆张角 [度]，60~205 度对应腿长 408.75~97.61 mm
// 给架空伸展时的反馈留余量，控制目标上限由 LEG_LT_MAX 单独限制
#define FK_OPEN_MIN_DEG     60.0f
#define FK_OPEN_MAX_DEG    205.0f

// 从动杆小夹角 [度]，避开 AB、CB 共线
#define FK_PASSIVE_MIN_DEG  15.0f
#define FK_PASSIVE_MAX_DEG 175.0f
#define EPS  1e-6f

// 0: AC × AB < 0，张角为 qb - qa。1: AC × AB > 0，张角为 qa - qb。
#define ASSEMBLY_MODE  0
#if ASSEMBLY_MODE == 0
#define FK_OPEN_SIGN   1.0f
#elif ASSEMBLY_MODE == 1
#define FK_OPEN_SIGN  (-1.0f)
#else
#error Invalid ASSEMBLY_MODE
#endif

typedef struct { float x, y; } Point2D;

typedef enum {
    FK_OK = 0,
    FK_NO_SOLUTION,         /* 两圆无交点, 连杆无法到达 */
    FK_OUT_OF_RANGE,        /* 主动杆/从动杆夹角超出设定范围 */
    FK_SINGULARITY,         /* A 与 C 重合, 或方程退化 */
} FKStatus;

typedef struct {
    Point2D A;
    Point2D C;
    Point2D B;
    float th1;              /* 从动杆 AB FK 机体系极角 [rad], [0, 2*pi) */
    float th2;              /* 从动杆 CB FK 机体系极角 [rad], [0, 2*pi) */
    float delta_input;      /* 主动杆有向张角 [rad]，范围 [0, 2*pi) */
    float delta_passive;    /* 从动杆相对夹角 [rad], [0, pi]: 0=平行(伸腿极限), pi=共线(雅可比奇异) */
    FKStatus status;
} FKResult;

typedef struct {
    float j11, j12, j21, j22;
} Jacobian;

typedef struct {
    FKResult  fk;
    Jacobian  J;
    bool      jac_ok;
    float     tau_a;        /* 左驱动关节力矩 [N*m] */
    float     tau_b;        /* 右驱动关节力矩 [N*m] */
} FKSolve;

/* ====================================================================
 *  API
 * ==================================================================== */

/**
 * @brief  正运动学核心
 * @param  qa  OA 驱动角 [rad]
 * @param  qb  OC 驱动角 [rad]
 * @return FKResult 解算结果, 含 A、C、B 坐标 [mm]、th1/th2 [rad]、delta 角 [rad] 与状态码
 *
 * ASSEMBLY_MODE 固定轮心相对有向 AC 的侧别。
 */
FKResult fivebar_fk(float qa, float qb);

bool fivebar_jacobian(float qa, float qb, float th1, float th2, Jacobian *J);

// J 以 mm 计算, 输出关节力矩统一为 N*m
void fivebar_force(const Jacobian *J, float Fx, float Fy, float *tau_a, float *tau_b);

FKSolve fivebar_solve(float qa, float qb, float Fx, float Fy);

#ifdef __cplusplus
}
#endif
#endif /* FORWARD_SOLUTION_H */
