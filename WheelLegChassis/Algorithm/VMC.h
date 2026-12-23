/**
*@file VMC.h
*@brief 虚拟模型控制参数、状态与接口声明
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/9/30
*
*坐标和力的正方向约定见下方说明。
**/
/* 角度与力方向（从车左侧看，车头在画面左边）:
 * 参考图的 x 箭头画向右；实车前方在画面左边，读图时要镜像屏幕方向。
 * O 为髋轴、B 为轮心；FK 机体系 +x 朝车头、+y 向下。
 * 图中 theta: 轮心->髋轴相对世界竖直向上的腿角，髋轴前移为正。
 * 图中 phi: 机体相对世界水平的俯仰角，机头上抬为正。
 * 图中 alpha: 腿相对机体向下轴的角 = theta + phi。
 * 等效主动关节角 qa、qb 分别从机体系 +x 量至 OA、OC。
 * leg_polar: O->B 从机体系 +x 起算的极角 = pi/2 + alpha。
 * Lt=|OB| 为髋轴到轮心的总腿长，L 为本车腿质心沿腿轴的投影。
 * F_axis 沿 O->B 为正；Tp 正向使 B 相对 O 向车后摆，关节力矩由雅可比换算。
 */

#ifndef __VMC_H
#define __VMC_H

#include <stdint.h>
#include "forward_solution.h"

// 初始化、自救和平衡共用的目标腿长范围 [mm]
#define LEG_LT_MIN    110.0f
#define LEG_LT_MAX    370.0f

typedef struct
{
    // 输入
    float Lt_set;                          // 目标腿长 [mm]
    float F_roll;                          // 本侧横滚轴力修正 [N]
    float Tp;                              // 绕髋轴广义力矩 [N*m]，正向增大 alpha

    // 正解状态
    float Lt;                              // |OB| [mm]
    float leg_polar;                       // atan2(B.y, B.x) [rad]
    float alpha;                           // leg_polar-pi/2 [rad], 世界角 theta=alpha-phi
    float dLt;                             // 腿长速度 [mm/s]
    float dalpha;                          // 机体系腿角速度 [rad/s]
    float last_Lt;                         // 差分用上周期腿长 [mm]
    float last_leg_polar;                  // 差分用上周期极角 [rad]
    uint8_t first_flag;                    // 首周期重置差分基准

    // 力链中间量
    float F_axis;                          // 沿 O→B 的轴力请求 [N]，已做轴力限幅
    float F_tan;                           // 切向力 [N]
    float Fx, Fy;                          // 轮心局部 x/y 力 [N]

    // 驱动限幅前的输出, 供 Watch 和 VOFA 观察
    float F_spring, F_gravity;             // 腿长 PD / 重力补偿分量 [N]
    float F_axis_out, Tp_out;              // 输出的轴力 [N] / 腿角力矩 [N*m]
    float tau_a_req, tau_b_req;            // 关节力矩请求 [N*m]
    uint8_t axis_force_limited;            // 起身时伸腿比例力受限
    uint8_t hip_moment_limited;            // 髋力矩限幅预留位
    FKSolve fk_s;                          // FK、雅可比及关节输出 tau_a/b [N*m]

    float ddLt;                            // 预留腿长加速度 [mm/s^2]
    float FN;                              // 预留地面支持力 [N]
    uint8_t leg_flag;                      // 预留腿长完成标志
} vmc_t;

void VMC_init(vmc_t *vmc);
void VMC_Reset(vmc_t *vmc);

void VMC_StateUpdate(vmc_t *vmc, float qa, float qb, float dt);
void VMC_StateUpdateWithVelocity(vmc_t *vmc, float qa, float qb, float dqa, float dqb, float dt);
float VMC_Gravity(float theta);
void VMC_ForceCalc(vmc_t *vmc, float qa, float qb, float phi, float dLt_set,
                   float rise_force, float rise_weight);

// 力坐标变换: 极坐标 (F_axis,Tp) <-> 直角坐标 (Fx,Fy), 沿 OB 轴及其正切向分解
void VMC_force_polar_to_cart(const Point2D *B, float F_axis, float Tp,
                             float *Fx, float *Fy);
void VMC_force_cart_to_polar(const Point2D *B, float Fx, float Fy,
                             float *F_axis, float *Tp);

#endif
