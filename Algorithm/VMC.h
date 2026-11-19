/**
*@file VMC.h
*@brief 虚拟模型控制参数、状态与接口声明
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/9/30
*
*坐标和力的正方向约定见下方说明。
**/
/* ====================================================================
 *  VMC - 虚拟模型控制
 *
 *  FK 局部坐标: 从车辆左侧看，车头在画面左边；+X 朝车头，+Y 朝下。
 *  模块边界与力坐标约定:
 *
 *  对外 (控制层): 极坐标力 (F, Tp)
 *    F = 期望沿腿轴力 [N], 方向 O->B (推轮远离车身)
 *    Tp = 虚拟髋力矩 [N*mm], 方向 +angle
 *
 *  对内 (运动学层): 直角坐标力 (Fx, Fy)
 *    由 VMC_force_polar_to_cart() 在模块内部转换为直角坐标,
 *    仅用于喂给 fivebar_force() (直角坐标雅可比 tau = J^T * F)。
 *    直角坐标只存在于 VMC 内部, 永不越过模块边界。
 *    (Fx/Fy/Ft 存于 vmc_t 仅为 Keil watch 调试观测, 语义上仍是内部量)
 *
 *  输出 (关节层): tau_a/tau_b [N*mm] 经 VMC_TorqueAllocate() 限幅分配后下发
 * ==================================================================== */

#ifndef __VMC_H
#define __VMC_H

#include "main.h"
#include "INS_task.h"
#include "forward_solution.h"

#define VMC_GRAVITY_FF_N       50.0f   // Effective feedforward [N], not derived from measured 15.8 kg total mass.
#define VMC_GRAVITY_COS_MIN   0.5f    // Cap gravity feedforward at 100 N beyond 60 deg leg tilt.
#define VMC_STAND_LT_MM        220.0f  // Final standing leg length [mm].
#define VMC_RISE_TIME_S        0.8f    // Smooth rise duration [s] from measured lengths.
#define VMC_RISE_MAX_ERR_MM    12.0f   // Pause both references if either leg lags [mm].

// VMC 参数
#define VMC_KP                 10.0f
#define VMC_KD                 0.1f
#define VMC_F_AXIS_MAX_N       250.0f
#define TORQUE_LIMIT           54.0f

// 横滚环参数
#define ROLL_KP                30.0f
#define ROLL_KD                10.0f
#define ROLL_MAX_OUT           5.0f

// 防劈叉环参数
#define ANTI_SPLIT_KP          1500.0f
#define ANTI_SPLIT_MAX         500.0f
#define ANTI_SPLIT_KD          100.0f

typedef struct
{
    // 输入
    float Lt_set;                          // 目标腿长[mm]
    float F_roll;                          // 横滚力差 [N]
    float Tp;                              // 虚拟髋力矩 [N·mm]

    //机体系：x 向车前、y 向下；Lt 是总腿长，不是质心投影 L
    //theta_b = theta + phi，不能直接复用为动力学世界系腿角
    // 状态
    float Lt;                              // 腿长 = |OB| [mm]
    float angle;                           // B 极角 = atan2(By, Bx) [rad], 站立 ≈ +π/2
    float theta_b;                         // 相对机体向下轴的腿角 = angle - pi/2 [rad]
    float dLt;                             // 腿伸缩速率 [mm/s] (虚拟弹簧阻尼项)
    float dtheta_b;                        // 腿轴摆动速率 [rad/s] 对极角求导
    float last_Lt;                         // 上一周期腿长 [mm]
    float last_angle;                      // 上一周期腿轴极角 [rad]
    uint8_t first_flag;                    // 首周期用当前值初始化 last_*, 防止差分算出 dt 尖峰

    // 力链中间量
    float F;                               // 期望沿腿轴力 [N] (分配前) = Kp·(Lt_set-Lt) + Kd·(0-dLt) + VMC_GRAVITY_FF_N/cos(theta_b-phi) + F_roll
    float Ft;                              // 切向力 [N] = Tp/Lt (沿 n0, 分配后为实际值)
    float Fx, Fy;                          // 直角坐标力 [N] (模块内部量, 控制层勿用)
	
	// 分配与限幅 (站立力矩截断变量)
	float F_spring, F_gravity;                 /* 截断前轴向力分量: 弹簧阻尼力/重力补偿 [N], 调试观测 */
    float F_out, Tp_out;       /* 分配后可行极坐标指令: 腿轴力/髋力矩 [N]/[N*mm], 实际下发 */
    float tau_a_req, tau_b_req;      /* 分配前关节请求力矩 [N*m], 由 tau_a/tau_b 换算 */
    uint8_t axis_force_limited, hip_moment_limited;// 限幅标志: 1=F_axis 被夹 / 髋力矩被等比缩小

    // 输出
    FKSolve fk_s;                          // 正解(含 A/C/B 点、th1/th2、delta 角、状态码) + 雅可比 J + 奇异标志 + tau_a/tau_b

    float ddLt;                            // 腿长二阶导 [mm/s^2]，预留离地检测
    float FN;                              // 地面支持力 [N]，预留离地检测
    uint8_t leg_flag;                      // 腿长完成标志
} vmc_t;

void VMC_init(vmc_t *vmc);

void VMC_StateUpdate(vmc_t *vmc, float joint_a_angle_rad, float joint_b_angle_rad, float dt);

void VMC_StateUpdateWithVelocity(vmc_t *vmc, float qa, float qb,
                                  float dqa, float dqb, float dt);
void VMC_ForceCalc(vmc_t *vmc, float joint_a_angle_rad, float joint_b_angle_rad, float phi_rad);
void VMC_TorqueAllocate(vmc_t *vmc, float torque_limit_Nm);

// 力坐标变换: 极坐标 (F,Tp) <-> 直角坐标 (Fx,Fy), 沿 OB 轴及其正切向分解
void VMC_force_polar_to_cart(const Point2D *B, float F, float Tp,
                             float *Fx, float *Fy);
void VMC_force_cart_to_polar(const Point2D *B, float Fx, float Fy,
                             float *F, float *Tp);

#endif
