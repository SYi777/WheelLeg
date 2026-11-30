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
 *  控制输入: Lt_set、F_roll [N]、Tp [N*mm]; F 由 VMC 内部计算
 *  方向: e0=B/|B| 沿 O->B (伸长为正), n0=(-e0.y,e0.x) 沿 +angle 切向
 *  Tp 是绕 O 的虚拟腿角力矩, 不是某一台髋电机的力矩
 *
 *  对内 (运动学层): 直角坐标力 (Fx, Fy)
 *    由 VMC_force_polar_to_cart() 在模块内部转换为直角坐标,
 *    仅用于喂给 fivebar_force() (直角坐标雅可比 tau = J^T * F)。
 *    直角坐标只存在于 VMC 内部, 永不越过模块边界。
 *    Ft/Fx/Fy 仅供 Watch 观测; FK/Jac 有效且分配完成后才是本周期分配后值
 *
 *  失效时 Ft/Fx/Fy 可能保留旧值; 关节指令看 fk_s.tau_a/tau_b [N*mm]
 * ==================================================================== */

#ifndef __VMC_H
#define __VMC_H

#include "main.h"
#include "INS_task.h"
#include "forward_solution.h"

#define VMC_GRAVITY_FF_N       50.0f   // Effective feedforward [N], not derived from measured 15.8 kg total mass.
#define VMC_GRAVITY_COS_MIN   0.5f    // Cap gravity feedforward at 100 N beyond 60 deg leg tilt.
#define VMC_STAND_LT_MM        170.0f  // Final standing leg length [mm].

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
#define ANTI_SPLIT_KP          15000.0f // N*mm/rad
#define ANTI_SPLIT_MAX         5000.0f  // N*mm
#define ANTI_SPLIT_KD          1000.0f  // N*mm/(rad/s)

typedef struct
{
    // 输入
    float Lt_set;                          // 目标腿长[mm]
    float F_roll;                          // 横滚环给本侧的腿轴力修正 [N]; 腿任务左加右减
    float Tp;                              // 绕 O 的虚拟腿角力矩 [N*mm], 正向增大 angle; 非单电机力矩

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

    // 力链中间量: F 沿 e0, Ft 沿 n0; Fx/Fy 属于 FK 局部坐标 (+x 车前, +y 向下)
    float F;                               // 轴向力 [N] = F_spring+F_gravity+F_roll; 已做轴力限幅, 未经关节分配
    float Ft;                              // 切向力 [N]; 计算中为 Tp/Lt, 有效分配后为 Tp_out/Lt
    float Fx, Fy;                          // 局部 x/y 力 [N]; 有效分配后由 F_out/Tp_out 换算, 非电机指令
	
    // 分配与限幅: 先约束 Tp, 再用剩余关节力矩范围约束 F
    float F_spring, F_gravity;             // 腿长 PD 项/经验重力前馈 [N], 均未限幅
    float F_out, Tp_out;                   // 关节分配后的可行轴力 [N]/虚拟腿角力矩 [N*mm], 非反馈值
    float tau_a_req, tau_b_req;            // 分配前两关节请求力矩 [N*m]
    uint8_t axis_force_limited, hip_moment_limited; // 关节分配限幅, 不含 F 的初次轴力限幅

    // 输出
    FKSolve fk_s;                          // FK/Jac 及分配后的关节指令 tau_a/tau_b [N*mm]

    float ddLt;                            // 预留腿长加速度 [mm/s^2], 当前未计算
    float FN;                              // 预留地面支持力 [N], 当前未测量/计算
    uint8_t leg_flag;                      // 预留标志, 当前控制未使用
} vmc_t;

void VMC_init(vmc_t *vmc);
void VMC_Reset(vmc_t *vmc);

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
