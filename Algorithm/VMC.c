/**
*@file VMC.c
*@brief 虚拟模型控制与关节力矩映射
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/10
*
*通过等效运动学的雅可比，将腿轴力和髋力矩映射到关节。
**/
/* ====================================================================
 *  VMC - 虚拟模型控制
 *  力坐标约定见 VMC.h 头部: 对外极坐标 (F, Tp),
 *  直角坐标 (Fx, Fy) 只在本模块内部使用 (喂给 fivebar_force)。
 *  关节力矩按 DM8009 额定连续扭矩分配后下发。
 * ==================================================================== */

#include "VMC.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <float.h>

// 腿长控制参数
#define VMC_STAND_LT_MM      	155.0f 	// 站立腿长 [mm]
#define VMC_KP               	10.0f 	// 腿长比例 [N/mm]
#define VMC_KD                	0.1f 	// 腿长阻尼 [N/(mm/s)]
#define VMC_GRAVITY_FF_N     	50.0f	// 经验支撑前馈 [N]
#define VMC_GRAVITY_COS_MIN   	0.5f 	// 前馈分母下限
#define VMC_F_AXIS_MAX_N    	250.0f 	// 轴力请求上限 [N]
#define VMC_T_LIMIT 			20.0f 	// 单关节控制上限 [N*m]

vmc_t vmc_left_s;
vmc_t vmc_right_s;

/**
 * @brief  初始化本腿 VMC 状态与站立腿长目标
 * @param  vmc  本腿 VMC 状态
 * @return 无
 *
 * 清零力与力矩指令, 正解状态置为 FK_NO_SOLUTION。
 */
void VMC_init(vmc_t *vmc)
{
    vmc->Lt_set = VMC_STAND_LT_MM;   // 站立腿长目标
    vmc->first_flag = 1;
    vmc->F = 0.0f;
    vmc->Tp = 0.0f;
    vmc->fk_s.fk.status = FK_NO_SOLUTION;
	
	vmc->F_out = vmc->Tp_out = 0.0f;   // 分配后指令清零
    vmc->axis_force_limited = vmc->hip_moment_limited = 0U; // 限幅标志清零
}

/**
 * @brief  控制失能时清除 VMC 力矩输出，并重置速度计算起点
 * @param  vmc  单腿 VMC 状态
 * @return 无
 */
void VMC_Reset(vmc_t *vmc)
{
    vmc->Tp = 0.0f;
    vmc->F_out = 0.0f;
    vmc->Tp_out = 0.0f;
    vmc->axis_force_limited = 0U;
    vmc->hip_moment_limited = 0U;
    vmc->fk_s.tau_a = 0.0f;
    vmc->fk_s.tau_b = 0.0f;
    vmc->first_flag = 1U;
}

/**
 * @brief  由等效正解计算轮心位置、腿长与腿轴角速度
 * @param  vmc  本腿 VMC 状态
 * @param  joint_a_angle_rad  第 1 个驱动角 [rad]
 * @param  joint_b_angle_rad  第 2 个驱动角 [rad]
 * @param  dt  本次控制周期 [s]
 * @return 无
 *
 * 局部坐标 +x 朝车头、+y 朝下；角速度由相邻周期位置差计算。
 * FK 失败时置 first_flag, 恢复后用当前值重置差分基准, 避免 dt 尖峰。
 */
void VMC_StateUpdate(vmc_t *vmc, float joint_a_angle_rad, float joint_b_angle_rad, float dt)
{
	vmc->fk_s.fk = fivebar_fk(joint_a_angle_rad, joint_b_angle_rad);
	if(vmc->fk_s.fk.status != FK_OK )
	{
		vmc->first_flag = 1;
		vmc->fk_s.jac_ok = false;
		vmc->F_out = vmc->Tp_out = 0.0f;
		vmc->axis_force_limited = vmc->hip_moment_limited = 0U;
		return;
	}
	
	float bx = vmc->fk_s.fk.B.x;
	float by = vmc->fk_s.fk.B.y;
	
	vmc->Lt    = sqrtf(bx*bx + by*by);
	// FK: +x 朝车头，+y 朝下；B=(0,+L_t) 时腿竖直向下。
	vmc->angle  = atan2(by, bx);
	vmc->theta_b = vmc->angle - 1.57079632679f; // 相对机体向下轴
	
	if(vmc->first_flag)
	{
		vmc->last_Lt   = vmc->Lt;
        vmc->last_angle = vmc->angle;
        vmc->first_flag = 0;
	}
	
    vmc->dLt    = (vmc->Lt   - vmc->last_Lt)   / dt;
    vmc->dtheta_b = (vmc->angle - vmc->last_angle) / dt;
    vmc->last_Lt   = vmc->Lt;
    vmc->last_angle = vmc->angle;
}

/**
 * @brief  用关节反馈速度和雅可比更新轮心速度
 * @param  vmc  本腿 VMC 状态
 * @param  qa  第 1 个驱动角 [rad]
 * @param  qb  第 2 个驱动角 [rad]
 * @param  dqa  第 1 个驱动角速度 [rad/s]
 * @param  dqb  第 2 个驱动角速度 [rad/s]
 * @param  dt  本次控制周期 [s]
 * @return 无
 *
 * 用雅可比 J 把关节速度映射为轮心速度 (vx,vy), 再投影到腿轴方向与切向,
 * 得到 L_t_dot 与极角速度, 精度优于位置差分。
 */
void VMC_StateUpdateWithVelocity(vmc_t *vmc, float qa, float qb,
                                  float dqa, float dqb, float dt)
{
    VMC_StateUpdate(vmc, qa, qb, dt);
    if (vmc->fk_s.fk.status != FK_OK) return;
    vmc->fk_s.jac_ok = fivebar_jacobian(qa, qb, vmc->fk_s.fk.th1,
                                      vmc->fk_s.fk.th2, &vmc->fk_s.J);
    if (!vmc->fk_s.jac_ok) return;
    const Jacobian *j = &vmc->fk_s.J;
    const FKResult *fk = &vmc->fk_s.fk;
    float vx = j->j11 * dqa + j->j12 * dqb;
    float vy = j->j21 * dqa + j->j22 * dqb;
    float length2 = fk->B.x * fk->B.x + fk->B.y * fk->B.y;
    vmc->dLt = (fk->B.x * vx + fk->B.y * vy) / vmc->Lt;
    vmc->dtheta_b = (fk->B.x * vy - fk->B.y * vx) / length2;
}

/**
 * @brief  计算腿轴力并映射为两驱动关节力矩
 * @param  vmc  本腿 VMC 状态及目标髋力矩
 * @param  joint_a_angle_rad  第 1 个驱动角 [rad]
 * @param  joint_b_angle_rad  第 2 个驱动角 [rad]
 * @param  phi_rad  模型机体俯仰角 [rad], 世界系腿角 = theta_b-phi_rad
 * @param  dLt_set  目标伸缩速度 [mm/s]
 * @return 无
 *
 * 腿轴力 = 长度弹簧阻尼 + 重力补偿 + 横滚修正:
 *   F_spring  = VMC_KP*(Lt_set-Lt) + VMC_KD*(dLt_set-dLt)  [N]
 *   F_gravity = VMC_GRAVITY_FF_N/max(cos(theta_b-phi), VMC_GRAVITY_COS_MIN) [N]
 * F_spring/F_gravity 是未限幅的分量; F 经 VMC_F_AXIS_MAX_N 初次限幅。
 * VMC_TorqueAllocate() 再按关节力矩上限得到 F_out/Tp_out 及最终 tau。
 */
void VMC_ForceCalc(vmc_t *vmc, float joint_a_angle_rad, float joint_b_angle_rad,
                   float phi_rad, float dLt_set)
{
	if(vmc->fk_s.fk.status != FK_OK)
	{
		vmc->fk_s.tau_a = vmc->fk_s.tau_b = 0;
		vmc->F_out = vmc->Tp_out = 0.0f;
		vmc->axis_force_limited = vmc->hip_moment_limited = 0U;
		return;
	}
	
	float F_spring = VMC_KP * (vmc->Lt_set - vmc->Lt) + VMC_KD * (dLt_set - vmc->dLt);
	float theta_world = vmc->theta_b - phi_rad;
	float gravity_cos = cosf(theta_world);
	if (gravity_cos < VMC_GRAVITY_COS_MIN) gravity_cos = VMC_GRAVITY_COS_MIN;
	float F_gravity = VMC_GRAVITY_FF_N / gravity_cos;
	vmc->F_spring = F_spring;
    vmc->F_gravity = F_gravity;
    vmc->F = F_spring + F_gravity + vmc->F_roll;
	if(vmc->F > VMC_F_AXIS_MAX_N)
	{
		vmc->F =  VMC_F_AXIS_MAX_N;
	}
	if(vmc->F < -VMC_F_AXIS_MAX_N)
	{
		vmc->F = -VMC_F_AXIS_MAX_N;
	}
	
    // 几何长度用 mm, 力矩先换成 N*mm 再求切向力
	vmc->Ft = vmc->Tp * 1000.0f / vmc->Lt;
	VMC_force_polar_to_cart(&vmc->fk_s.fk.B, vmc->F, vmc->Tp, &vmc->Fx, &vmc->Fy);
	
	vmc->fk_s.jac_ok = fivebar_jacobian(joint_a_angle_rad, joint_b_angle_rad, vmc->fk_s.fk.th1, vmc->fk_s.fk.th2, &vmc->fk_s.J);
	
	if(vmc->fk_s.jac_ok)
	{
		fivebar_force(&vmc->fk_s.J, vmc->Fx, vmc->Fy, &vmc->fk_s.tau_a, &vmc->fk_s.tau_b);
		VMC_TorqueAllocate(vmc, VMC_T_LIMIT);
	}
	else
	{
		vmc->fk_s.tau_a = vmc->fk_s.tau_b = 0.0f;
		vmc->F_out = vmc->Tp_out = 0.0f;
		vmc->axis_force_limited = vmc->hip_moment_limited = 0U;
	}
}

//-------------------------------private-----------------------------------------------

/**
 * @brief  将腿轴力和髋力矩转换到正解局部直角坐标
 * @param  B  局部坐标中的轮心位置 [mm]
 * @param  F  沿 O 到 B 的腿轴力 [N]
 * @param  Tp  绕腿轴角正向的广义力矩 [N*m]
 * @param  Fx  输出局部 x 方向力 [N]
 * @param  Fy  输出局部 y 方向力 [N]
 * @return 无
 *
 * 切向单位向量 n0 = (-B.y, B.x)/|B|,
 * F_cart = F_axis*e0 + F_tangent*n0, 其中 F_tangent = 1000*T_p/|B|。
 */
void VMC_force_polar_to_cart(const Point2D *B, float F, float Tp,
                             float *Fx, float *Fy)
{
    float Lt = sqrtf(B->x * B->x + B->y * B->y);
    float inv_L_t_mm = 1.0f / Lt;          // FK 保证 |OB| >= 40mm, 不会除零
    float e0_x = B->x * inv_L_t_mm;
    float e0_y = B->y * inv_L_t_mm;
    float Ft = Tp * 1000.0f * inv_L_t_mm; // N*m / mm -> N

    *Fx = F * e0_x - Ft * e0_y;
    *Fy = F * e0_y + Ft * e0_x;
}

/**
 * @brief  将局部直角坐标力转换为腿轴力和髋力矩
 * @param  B  局部坐标中的轮心位置 [mm]
 * @param  Fx  局部 x 方向力 [N]
 * @param  Fy  局部 y 方向力 [N]
 * @param  F  输出腿轴力 [N]
 * @param  Tp  输出广义髋力矩 [N*m]
 * @return 无
 *
 * 投影: F_axis = F·e0, F_tangent = F·n0, T_p = F_tangent*|B|/1000,
 * 其中 e0 = B/|B|, n0 = (-B.y, B.x)/|B|。
 */
void VMC_force_cart_to_polar(const Point2D *B, float Fx, float Fy,
                             float *F, float *Tp)
{
    float Lt = sqrtf(B->x * B->x + B->y * B->y);
    float inv_L_t_mm = 1.0f / Lt;
    float e0_x = B->x * inv_L_t_mm;
    float e0_y = B->y * inv_L_t_mm;
    float Ft = -Fx * e0_y + Fy * e0_x;  // 切向分量 F·n0 [N]

    *F = Fx * e0_x + Fy * e0_y;
    *Tp = Ft * Lt * 0.001f; // N*mm -> N*m
}

/**
 * @brief  按关节力矩上限分配腿轴力与髋力矩, 并重算关节力矩
 * @param  vmc  本腿 VMC 状态 (输入 F/Tp, 输出分配结果)
 * @param  torque_limit_Nm  单关节力矩上限 [N*m]
 * @return 无
 *
 * 四步:
 * 1) 记录截断前关节力矩 tau_a_req/tau_b_req [N*m];
 * 2) 髋力矩优先: 把 T_p 产生的两关节力矩等比压进 ±torque_limit_Nm,
 *    超限时整体缩小 moment_Nm, 并置 hip_moment_limited = 1;
 * 3) 用剩余扭矩空间夹 F_axis: 由 tau_i = force_gain[i]*F + hip_torque[i]
 *    反解 |tau_i| <= torque_limit_Nm 的可行区间并夹入, 被夹时置
 *    axis_force_limited = 1, 区间为空则取 F = 0;
 * 4) 用可行力重算 J^T F: 由 F_out/Tp_out 转直角坐标,
 *    调用 fivebar_force() 写回 tau_a/tau_b。
 *
 * 记 e0 = B/|B|, n0 = (-e0.y, e0.x), 则 tau_i = force_gain[i]*F_axis + hip_torque[i]:
 *   force_gain[i]  = (J^T e0)_i / 1000      轴向力到关节力矩的增益 [N*m/N]
 *   moment_gain[i] = (J^T n0)_i / |B|       髋力矩到关节力矩的增益 (无量纲)
 *   hip_torque[i]  = moment_gain[i]*T_p     髋力矩分量产生的关节力矩 [N*m]
 * 分配后指令存 F_out/Tp_out, 供 Keil watch 调试观测。
 */
void VMC_TorqueAllocate(vmc_t *vmc, float torque_limit_Nm)
{
    vmc->tau_a_req = vmc->fk_s.tau_a; // 分配前关节力矩 [N*m]
    vmc->tau_b_req = vmc->fk_s.tau_b;
    vmc->axis_force_limited = vmc->hip_moment_limited = 0U;// 清限幅标志
    if (vmc->fk_s.fk.status != FK_OK || !vmc->fk_s.jac_ok
        || vmc->Lt <= 0.0f || torque_limit_Nm <= 0.0f)
    {
        vmc->F_out = vmc->Tp_out = 0.0f;// 无效状态清零
        vmc->fk_s.tau_a = vmc->fk_s.tau_b = 0.0f;
        return;
    }
    const Jacobian *j = &vmc->fk_s.J;
    float ex = vmc->fk_s.fk.B.x / vmc->Lt;// 腿轴单位向量 e0
    float ey = vmc->fk_s.fk.B.y / vmc->Lt;// 腿轴单位向量 e0
    float force_gain[2] = {(j->j11 * ex + j->j21 * ey) / 1000.0f,
                           (j->j12 * ex + j->j22 * ey) / 1000.0f};
    float moment_gain[2] = {(-j->j11 * ey + j->j21 * ex) / vmc->Lt,
                            (-j->j12 * ey + j->j22 * ex) / vmc->Lt};
    float moment_Nm = vmc->Tp; // 期望虚拟髋力矩 [N*m]
    float hip_torque[2] = {moment_gain[0] * moment_Nm,
                           moment_gain[1] * moment_Nm};
    float peak = fmaxf(fabsf(hip_torque[0]), fabsf(hip_torque[1]));// 两关节峰值 [N*m]
    if (peak > torque_limit_Nm)
    {
        float scale = torque_limit_Nm / peak;// 等比缩小系数
        moment_Nm *= scale;
        hip_torque[0] *= scale;
        hip_torque[1] *= scale;
        vmc->hip_moment_limited = 1U;
    }
    float force_low = -FLT_MAX, force_high = FLT_MAX;// 可行轴向力区间 [N]
    for (int i = 0; i < 2; ++i)
    {
        if (fabsf(force_gain[i]) < 1e-8f) continue;
        float a = (-torque_limit_Nm - hip_torque[i]) / force_gain[i];// tau=-limit 对应力 [N]
        float b = ( torque_limit_Nm - hip_torque[i]) / force_gain[i];// tau=+limit 对应力 [N]
        float low = fminf(a, b), high = fmaxf(a, b);
        force_low = fmaxf(force_low, low);
        force_high = fminf(force_high, high);
    }
    float force_N = vmc->F;// 夹入可行区间
    if (force_N < force_low) force_N = force_low;
    if (force_N > force_high) force_N = force_high;
    // 髋力矩等比缩放后, 零轴向力总是可行
    if (force_low > force_high) force_N = 0.0f;
    vmc->axis_force_limited = fabsf(force_N - vmc->F) > 1e-3f;// 记录是否被夹
    vmc->F_out = force_N;// 分配后可行指令
    vmc->Tp_out = moment_Nm; // 分配后髋力矩 [N*m]
    vmc->Ft = vmc->Tp_out * 1000.0f / vmc->Lt; // 实际切向力 [N]
    VMC_force_polar_to_cart(&vmc->fk_s.fk.B, force_N, vmc->Tp_out,
                            &vmc->Fx, &vmc->Fy);
    fivebar_force(j, vmc->Fx, vmc->Fy,
                   &vmc->fk_s.tau_a, &vmc->fk_s.tau_b); // 可行关节力矩 [N*m]
}

