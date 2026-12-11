/**
*@file Leg_Tasks.c
*@brief 左右腿控制任务与电机输出 (双任务)
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/10
*
*左右任务按本腿角度和腿长各算一次 LQR，共用 slip_detect 的整车 x/v。
*左右轮力矩仍由左任务统一发送；横滚和防劈叉各任务按同一反馈计算。
*Working + Normal 接 LQR/VMC。Recovery 预留独立的自救输出。
**/
#include "Leg_Tasks.h"
#include "Remote_control.h"
#include "8009_CtrlApplications.h"
#include "DM_motor.h"
#include "VMC.h"
#include "3508_CtrlApplications.h"
#include "balance.h"
#include "slip_detect.h"
#include "INS_task.h"
#include "RobotState.h"
#include "forward_solution.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "dwt.h"
#include <math.h>

// 遥控目标限制
#define MOVE_V_MAX          1.0f   	// m/s
#define MOVE_A_MAX          5.0f   	// m/s^2
#define TURN_W_MAX          5.0f   	// rad/s
#define TURN_A_MAX          10.0f  	// rad/s^2
#define RC_DEADZONE         3.0f   	// 摇杆中位死区

#define LEG_LT_MIN    		155.0f  // 最短目标腿长 [mm]
#define LEG_LT_MAX    		320.0f  // 最长目标腿长 [mm]，留 5 mm 机械余量
#define LEG_LT_RATE    		80.0f   // 满杆伸缩速度 [mm/s]
#define LEG_LT_ACCEL       400.0f  // 伸缩加减速度 [mm/s^2]

// 轮轴力矩估算与转向、差速限制
#define WHEEL_TORQUE_PER_AMP 0.30f   // M3508 标称转矩常数 [N*m/A], 待实测校准
#define WHEEL_CTRL_T_LIMIT_NM 3.0f   // 轮轴连续额定力矩对应的控制请求 [N*m]
#define YAW_KP              0.40f   // N*m/rad
#define YAW_KD              0.30f   // N*m/(rad/s)
#define YAW_T_LIMIT         3.00f   // 单侧转向轮力矩 [N*m]
#define WHEEL_DIFF_KD       1.0f    // 差速阻尼 [N*m/(m/s)]
#define WHEEL_DIFF_LIMIT_NM 3.0f    // 差速轮力矩 [N*m]

// 横滚轴力 [N]、防劈叉虚拟髋力矩 [N*m]
#define ROLL_KP             30.0f
#define ROLL_KD             10.0f
#define ROLL_MAX_OUT        5.0f
#define ANTI_SPLIT_KP       15.0f   // N*m/rad
#define ANTI_SPLIT_KD       1.0f    // N*m/(rad/s)
#define ANTI_SPLIT_MAX      5.0f    // N*m

typedef struct {
    float x;       // 目标位移 [m]
    float v;       // 目标速度 [m/s]
    float yaw;     // 目标航向 [rad]
    float w;       // 目标偏航角速度 [rad/s]
    float dLt;     // 双腿目标伸缩速度 [mm/s]
} motion_ctrl_t;
static motion_ctrl_t motion_ctrl;

// 本文件内部控制函数
static void GetMotionCtrl(const RC_ctrl_t *rc_p, ChassisMode_e mode, float dt);
static void checkLegEnable(unsigned first, const DM_state *a, const DM_state *b, uint32_t retry[2]);
static int leg_safety_ok(const DM_Motor *m0, const DM_Motor *m1, const vmc_t *vmc);
static uint8_t controlReady(const RobotFSM_t *fsm);
static float Roll_Loop(float roll_set, float roll, float roll_gyro);
static float AntiSplit_Loop(float theta_left, float theta_right);

// 遥控器在线标志
extern volatile uint8_t rc_online;
// VMC结构体
extern vmc_t vmc_left_s, vmc_right_s;
// LQR状态空间结构体
balance_t bal_left, bal_right;
volatile uint8_t leg_ctrl_ok;
// 运动学调试
FKResult l,r;

/**
 * @brief 左侧 LQR、VMC 与双轮电机输出
 * @param fb0 第一关节反馈快照
 * @param fb1 第二关节反馈快照
 * @param ins 姿态快照
 * @param dt  控制周期 [s]
 * @return 无
 */
static void calcLeftControl(const DM_state *fb0, const DM_state *fb1, const INS_t *ins, float dt)
{
    const RobotFSM_t fsm = RobotFSM_GetState();
    leg_ctrl_ok = controlReady(&fsm);
	const RC_ctrl_t* rc_p = get_remote_control_point();
	if (!leg_ctrl_ok)
	{
		SlipDetect_ResetOrigin();
		motion_ctrl.x = 0.0f;
		motion_ctrl.v = 0.0f;
		motion_ctrl.yaw = ins->YawTotalAngle;
		motion_ctrl.w = 0.0f;
		motion_ctrl.dLt = 0.0f;
	}
	else
	{
		GetMotionCtrl(rc_p, fsm.chassisMode, dt);
	}

    float phi = LQR_PITCH_SIGN * ins->Pitch;
    float dphi = LQR_PITCH_SIGN * ins->Gyro[PITCH_GYRO_AXIS];
	
    Balance_StateUpdate(&bal_left, vmc_left_s.theta_b, vmc_left_s.dtheta_b, phi, dphi);
	// 接入移动
    if (leg_ctrl_ok) Balance_LQRCalc(&bal_left, vmc_left_s.Lt, slip_motion.x - motion_ctrl.x, slip_motion.v - motion_ctrl.v, phi, dphi);
    else    bal_left.T = bal_left.Tp = 0.0f;

    //横滚与防劈叉
    float roll_f = Roll_Loop(0.0f, ins->Roll, ins->Gyro[1]);
    float anti = AntiSplit_Loop(vmc_left_s.theta_b, vmc_right_s.theta_b);
    anti += ANTI_SPLIT_KD * (vmc_left_s.dtheta_b - vmc_right_s.dtheta_b);
    if (anti >  ANTI_SPLIT_MAX) anti =  ANTI_SPLIT_MAX;
    if (anti < -ANTI_SPLIT_MAX) anti = -ANTI_SPLIT_MAX;

    // 车轮差速阻尼
    float vd = slip_motion.vR - slip_motion.vL; // 左右轮速差[m/s]
    float td = LQR_WHEEL_SIGN * vd * WHEEL_DIFF_KD; // 差速阻尼[N·m]
    if (td >  WHEEL_DIFF_LIMIT_NM) td =  WHEEL_DIFF_LIMIT_NM;
    if (td < -WHEEL_DIFF_LIMIT_NM) td = -WHEEL_DIFF_LIMIT_NM;
	
	// 接入转向
	float ty = YAW_KP * (motion_ctrl.yaw - ins->YawTotalAngle) + YAW_KD * (motion_ctrl.w - ins->Gyro[2]);
	if (ty >  YAW_T_LIMIT) ty =  YAW_T_LIMIT;
	if (ty < -YAW_T_LIMIT) ty = -YAW_T_LIMIT;

    // 右侧 LQR 输出由右任务更新；左右轮打包在一帧 CAN 指令中发送
    float right_T;
    taskENTER_CRITICAL();
    right_T = bal_right.T;
    taskEXIT_CRITICAL();

    float twl = 0.0f, twr = 0.0f;

    // ---- 左腿髋输出 ----
    float ta = 0.0f, tb = 0.0f;
	// 检查电机是否在线，且状态机是否在Working-Normal状态下
    if (leg_ctrl_ok)
    {
        twl = bal_left.T + td + ty;
        twr = right_T    - td - ty;

        // 左腿横滚取正, 防劈叉取负
        vmc_left_s.F_roll 	=  roll_f;
        vmc_left_s.Tp  		=  bal_left.Tp - anti;

        // VMC 将腿轴力和虚拟髋力矩映射为关节力矩
        VMC_ForceCalc(&vmc_left_s, fb0->processed_pos, fb1->processed_pos, phi, motion_ctrl.dLt);
        ta = vmc_left_s.fk_s.tau_a; // 关节力矩 [N*m]
        tb = vmc_left_s.fk_s.tau_b;
    }
    else
    {
        VMC_Reset(&vmc_left_s);
		// 电机正常，但是
        if (rc_online && fsm.robotState == RobotState_e_Working && fsm.workState == WorkState_e_Recovery)
        {
            // TODO(自救左侧): 检查自救所需反馈，填写左髋和双轮命令 [N*m]。
            // Recovery_Left(fb0, fb1, ins, dt, &ta, &tb, &twl, &twr);
        }
    }

    Set_LeftOneTorqueMIT(&hfdcan1, &DM8009_Ctrl[0], ta);
    DM_SendCmd(&hfdcan1, &DM8009_Ctrl[0]);
    Set_LeftTwoTorqueMIT(&hfdcan1, &DM8009_Ctrl[1], tb);
    DM_SendCmd(&hfdcan1, &DM8009_Ctrl[1]);

    // ---- 轮毂输出 ----
    if (twl >  WHEEL_CTRL_T_LIMIT_NM) twl =  WHEEL_CTRL_T_LIMIT_NM;
    if (twl < -WHEEL_CTRL_T_LIMIT_NM) twl = -WHEEL_CTRL_T_LIMIT_NM;
    if (twr >  WHEEL_CTRL_T_LIMIT_NM) twr =  WHEEL_CTRL_T_LIMIT_NM;
    if (twr < -WHEEL_CTRL_T_LIMIT_NM) twr = -WHEEL_CTRL_T_LIMIT_NM;
    WheelCurrent_Send(&hfdcan2, twl / WHEEL_TORQUE_PER_AMP, twr / WHEEL_TORQUE_PER_AMP);

}

/**
 * @brief  左腿 1 ms 周期任务: 本腿 LQR、VMC 与双轮输出
 * @param  argument  未使用的 RTOS 任务参数
 * @return 无, 任务持续循环
 *
 * x/v 由 slip_detect 提供，右轮的 LQR 力矩由右任务计算；
 * 本任务负责左髋与左右轮毂的指令下发。
 */
void LLeg_task(void *argument)
{
    osDelay(2000);

    DM_8009Motor_Init(&DM8009_Ctrl[0], LeftFrontCAN_ID);
    DM_CtrlStop(&DM8009_Ctrl[0]);
    DM_8009Motor_Init(&DM8009_Ctrl[1], LeftBehindCAN_ID);
    DM_CtrlStop(&DM8009_Ctrl[1]);
    DM_Enable(&hfdcan1, &DM8009_Ctrl[0]);
    DM_Enable(&hfdcan1, &DM8009_Ctrl[1]);
    osDelay(2);
    VMC_init(&vmc_left_s);

    uint32_t next_wake = osKernelGetTickCount();
    uint32_t period = osKernelGetTickFreq() / 1000U;
    if (period == 0U) period = 1U;
    uint32_t dwt_last = 0;
    (void)DWT_GetDeltaT(&dwt_last);
    uint32_t last_enable_retry_tick[2] = {HAL_GetTick(), HAL_GetTick()};

    while (1)
    {
        float dt = DWT_GetDeltaT(&dwt_last);
        if (dt <= 0.0f || dt >= 0.01f) dt = 0.001f;

        DM_state fb0, fb1;
        INS_t ins;
        taskENTER_CRITICAL();
        fb0 = DM8009_Ctrl[0].fb;
        fb1 = DM8009_Ctrl[1].fb;
        ins = INS;
        taskEXIT_CRITICAL();

		// 检查并补发使能
        checkLegEnable(0, &fb0, &fb1, last_enable_retry_tick);

        // 左腿正解，并通过雅各比计算末端速度
        VMC_StateUpdateWithVelocity(&vmc_left_s, fb0.processed_pos, fb1.processed_pos, fb0.velocity, fb1.velocity, dt);

        calcLeftControl(&fb0, &fb1, &ins, dt);
        //VOFA_TelemetryTick(&ins);
		
		l = fivebar_fk(fb0.processed_pos , fb1.processed_pos);
		

        // 维持任务周期
        next_wake += period;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + period;
        osDelayUntil(next_wake);
    }
}

/**
 * @brief 右侧 LQR、VMC 与髋电机输出
 * @param fb0 第一关节反馈快照
 * @param fb1 第二关节反馈快照
 * @param ins 姿态快照
 * @return 无
 */
static void calcRightControl(const DM_state *fb0, const DM_state *fb1, const INS_t *ins)
{
    const RobotFSM_t fsm = RobotFSM_GetState();
    const uint8_t normal_ok = leg_ctrl_ok && rc_online
        && fsm.robotState == RobotState_e_Working && fsm.workState == WorkState_e_Normal;
    float phi = LQR_PITCH_SIGN * ins->Pitch;
    float dphi = LQR_PITCH_SIGN * ins->Gyro[PITCH_GYRO_AXIS];
	
    balance_t next = {0};
    Balance_StateUpdate(&next, vmc_right_s.theta_b, vmc_right_s.dtheta_b, phi, dphi);
    if (normal_ok) Balance_LQRCalc(&next, vmc_right_s.Lt, slip_motion.x - motion_ctrl.x, slip_motion.v - motion_ctrl.v, phi, dphi);

    // 右轮力矩由左任务打包发送，本任务一次发布完整的右腿 LQR 输出
    taskENTER_CRITICAL();
    bal_right = next;
    taskEXIT_CRITICAL();

    // 横滚与防劈叉：右腿分别取反和取正
    float roll_f = Roll_Loop(0.0f, ins->Roll, ins->Gyro[1]);
    float anti = AntiSplit_Loop(vmc_left_s.theta_b, vmc_right_s.theta_b);
    anti += ANTI_SPLIT_KD * (vmc_left_s.dtheta_b - vmc_right_s.dtheta_b);
    if (anti >  ANTI_SPLIT_MAX) anti =  ANTI_SPLIT_MAX;
    if (anti < -ANTI_SPLIT_MAX) anti = -ANTI_SPLIT_MAX;

    // ---- 右腿髋输出 ----
    float ta = 0.0f, tb = 0.0f;
    if (normal_ok)
    {
        vmc_right_s.F_roll = -roll_f;
        vmc_right_s.Tp  =  next.Tp + anti;

        // 力链: 0.001*J^T F -> 关节力矩 [N*m], 右侧电机取反
        VMC_ForceCalc(&vmc_right_s, -fb0->processed_pos, -fb1->processed_pos, phi, motion_ctrl.dLt);
        ta = -vmc_right_s.fk_s.tau_a; // 右侧电机符号反向, 力矩仍为 N*m
        tb = -vmc_right_s.fk_s.tau_b;
    }
    else
    {
        VMC_Reset(&vmc_right_s);
        if (rc_online && fsm.robotState == RobotState_e_Working && fsm.workState == WorkState_e_Recovery)
        {
            // TODO(自救右侧): 检查自救所需反馈，填写右髋电机符号下的命令 [N*m]。
            // Recovery_Right(fb0, fb1, ins, &ta, &tb);
        }
    }

    Set_RightOneTorqueMIT(&hfdcan1, &DM8009_Ctrl[2], ta);
    DM_SendCmd(&hfdcan1, &DM8009_Ctrl[2]);
    Set_RightTwoTorqueMIT(&hfdcan1, &DM8009_Ctrl[3], tb);
    DM_SendCmd(&hfdcan1, &DM8009_Ctrl[3]);

}

/**
 * @brief  右腿 1 ms 周期任务: 本腿 LQR、VMC 与髋电机输出
 * @param  argument  未使用的 RTOS 任务参数
 * @return 无, 任务持续循环
 *
 * 从 slip_detect 读取整车 x/v，按本腿腿角与腿长计算 LQR；
 * 右轮力矩供左任务打包发送，髋电机由本任务直接发送。
 */
void RLeg_task(void *argument)
{
    osDelay(2000);

    DM_8009Motor_Init(&DM8009_Ctrl[2], RightFrontCAN_ID);
    DM_CtrlStop(&DM8009_Ctrl[2]);
    DM_8009Motor_Init(&DM8009_Ctrl[3], RightBehindCAN_ID);
    DM_CtrlStop(&DM8009_Ctrl[3]);
    DM_Enable(&hfdcan1, &DM8009_Ctrl[2]);
    DM_Enable(&hfdcan1, &DM8009_Ctrl[3]);
    osDelay(2);
    VMC_init(&vmc_right_s);

    uint32_t next_wake = osKernelGetTickCount();
    uint32_t period = osKernelGetTickFreq() / 1000U;
    if (period == 0U) period = 1U;
    uint32_t dwt_last = 0;
    (void)DWT_GetDeltaT(&dwt_last);
    uint32_t last_enable_retry_tick[2] = {HAL_GetTick(), HAL_GetTick()};

    while (1)
    {
        float dt = DWT_GetDeltaT(&dwt_last);
        if (dt <= 0.0f || dt >= 0.01f) dt = 0.001f;

        DM_state fb0, fb1;
        INS_t ins;
        taskENTER_CRITICAL();
        fb0 = DM8009_Ctrl[2].fb;
        fb1 = DM8009_Ctrl[3].fb;
        ins = INS;
        taskEXIT_CRITICAL();

        checkLegEnable(2, &fb0, &fb1, last_enable_retry_tick);

        // 右腿正解 (镜像: 进运动学前取反)
        VMC_StateUpdateWithVelocity(&vmc_right_s, -fb0.processed_pos, -fb1.processed_pos, -fb0.velocity, -fb1.velocity, dt);
        calcRightControl(&fb0, &fb1, &ins);
		
		r = fivebar_fk(-fb0.processed_pos, -fb1.processed_pos);

        // 维持任务周期
        next_wake += period;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + period;
        osDelayUntil(next_wake);
    }
}

// 摇杆控制共同腿长，靠近端点提前减速，回中后减速停住
static void UpdateLegLength(float ch, float dt)
{
    float Lt_set = vmc_left_s.Lt_set;
    if (fabsf(ch) <= RC_DEADZONE) ch = 0.0f;
    float stick = fmaxf(-1.0f, fminf(1.0f, ch / 660.0f));
    float v_ref = LEG_LT_RATE * stick;

    // 剩余距离要容纳本周期位移和后续刹车距离
    float remaining = v_ref >= 0.0f ? LEG_LT_MAX - Lt_set : Lt_set - LEG_LT_MIN;
    float step = LEG_LT_ACCEL * dt;
    float v_end = sqrtf(2.0f * LEG_LT_ACCEL * fmaxf(0.0f, remaining) + step * step) - step;
    v_ref = fmaxf(-v_end, fminf(v_end, v_ref));

    float dv = v_ref - motion_ctrl.dLt;
    float dLt = motion_ctrl.dLt + fmaxf(-step, fminf(step, dv));
    float next = Lt_set + dLt * dt;
    next = fmaxf(LEG_LT_MIN, fminf(LEG_LT_MAX, next));
    if ((next == LEG_LT_MIN && dLt < 0.0f) || (next == LEG_LT_MAX && dLt > 0.0f)) dLt = 0.0f;

    taskENTER_CRITICAL();
    motion_ctrl.dLt = dLt;
    vmc_left_s.Lt_set  = next;
    vmc_right_s.Lt_set = next;
    taskEXIT_CRITICAL();
}

// 摇杆生成平移、转向和伸缩目标
static void GetMotionCtrl(const RC_ctrl_t *rc_p, ChassisMode_e mode, float dt)
{
    float ch_v = (float)rc_p->rc.ch[3];
    float ch_w = -(float)rc_p->rc.ch[2];
    if (fabsf(ch_v) < RC_DEADZONE) ch_v = 0.0f;
    if (fabsf(ch_w) < RC_DEADZONE) ch_w = 0.0f;

    float v_ref = MOVE_V_MAX * ch_v / 660.0f;
    float w_ref = TURN_W_MAX * ch_w / 660.0f;
    switch (mode)
    {
        case ChassisMode_e_GimbalCar:
            // TODO(跟随云台): 由云台相对角换算平移与航向目标。
            // GimbalCar_Ref(&v_ref, &w_ref);
            break;

        case ChassisMode_e_Spinner:
            // TODO(小陀螺): 给出旋转目标并换算转动时的平移目标。
            // Spinner_Ref(&v_ref, &w_ref);
            break;
    }
    // 各模式给出的目标统一限速，再做加减速。
    v_ref = fmaxf(-MOVE_V_MAX, fminf(MOVE_V_MAX, v_ref));
    w_ref = fmaxf(-TURN_W_MAX, fminf(TURN_W_MAX, w_ref));
    float dv = v_ref - motion_ctrl.v;
    float dw = w_ref - motion_ctrl.w;
    dv = fmaxf(-MOVE_A_MAX * dt, fminf(MOVE_A_MAX * dt, dv));
    dw = fmaxf(-TURN_A_MAX * dt, fminf(TURN_A_MAX * dt, dw));
    motion_ctrl.v += dv;
    motion_ctrl.w += dw;
    motion_ctrl.x += motion_ctrl.v * dt;
    motion_ctrl.yaw += motion_ctrl.w * dt;
    UpdateLegLength((float)rc_p->rc.ch[1], dt);
}

//未使能且无故障时，每 20 ms 补发使能；不自动清除故障
static void checkLegEnable(unsigned first, const DM_state *a, const DM_state *b, uint32_t retry[2])
{
    uint32_t now = HAL_GetTick();
    if (!a->enabled && !a->fault && now - retry[0] >= 20U)
    {
        retry[0] = now;
        DM_Enable(&hfdcan1, &DM8009_Ctrl[first]);
    }
    if (!b->enabled && !b->fault && now - retry[1] >= 20U)
    {
        retry[1] = now;
        DM_Enable(&hfdcan1, &DM8009_Ctrl[first + 1]);
    }
}

//电机在线/使能/无故障/反馈/腿正解与雅可比有效
static int leg_safety_ok(const DM_Motor *m0, const DM_Motor *m1, const vmc_t *vmc)
{
    uint32_t now = HAL_GetTick();
    return m0->online && m1->online && m0->fb.enabled && m1->fb.enabled
        && !m0->fb.fault && !m1->fb.fault
        && (int32_t)(now - m0->last_fb_tick) <= DM_COMM_TIMEOUT_MS
        && (int32_t)(now - m1->last_fb_tick) <= DM_COMM_TIMEOUT_MS
        && vmc->fk_s.fk.status == FK_OK && vmc->fk_s.jac_ok;
}

// 左任务判定一次双腿控制条件，右任务沿用同一总闸
static uint8_t controlReady(const RobotFSM_t *fsm)
{
    return rc_online && fsm->robotState == RobotState_e_Working && fsm->workState == WorkState_e_Normal
        && leg_safety_ok(&DM8009_Ctrl[0], &DM8009_Ctrl[1], &vmc_left_s)
        && leg_safety_ok(&DM8009_Ctrl[2], &DM8009_Ctrl[3], &vmc_right_s);
}

/**
 * @brief  横滚 PD 环: 由横滚角与角速度计算左右腿力差
 * @param  roll_set   目标横滚角[rad]
 * @param  roll       当前横滚角[rad]
 * @param  roll_gyro  横滚角速度[rad/s]
 * @return 横滚力差[N], 已限幅
 */
static float Roll_Loop(float roll_set, float roll, float roll_gyro)
{
    float out = ROLL_KP * (roll_set - roll) - ROLL_KD * roll_gyro;
    if (out >  ROLL_MAX_OUT) out =  ROLL_MAX_OUT;
    if (out < -ROLL_MAX_OUT) out = -ROLL_MAX_OUT;
    return out;
}

/**
 * @brief  防劈叉 P 环: 由左右腿相对机身角差计算修正力矩
 * @param  theta_left   左腿相对机身角[rad]
 * @param  theta_right  右腿相对机身角[rad]
 * @return 修正力矩[N*m], 已限幅
 */
static float AntiSplit_Loop(float theta_left, float theta_right)
{
    float out = ANTI_SPLIT_KP * (theta_left - theta_right);
    if (out >  ANTI_SPLIT_MAX) out =  ANTI_SPLIT_MAX;
    if (out < -ANTI_SPLIT_MAX) out = -ANTI_SPLIT_MAX;
    return out;
}
