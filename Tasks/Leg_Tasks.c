/**
*@file Leg_Tasks.c
*@brief 左右腿控制任务与电机输出 (双任务)
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/10
*
*左右任务按本腿角度和腿长各算一次 LQR，共用 slip_detect 的整车 x/v。
*左右轮力矩仍由左任务统一发送；横滚和防劈叉各任务按同一反馈计算。
*遥控离线或非 CommonCar 模式时总闸断开, 全部零扭矩。
**/
#include "Leg_Tasks.h"
// 速度限幅
#define MOVE_V_MAX          0.15f   // m/s
#define MOVE_A_MAX          0.30f   // m/s^2
#define TURN_W_MAX          0.35f   // rad/s
#define TURN_A_MAX          0.80f   // rad/s^2
// 转向参数
#define YAW_KP              0.40f   // N*m/rad，初次试验值
#define YAW_KD              0.30f   // N*m/(rad/s)
#define YAW_T_LIMIT         3.00f   // N*m，转向占用的单侧轮力矩

typedef struct {
    float x;       // 目标位移 [m]
    float v;       // 目标速度 [m/s]
    float yaw;     // 目标航向 [rad]
    float w;       // 目标偏航角速度 [rad/s]
} motion_ctrl_t;

static motion_ctrl_t motion_ctrl;

// 遥控器在线标志
extern volatile uint8_t rc_online;
// VMC结构体
extern vmc_t vmc_left_s, vmc_right_s;
// LQR状态空间结构体
balance_t bal_left, bal_right;
volatile uint8_t leg_ctrl_ok;
// 运动学调试
FKResult l;

/**
 * @brief 左侧 LQR、VMC 与双轮电机输出
 * @param fb0 第一关节反馈快照
 * @param fb1 第二关节反馈快照
 * @param ins 姿态快照
 * @return 无
 */
static void calcLeftControl(const DM_state *fb0, const DM_state *fb1, const INS_t *ins, float dt)
{
    leg_ctrl_ok = controlReady();
	const RC_ctrl_t* rc_p = get_remote_control_point();
	if (!leg_ctrl_ok)
	{
		SlipDetect_ResetOrigin();
		motion_ctrl.x = 0.0f;
		motion_ctrl.v = 0.0f;
		motion_ctrl.yaw = ins->YawTotalAngle;
		motion_ctrl.w = 0.0f;
	}
	else
	{
		GetMotionCtrl(get_remote_control_point(), dt);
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

	float twl = bal_left.T + td + ty;
	float twr = right_T    - td - ty;
    if (twl >  LQR_T_LIMIT_NM) twl =  LQR_T_LIMIT_NM;
    if (twl < -LQR_T_LIMIT_NM) twl = -LQR_T_LIMIT_NM;
    if (twr >  LQR_T_LIMIT_NM) twr =  LQR_T_LIMIT_NM;
    if (twr < -LQR_T_LIMIT_NM) twr = -LQR_T_LIMIT_NM;

    // ---- 左腿髋输出 ----
    float ta = 0.0f, tb = 0.0f;
    if (leg_ctrl_ok)
    {
        // 左腿横滚取正, 防劈叉取负
        vmc_left_s.F_roll 	=  roll_f;
        vmc_left_s.Tp  		=  bal_left.Tp - anti;

		// vmc计算髋部输出				//注：可以检查输出是以极坐标还是直角坐标形式
        VMC_ForceCalc(&vmc_left_s, fb0->processed_pos, fb1->processed_pos, phi);
        ta = vmc_left_s.fk_s.tau_a / 1000.0f;   // N·mm -> N·m
        tb = vmc_left_s.fk_s.tau_b / 1000.0f;
    }
    else
    {
        // 保护
        VMC_Reset(&vmc_left_s);
    }

    if (ta >  TORQUE_LIMIT) ta =  TORQUE_LIMIT;
    if (ta < -TORQUE_LIMIT) ta = -TORQUE_LIMIT;
    if (tb >  TORQUE_LIMIT) tb =  TORQUE_LIMIT;
    if (tb < -TORQUE_LIMIT) tb = -TORQUE_LIMIT;
    Set_LeftOneTorqueMIT(&hfdcan1, &DM8009_Ctrl[0], ta);
    DM_SendCmd(&hfdcan1, &DM8009_Ctrl[0]);
    Set_LeftTwoTorqueMIT(&hfdcan1, &DM8009_Ctrl[1], tb);
    DM_SendCmd(&hfdcan1, &DM8009_Ctrl[1]);

    // ---- 轮毂输出 ----
    if (leg_ctrl_ok) WheelTorque_Send(&hfdcan2, twl, twr);
    else    WheelTorque_Send(&hfdcan2, 0.0f, 0.0f);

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
		
		//WheelTorque_Send(&hfdcan2, 5.0f, 5.0f);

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
    float phi = LQR_PITCH_SIGN * ins->Pitch;
    float dphi = LQR_PITCH_SIGN * ins->Gyro[PITCH_GYRO_AXIS];
	
    balance_t next = {0};
    Balance_StateUpdate(&next, vmc_right_s.theta_b, vmc_right_s.dtheta_b, phi, dphi);
    if (leg_ctrl_ok) Balance_LQRCalc(&next, vmc_right_s.Lt, slip_motion.x - motion_ctrl.x, slip_motion.v - motion_ctrl.v, phi, dphi);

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
    if (leg_ctrl_ok)
    {
        vmc_right_s.F_roll = -roll_f;
        vmc_right_s.Tp  =  next.Tp + anti;

        // 力链: J^T F -> 关节力矩[N·mm] (出运动学后取反)
        VMC_ForceCalc(&vmc_right_s, -fb0->processed_pos, -fb1->processed_pos, phi);
        ta = -vmc_right_s.fk_s.tau_a / 1000.0f;
        tb = -vmc_right_s.fk_s.tau_b / 1000.0f;
    }
    else
    {
        // 保护
        VMC_Reset(&vmc_right_s);
    }

    if (ta >  TORQUE_LIMIT) ta =  TORQUE_LIMIT;
    if (ta < -TORQUE_LIMIT) ta = -TORQUE_LIMIT;
    if (tb >  TORQUE_LIMIT) tb =  TORQUE_LIMIT;
    if (tb < -TORQUE_LIMIT) tb = -TORQUE_LIMIT;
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

        // 维持任务周期
        next_wake += period;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + period;
        osDelayUntil(next_wake);
    }
}

// 获取移动操作指令
void GetMotionCtrl(const RC_ctrl_t* rc_p, float dt)
{
	motion_ctrl.v = 0.15 * rc_p->rc.ch[3] / 660.0f;
	motion_ctrl.w = 0.35 * rc_p->rc.ch[2] / 660.0f;
	
	motion_ctrl.x 	+= motion_ctrl.v * dt;
	motion_ctrl.yaw += motion_ctrl.w * dt;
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
static uint8_t controlReady(void)
{
    int ready = leg_safety_ok(&DM8009_Ctrl[0], &DM8009_Ctrl[1], &vmc_left_s)
             && leg_safety_ok(&DM8009_Ctrl[2], &DM8009_Ctrl[3], &vmc_right_s);
    return (uint8_t)(ready && rc_online
        && *getRobotPresentMode() == RobotState_e_CommonCar);
}

/**
 * @brief  横滚 PD 环: 由横滚角与角速度计算左右腿力差
 * @param  roll_set   目标横滚角[rad]
 * @param  roll       当前横滚角[rad]
 * @param  roll_gyro  横滚角速度[rad/s]
 * @return 横滚力差[N], 已限幅
 */
float Roll_Loop(float roll_set, float roll, float roll_gyro)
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
 * @return 修正力矩[N·mm], 已限幅
 */
float AntiSplit_Loop(float theta_left, float theta_right)
{
    float out = ANTI_SPLIT_KP * (theta_left - theta_right);
    if (out >  ANTI_SPLIT_MAX) out =  ANTI_SPLIT_MAX;
    if (out < -ANTI_SPLIT_MAX) out = -ANTI_SPLIT_MAX;
    return out;
}
