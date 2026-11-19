/**
*@file Leg_Tasks.c
*@brief 左右腿控制任务与电机输出 (双任务)
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/10/10
*
*共享量由左腿任务集中计算 (参考达妙 DM-balance: 补偿量集中一侧计算):
*整车 x/v、平均腿角、对称 LQR、横滚力差、防劈叉力矩与控制总闸都在左腿算好
*写入 bal_sh, 右腿任务只算本腿正解、发布本腿角度并取用共享量下发。
*遥控离线或非 CommonCar 模式时总闸断开, 全部零扭矩。
**/
#include "Leg_Tasks.h"
#include "VMC.h"
#include "3508_CtrlApplications.h"
#include "balance.h"
#include "INS_task.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "dwt.h"
#include "RobotState.h"
#include "VOFA_Telemetry.h"

extern volatile uint8_t rc_online;
void RC_OnlineCheck(void);

extern vmc_t vmc_left_s, vmc_right_s;
balance_t bal_left, bal_right;
balance_shared_t bal_sh;
FKResult l;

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

// Total-gate condition bits; a zero bit identifies a failed prerequisite.
static uint16_t collectGateMask(void)
{
    uint16_t mask = 0U;
    uint32_t now = HAL_GetTick();
    for (uint32_t i = 0U; i < 4U; ++i) {
        const DM_Motor *m = &DM8009_Ctrl[i];
        if (m->online && m->fb.enabled && !m->fb.fault
            && (int32_t)(now - m->last_fb_tick) <= DM_COMM_TIMEOUT_MS)
            mask |= (uint16_t)(1U << i);
    }
    if (vmc_left_s.fk_s.fk.status == FK_OK) mask |= 1U << 4;
    if (vmc_right_s.fk_s.fk.status == FK_OK) mask |= 1U << 5;
    if (vmc_left_s.fk_s.jac_ok) mask |= 1U << 6;
    if (vmc_right_s.fk_s.jac_ok) mask |= 1U << 7;
    if (rc_online) mask |= 1U << 8;
    if (*getRobotPresentMode() == RobotState_e_CommonCar) mask |= 1U << 9;
    return mask;
}

typedef struct {
    float start_L, start_R;
    float progress;
    uint8_t active;
} rise_profile_t;

static rise_profile_t rise;

/**
 * @brief  起身时同步生成两侧腿长目标，落后一侧会暂停共同进度
 * @param  enabled  双腿控制总闸状态
 * @param  dt       左腿控制周期 [s]
 * @return 无
 */
static void updateRiseTarget(uint8_t enabled, float dt)
{
    if (!enabled) {
        rise.active = 0U;
        rise.progress = 0.0f;
        vmc_left_s.Lt_set = VMC_STAND_LT_MM;
        vmc_right_s.Lt_set = VMC_STAND_LT_MM;
        return;
    }
    if (!rise.active) {
        rise.active = 1U;
        rise.progress = 0.0f;
        rise.start_L = vmc_left_s.Lt;
        rise.start_R = vmc_right_s.Lt;
        vmc_left_s.Lt_set = rise.start_L;
        vmc_right_s.Lt_set = rise.start_R;
        return;
    }

    if (fabsf(vmc_left_s.Lt_set - vmc_left_s.Lt) <= VMC_RISE_MAX_ERR_MM
        && fabsf(vmc_right_s.Lt_set - vmc_right_s.Lt) <= VMC_RISE_MAX_ERR_MM
        && rise.progress < 1.0f) {
        rise.progress += dt / VMC_RISE_TIME_S;
        if (rise.progress > 1.0f) rise.progress = 1.0f;
    }
    float s = rise.progress;
    float blend = s * s * (3.0f - 2.0f * s);
    vmc_left_s.Lt_set = rise.start_L + (VMC_STAND_LT_MM - rise.start_L) * blend;
    vmc_right_s.Lt_set = rise.start_R + (VMC_STAND_LT_MM - rise.start_R) * blend;
}

/**
 * @brief 更新双腿动力学状态与共享平均值，仅左任务调用
 * @param ins 同一周期的机体姿态快照
 * @param dt 积分周期 [s]
 * @param thR_out 右腿机体系角快照 [rad]，供防劈叉复用
 * @param dthR_out 同一快照的角速度 [rad/s]
 * @return 无
 */
static void updateBalanceState(const INS_t *ins, float dt)
{
    // 整车共享 x/v (临界区: 右腿任务并发读 bal_sh)
    taskENTER_CRITICAL();
    Balance_SharedUpdate(&bal_sh, motor_measure_L.speed_rpm, motor_measure_R.speed_rpm, dt);
    taskEXIT_CRITICAL();

    // 起立完成: 双腿腿长首次同时接近目标时, 一次性清零位移积分原点
    //沿用原来的到位清零策略，此处只封装调用
    static uint8_t rise_done = 0;
    if (!bal_sh.ctrl_ok) rise_done = 0;
    if (rise_done == 0 && rise.active && rise.progress >= 1.0f
        && fabsf(vmc_left_s.Lt  - VMC_STAND_LT_MM) < 5.0f
        && fabsf(vmc_right_s.Lt - VMC_STAND_LT_MM) < 5.0f)
    {
        rise_done = 1;
        bal_sh.x = 0.0f;
    }

    float phi = LQR_PITCH_SIGN * ins->Pitch;
    float dphi = LQR_PITCH_SIGN * ins->Gyro[PITCH_GYRO_AXIS];
    Balance_StateUpdate(&bal_left, &bal_sh, vmc_left_s.theta_b, vmc_left_s.dtheta_b, phi, dphi);
    Balance_StateUpdate(&bal_right, &bal_sh, vmc_right_s.theta_b, vmc_right_s.dtheta_b, phi, dphi);
    Balance_MeanUpdate(&bal_sh, &bal_left, &bal_right);
}

/**
 * @brief 左侧控制计算与输出，共享量在此统一更新
 * @param fb0 第一关节反馈快照
 * @param fb1 第二关节反馈快照
 * @param ins 姿态快照
 * @param dt 控制周期 [s]
 * @return 无
 */
static void calcLeftControl(const DM_state *fb0, const DM_state *fb1, const INS_t *ins, float dt)
{
    updateBalanceState(ins, dt); 				//双腿状态及共享平均
    Balance_LQRCalc(&bal_left, &bal_sh, 0.5f * (vmc_left_s.Lt + vmc_right_s.Lt));      	//对称 LQR 只算一次

    //横滚与防劈叉
    float roll_f = Roll_Loop(0.0f, ins->Roll, ins->Gyro[1]);
    float anti = AntiSplit_Loop(vmc_left_s.theta_b, vmc_right_s.theta_b);
    anti += ANTI_SPLIT_KD * (vmc_left_s.dtheta_b - vmc_right_s.dtheta_b);
    if (anti >  ANTI_SPLIT_MAX) anti =  ANTI_SPLIT_MAX;
    if (anti < -ANTI_SPLIT_MAX) anti = -ANTI_SPLIT_MAX;

    // 车轮力矩: 公共 LQR ± 差速阻尼
    float vd = bal_sh.vR - bal_sh.vL;     // 左右轮速差[m/s]
    float td = LQR_WHEEL_SIGN * vd * WHEEL_DIFF_KD; // 差速阻尼[N·m]
    if (td >  WHEEL_DIFF_LIMIT_NM) td =  WHEEL_DIFF_LIMIT_NM;
    if (td < -WHEEL_DIFF_LIMIT_NM) td = -WHEEL_DIFF_LIMIT_NM;
    float twl = bal_left.T  + td;
    float twr = bal_left.T  - td;
    if (twl >  LQR_T_LIMIT_NM) twl =  LQR_T_LIMIT_NM;
    if (twl < -LQR_T_LIMIT_NM) twl = -LQR_T_LIMIT_NM;
    if (twr >  LQR_T_LIMIT_NM) twr =  LQR_T_LIMIT_NM;
    if (twr < -LQR_T_LIMIT_NM) twr = -LQR_T_LIMIT_NM;

    // 控制总闸: 4 电机安全 + 两腿 FK/Jac + 遥控在线 + CommonCar 模式 (全车唯一判定点)
    int ready = leg_safety_ok(&DM8009_Ctrl[0], &DM8009_Ctrl[1], &vmc_left_s) && leg_safety_ok(&DM8009_Ctrl[2], &DM8009_Ctrl[3], &vmc_right_s);
    int ok = ready && rc_online && *getRobotPresentMode() == RobotState_e_CommonCar;
    uint16_t gate_mask = collectGateMask();
    updateRiseTarget((uint8_t)ok, dt);
    static uint8_t previous_ok = 0U;
    uint8_t dropped_now = previous_ok && !ok;
    previous_ok = (uint8_t)ok;

    // 提交共享输出组 (临界区一致快照: 右腿要么全旧要么全新)
    taskENTER_CRITICAL();
    bal_sh.Tp = bal_left.Tp;
    bal_sh.F_roll      = roll_f;
    bal_sh.Tp_anti      = anti;
    bal_sh.gate_mask     = gate_mask;
    if (dropped_now) bal_sh.gate_drop_mask = gate_mask;
    bal_sh.ctrl_ok       = (uint8_t)ok;
    taskEXIT_CRITICAL();

    // ---- 左腿髋输出 ----
    float ta = 0.0f, tb = 0.0f;
    if (ok)
    {
        // 左腿: 共享横滚取正, 防劈叉取负
        vmc_left_s.F_roll =  roll_f;
        vmc_left_s.Tp  =  bal_left.Tp - anti;

        // 力链: J^T F -> 关节力矩[N·mm]
        VMC_ForceCalc(&vmc_left_s, fb0->processed_pos, fb1->processed_pos, bal_left.phi);
        ta = vmc_left_s.fk_s.tau_a / 1000.0f;   // N·mm -> N·m
        tb = vmc_left_s.fk_s.tau_b / 1000.0f;
    }
    else
    {
        // 保护: 复位 + 零扭矩, 防止保持最后一帧力矩
        Balance_Reset(&bal_left);
        vmc_left_s.Tp = 0.0f;
        vmc_left_s.F_out = vmc_left_s.Tp_out = 0.0f;
        vmc_left_s.axis_force_limited = vmc_left_s.hip_moment_limited = 0U;
        vmc_left_s.fk_s.tau_a = vmc_left_s.fk_s.tau_b = 0.0f;
        vmc_left_s.first_flag = 1U;
        bal_sh.x = 0.0f;   // 清零位移积分原点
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
    if (ok) WheelTorque_Send(&hfdcan2, twl, twr);
    else    WheelTorque_Send(&hfdcan2, 0.0f, 0.0f);

}

/**
 * @brief  左腿 1 ms 周期任务: 共享状态计算与左腿/车轮电机输出
 * @param  argument  未使用的 RTOS 任务参数
 * @return 无, 任务持续循环
 *
 * 共享量唯一生产者: 整车 x/v 积分、对称 LQR(平均腿角)、横滚力差、
 * 防劈叉力矩与控制总闸 ctrl_ok 全部在此算好写入 bal_sh, 右腿任务只读;
 * 本任务同时完成左腿髋电机与左右轮毂的指令下发。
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

        // 遥控器掉线检测 (1kHz, 全车唯一调用点)
        RC_OnlineCheck();

        DM_state fb0, fb1;
        INS_t ins;
        taskENTER_CRITICAL();
        fb0 = DM8009_Ctrl[0].fb;
        fb1 = DM8009_Ctrl[1].fb;
        ins = INS;
        taskEXIT_CRITICAL();

        checkLegEnable(0, &fb0, &fb1, last_enable_retry_tick);

        // 左腿正解 + 极坐标状态
        VMC_StateUpdateWithVelocity(&vmc_left_s, fb0.processed_pos, fb1.processed_pos, fb0.velocity, fb1.velocity, dt);

        calcLeftControl(&fb0, &fb1, &ins, dt); //平衡计算与电机输出
        VOFA_TelemetryTick(&ins);
		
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
 * @brief 右侧发布腿角，读取共享输出并执行本腿力映射
 * @param fb0 第一关节反馈快照
 * @param fb1 第二关节反馈快照
 * @return 无
 */
static void calcRightControl(const DM_state *fb0, const DM_state *fb1)
{
    // ---- 髋输出: 取用共享量 (临界区一致快照) ----
    uint8_t ok_snap; float tp_snap, rf_snap, an_snap, phi_snap;
    taskENTER_CRITICAL();
    ok_snap = bal_sh.ctrl_ok;
    tp_snap = bal_sh.Tp;
    rf_snap = bal_sh.F_roll;
    an_snap = bal_sh.Tp_anti;
    phi_snap = bal_right.phi;
    taskEXIT_CRITICAL();

    float ta = 0.0f, tb = 0.0f;
    if (ok_snap)   // 总闸由左腿任务判定
    {
        // 右腿: 共享横滚取负, 防劈叉取正
        vmc_right_s.F_roll = -rf_snap;
        vmc_right_s.Tp  =  tp_snap + an_snap;

        // 力链: J^T F -> 关节力矩[N·mm] (出运动学后取反)
        VMC_ForceCalc(&vmc_right_s, -fb0->processed_pos, -fb1->processed_pos, phi_snap);
        ta = -vmc_right_s.fk_s.tau_a / 1000.0f;
        tb = -vmc_right_s.fk_s.tau_b / 1000.0f;
    }
    else
    {
        // 保护: 复位 + 零扭矩, 防止保持最后一帧力矩
        vmc_right_s.Tp = 0.0f;
        vmc_right_s.F_out = vmc_right_s.Tp_out = 0.0f;
        vmc_right_s.axis_force_limited = vmc_right_s.hip_moment_limited = 0U;
        vmc_right_s.fk_s.tau_a = vmc_right_s.fk_s.tau_b = 0.0f;
        vmc_right_s.first_flag = 1U;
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
 * @brief  右腿 1 ms 周期任务: 只算本腿并下发髋电机指令
 * @param  argument  未使用的 RTOS 任务参数
 * @return 无, 任务持续循环
 *
 * 共享状态纯消费者: 只做本腿反馈快照、本腿正解、向 bal_sh 发布本腿角度,
 * 然后取用左腿任务算好的 Tp/F_roll/Tp_anti 与总闸 ctrl_ok,
 * 完成本腿力矩映射与下发; 不跑 LQR、横滚、防劈叉与遥控检测。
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
        taskENTER_CRITICAL();
        fb0 = DM8009_Ctrl[2].fb;
        fb1 = DM8009_Ctrl[3].fb;
        taskEXIT_CRITICAL();

        checkLegEnable(2, &fb0, &fb1, last_enable_retry_tick);

        // 右腿正解 (镜像: 进运动学前取反)
        VMC_StateUpdateWithVelocity(&vmc_right_s, -fb0.processed_pos, -fb1.processed_pos, -fb0.velocity, -fb1.velocity, dt);
        calcRightControl(&fb0, &fb1); //发布状态并执行共享指令

        // 维持任务周期
        next_wake += period;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + period;
        osDelayUntil(next_wake);
    }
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
