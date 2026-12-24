/**
*@file Leg_Tasks.cpp
*@brief 双腿同周期控制任务
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
*
*双腿分别按本腿角度和长度计算 LQR，共用整车 x/v。
*站立拨杆向上允许平衡，其他档位按无力处理。
**/
#include "Leg_Tasks.hpp"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"

extern "C" {
#include "3508_CtrlApplications.h"
#include "slip_detect.h"
#include "INS_task.h"
#include "VOFA_Telemetry.h"
#include "dwt.h"

// 左右腿 VMC
extern vmc_t vmc_left_s, vmc_right_s;

// 左右腿 LQR
balance_t bal_left, bal_right;

// 正运动学调试
FKResult fk_left, fk_right;
}

//---------------- 整车控制对象 ----------------//

LegControl::LegControl()
    : left_(vmc_left_s, bal_left, 0U, 1.0f),
      right_(vmc_right_s, bal_right, 2U, -1.0f),
      target_(),
      T_left_(0.0f),
      T_right_(0.0f),
      rise_ratio_(0.0f)
{}

// 腿部两个电机数据结构初始化+单腿vmc初始化
void Leg::init(uint8_t can_a, uint8_t can_b)
{
    a_.init(can_a);
    a_.stop();
    b_.init(can_b);
    b_.stop();
    VMC_init(&vmc_);
}
// 单腿双电机使能
void Leg::enable()
{
    a_.enable(&hfdcan1);
    b_.enable(&hfdcan1);
}

// 在整车采样的临界区内读取，正解和力映射共用这组关节角
void Leg::readFeedback()
{
    const DM_state &a = a_.feedback();
    const DM_state &b = b_.feedback();
    qa_  = sign_ * a.processed_pos;
    qb_  = sign_ * b.processed_pos;
    dqa_ = sign_ * a.velocity;
    dqb_ = sign_ * b.velocity;

	ta_fb_ = sign_ * a.torque;
	tb_fb_ = sign_ * b.torque;
}
// vmc更新轮心速度，获得径向速度和角速度
void Leg::updateGeometry(float dt)
{
    VMC_StateUpdateWithVelocity(&vmc_, qa_, qb_, dqa_, dqb_, dt);
}

void Leg::updateBalanceState(const ControlFrame &frame)
{
    Balance_StateUpdate(&bal_, vmc_.alpha, vmc_.dalpha, frame.phi, frame.dphi);
}

void Leg::calcBalance(const ControlFrame &frame, const MotionTarget &target)
{
    Balance_LQRCalc(&bal_, vmc_.Lt, frame.x - target.x, frame.v - target.v, frame.phi, frame.dphi);
}

// 叠加分到本侧的横滚轴力和防劈叉力矩，准备两髋指令
void Leg::calcHip(float F_roll, float Tp_split, float phi, const MotionTarget &target, float rise_weight)
{
    vmc_.Lt_set = target.Lt;
    vmc_.F_roll = F_roll;
    vmc_.Tp = bal_.Tp + Tp_split;
    VMC_ForceCalc(&vmc_, qa_, qb_, phi, target.dLt, REC_FORCE_MAX, rise_weight);
    a_.setTorque(sign_ * vmc_.fk_s.tau_a);
    b_.setTorque(sign_ * vmc_.fk_s.tau_b);
}

void Leg::clearOutput()
{
    bal_.T_drive = bal_.Tp = 0.0f;
    VMC_Reset(&vmc_);
    a_.stop();
    b_.stop();
}

// 平衡时发送本拍计算的关节力矩
void Leg::sendTorque()
{
    a_.send(&hfdcan1);
    b_.send(&hfdcan1);
}

// 无力时优先补发使能，其余电机发送已清零的力矩
void Leg::sendIdle()
{
    if (!a_.retryEnable(&hfdcan1))
    {
        a_.send(&hfdcan1);
    }

    if (!b_.retryEnable(&hfdcan1))
    {
        b_.send(&hfdcan1);
    }
}

//--------------------------------------------------------------

void LegControl::init()
{
    left_.init(LeftFrontCAN_ID, LeftBehindCAN_ID);
    right_.init(RightFrontCAN_ID, RightBehindCAN_ID);

    last_state.power = ROBOT_POWERLESS;
    last_state.mode = ROBOT_RECOVERY;
    last_state.yaw_mode = YAW_DEPART;

    recovery_state_ = RECOVERY_INIT;

    left_.enable();
    right_.enable();
}

// 收集同一拍姿态、里程、遥控和四髋反馈
void LegControl::readFrame(const RC_ctrl_t &rc, ControlFrame &frame)
{
    taskENTER_CRITICAL();
    frame.move   = (float)rc.rc.ch[3];
    frame.turn   = -(float)rc.rc.ch[2];
    frame.length = (float)rc.rc.ch[1];
    frame.phi    = LQR_PITCH_SIGN * INS.Pitch;
    frame.dphi   = LQR_PITCH_SIGN * INS.Gyro[PITCH_GYRO_AXIS];
    frame.roll   = INS.Roll;
    frame.droll  = INS.Gyro[1];
    frame.yaw    = INS.YawTotalAngle;
    frame.dyaw   = INS.Gyro[2];
    frame.x      = slip_motion.x;
    frame.v      = slip_motion.v;
    frame.wheelDiff = slip_motion.vR - slip_motion.vL;
    left_.readFeedback();
    right_.readFeedback();
    taskEXIT_CRITICAL();
}

// 摇杆控制共同腿长，靠近端点提前减速，回中后减速停住
void LegControl::updateLegLength(float ch, float dt)
{
    const float length = target_.Lt;
    if (fabsf(ch) <= RC_DEADZONE) ch = 0.0f;
    float v_ref = LEG_LT_RATE * clampSymmetric(ch / 660.0f, 1.0f);

    // 剩余距离要容纳本周期位移和后续刹车距离
    float remaining = v_ref >= 0.0f ? LEG_LT_MAX - length : length - LEG_LT_MIN;
    if (remaining < 0.0f) remaining = 0.0f;

    float step = LEG_LT_ACCEL * dt;
    float v_end = sqrtf(2.0f * LEG_LT_ACCEL * remaining + step * step) - step;
    v_ref = clampSymmetric(v_ref, v_end);

    float dLt = target_.dLt + clampSymmetric(v_ref - target_.dLt, step);
    float next = length + dLt * dt;
    if (next > LEG_LT_MAX) next = LEG_LT_MAX;
    if (next < LEG_LT_MIN) next = LEG_LT_MIN;

    if ((next == LEG_LT_MIN && dLt < 0.0f) || (next == LEG_LT_MAX && dLt > 0.0f)) dLt = 0.0f;

    target_.Lt = next;
    target_.dLt = dLt;
}
// 摇杆生成平移、转向和伸缩目标
void LegControl::updateMotion(const ControlFrame &frame, float dt)
{
    // 摇杆死区
    const float ch_v = fabsf(frame.move) < RC_DEADZONE ? 0.0f : frame.move;
    const float ch_w = fabsf(frame.turn) < RC_DEADZONE ? 0.0f : frame.turn;

    // 目标速度
    float v_ref = MOVE_V_MAX * ch_v / 660.0f;
    float w_ref = TURN_W_MAX * ch_w / 660.0f;

    v_ref = clampSymmetric(v_ref, MOVE_V_MAX);
    w_ref = clampSymmetric(w_ref, TURN_W_MAX);

    // 限制加速度
    target_.v += clampSymmetric(v_ref - target_.v, MOVE_A_MAX * dt);
    target_.w += clampSymmetric(w_ref - target_.w, TURN_A_MAX * dt);

    // 积分位置与航向
    target_.x += target_.v * dt;
    target_.yaw += target_.w * dt;

    // 更新腿长目标
    updateLegLength(frame.length, dt);
}

// 根据当前目标计算四髋和双轮的力矩
void LegControl::calcBalanceOutputs(const ControlFrame &frame)
{
    left_.calcBalance(frame, target_);
    right_.calcBalance(frame, target_);

    float F_roll = clampSymmetric(-ROLL_KP * frame.roll - ROLL_KD * frame.droll, ROLL_MAX_OUT);
    float Tp_split = clampSymmetric(ANTI_SPLIT_KP * (left_.alpha() - right_.alpha()), ANTI_SPLIT_MAX);
    Tp_split += ANTI_SPLIT_KD * (left_.dalpha() - right_.dalpha());
    Tp_split = clampSymmetric(Tp_split, ANTI_SPLIT_MAX);

    // 只对起身限力做平滑过渡，横滚和阻尼始终生效
    const float s = rise_ratio_;
    const float rise_weight = s * s * (3.0f - 2.0f * s);
    left_.calcHip(F_roll, -Tp_split, frame.phi, target_, rise_weight);
    right_.calcHip(-F_roll, Tp_split, frame.phi, target_, rise_weight);

	// 差速环+航向环
    float T_diff = clampSymmetric(LQR_WHEEL_SIGN * frame.wheelDiff * WHEEL_DIFF_KD, WHEEL_DIFF_LIMIT_NM);
    float T_yaw = clampSymmetric(YAW_KP * (target_.yaw - frame.yaw) + YAW_KD * (target_.w - frame.dyaw), YAW_T_LIMIT);
    T_left_ = left_.wheelTorque() + T_diff + T_yaw;
    T_right_ = right_.wheelTorque() - T_diff - T_yaw;
}
// 接管时保留自救给定的目标腿长
void LegControl::initBalance(const ControlFrame &frame)
{
    target_.x = frame.x;
    target_.yaw = frame.yaw;
    target_.v = 0.0f;
    target_.w = 0.0f;
    target_.dLt = 0.0f;
}
// 站立+子功能状态机
void LegControl::runBalance(const ControlFrame &frame, float dt)
{
    updateMotion(frame, dt);
    calcBalanceOutputs(frame);

    // 接管后用 0.55 s 解除起身限力，避免腿长误差过大时一直限力
    if (rise_ratio_ > 0.0f)
    {
        rise_ratio_ -= dt / 0.55f;
        if (rise_ratio_ < 0.0f) rise_ratio_ = 0.0f;
    }
}
// 倒地自救状态机
void LegControl::runRecovery(Tipping_e tipping, const ControlFrame &frame, float dt)
{
    // 摆腿或撑起过程中翻倒，立即改用双腿翻身。翻身期间保持原方向。
    if (recovery_state_ != RECOVERY_INIT && recovery_state_ != RECOVERY_TURNOVER
        && (tipping != TIPPING_NONE || INS.zn[2] <= TIP_ENTER_Z))
    {
        initRecovery(tipping);
    }

    switch (recovery_state_)
    {
        // 初始化自救
        case RECOVERY_INIT:
        {
            initRecovery(tipping);
            break;
        }

        // 翻转车体
        case RECOVERY_TURNOVER:
        {
            if (turnOver(frame, dt))
                recovery_state_ = RECOVERY_YAW_FRONT;

            break;
        }

        // 云台归位，选择双腿摆回路径
        case RECOVERY_YAW_FRONT:
        {
            if (yawFront())
            {
                // 仅普通起身按当前几何选路，翻身后沿用双长腿路径
                if (fall_dir_ == TIPPING_NONE)
                {
                    left_.initSwing(true);
                    right_.initSwing(true);
                }

                // 双腿均已折叠时跳过长腿收缩轨迹
                if (left_.swingUnder() && right_.swingUnder())
                    target_.Lt = LEG_LT_MIN;
                else
                    target_.Lt = REC_LONG_LT;

                // 已到预备位置则跳过摆腿
                if (swingReady(frame))
                    recovery_state_ = RECOVERY_DRAWBACK;
                else
                    recovery_state_ = RECOVERY_SWING;
            }

            break;
        }

        // 双腿独立摆回
        case RECOVERY_SWING:
        {
            if (swing(frame))
                recovery_state_ = RECOVERY_DRAWBACK;

            break;
        }

        // 收腿并撑起车体
        case RECOVERY_DRAWBACK:
        {
            if (drawBack(frame, dt))
            {
                stable_time_ = 0.0f;

                // 重新设置平衡控制位置原点
                SlipDetect_ResetOrigin();

                recovery_state_ = RECOVERY_RETURN;
            }

            break;
        }

        // 保持撑起姿态，等待整车切换至平衡
        case RECOVERY_RETURN:
        {
            holdRecoveryPose(frame);
            break;
        }
    }
}

// 返回是否完成自救
bool LegControl::recoveryFinished() const
{
    return recovery_state_ == RECOVERY_RETURN;
}
// ------------------------------------------------------------------
void LegControl::resetControl(float yaw)
{
    SlipDetect_ResetOrigin();
    rise_ratio_ = 0.0f;
    target_.Lt = LEG_LT_MIN;
    target_.x = target_.v = target_.w = target_.dLt = 0.0f;
    target_.yaw = yaw;
    left_.clearOutput();
    right_.clearOutput();
    T_left_ = T_right_ = 0.0f;
}

// 平衡所需的四髋、双轮反馈及双腿几何均有效
bool LegControl::MotorsReady() const
{
    return left_.motorsReady()
		&& right_.motorsReady()
        && Wheel_FeedbackReady()
        && left_.geometryReady()
		&& right_.geometryReady();
}

// 统一发送四髋和双轮控制指令
void LegControl::sendOutputs(bool working)
{
    if (working)
    {
        left_.sendTorque();
        right_.sendTorque();
    }
    else
    {
        left_.sendIdle();
        right_.sendIdle();
    }

    const float current_l = clampSymmetric(T_left_, WHEEL_CTRL_T_LIMIT_NM) / WHEEL_TORQUE_PER_AMP;
    const float current_r = clampSymmetric(T_right_, WHEEL_CTRL_T_LIMIT_NM) / WHEEL_TORQUE_PER_AMP;

    WheelCurrent_Send(&hfdcan2, current_l, current_r);
}

// 记录本拍摇杆、姿态和目标，便于对照实际输出
void LegControl::sendTelemetry(const ControlFrame &frame, uint8_t working, uint8_t mode) const
{
    const VOFA_Control_t ctrl = {
        frame.move, frame.length,
        target_.Lt, target_.dLt,
        target_.x, target_.v,
        frame.x, frame.v,
        frame.phi, frame.dphi,
        frame.roll, frame.droll,
        (uint8_t)(rise_ratio_ > 0.0f)
    };

    VOFA_TelemetryTick(&INS, working, mode, recovery_state_, &ctrl);
}

/**
 * @brief 双腿控制周期
 * @param rc 遥控器数据
 * @param robotstate 整车状态
 * @param dt 控制周期 [s]
 */
void LegControl::step(const RC_ctrl_t &rc, const RobotState_t &robotstate, float dt)
{
    ControlFrame frame;
    readFrame(rc, frame);
	// vmc更新
    left_.updateGeometry(dt);
    right_.updateGeometry(dt);
	// lqr参数更新
    left_.updateBalanceState(frame);
    right_.updateBalanceState(frame);
	// 正运动学调试
    fk_left = left_.geometry();
    fk_right = right_.geometry();

    // 第一层，无力状态
    if (robotstate.power == ROBOT_POWERLESS)
    {
        resetControl(frame.yaw);
        recovery_state_ = RECOVERY_INIT;
        last_state.power = ROBOT_POWERLESS;

        sendOutputs(false);
        sendTelemetry(frame, 0U, robotstate.mode);
        return;
    }

    // 模式切换时执行一次初始化
    if (last_state.power != robotstate.power || last_state.mode  != robotstate.mode)
    {
        switch (robotstate.mode)
        {
            case ROBOT_RECOVERY:
                resetControl(frame.yaw);
                recovery_state_ = RECOVERY_INIT;
                break;

            case ROBOT_BALANCE:
                initBalance(frame);
                break;

            default:
                break;
        }

        last_state.power = robotstate.power;
        last_state.mode = robotstate.mode;
    }

    // 第二层，执行当前控制模式
    switch (robotstate.mode)
    {
        case ROBOT_RECOVERY:
            T_left_ = 0.0f;
            T_right_ = 0.0f;
            runRecovery(robotstate.tipping, frame, dt);
            break;

        case ROBOT_BALANCE:
            runBalance(frame, dt);
            break;

        case ROBOT_SINGLE_SUPPORT:
            // TODO 单腿支撑
            resetControl(frame.yaw);
            break;

        case ROBOT_FLIGHT:
            // TODO 离地控制
            resetControl(frame.yaw);
            break;

        case ROBOT_JUMP:
            // TODO 跳跃控制
            resetControl(frame.yaw);
            break;

        default:
            resetControl(frame.yaw);
            break;
    }

    // 统一发送电机指令
    sendOutputs(true);
    sendTelemetry(frame, 1U, robotstate.mode);
}

static LegControl leg_control;


extern "C" bool Leg_MotorsReady(void)
{
    return leg_control.MotorsReady();
}

extern "C" bool Leg_RecoveryFinished(void)
{
    return leg_control.recoveryFinished();
}

/**
 * @brief 双腿 1 ms 周期任务
 * @param argument 未使用的 RTOS 任务参数
 */
void Leg_task(void *argument)
{
    (void)argument;
    osDelay(2000);

    leg_control.init();
    osDelay(2);
    const RC_ctrl_t *rc = get_remote_control_point();
	const RobotState_t *robotstate = get_robotstate_point();

    uint32_t next_wake = osKernelGetTickCount();
    uint32_t period = osKernelGetTickFreq() / 1000U;
    if (period == 0U) period = 1U;
    uint32_t dwt_last = 0;
    (void)DWT_GetDeltaT(&dwt_last);

    while (1)
    {
        float dt = DWT_GetDeltaT(&dwt_last);
        if (dt <= 0.0f || dt >= 0.01f) dt = 0.001f;
        leg_control.step(*rc, *robotstate, dt);

        next_wake += period;
        const uint32_t now = osKernelGetTickCount();
        if ((int32_t)(next_wake - now) <= 0) next_wake = now + period;
        osDelayUntil(next_wake);
    }
}
