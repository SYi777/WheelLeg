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
#include "Leg_Tasks.h"
#include "DM8009.hpp"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdlib.h>

extern "C" {
#include "Remote_control.h"
#include "VMC.h"
#include "3508_CtrlApplications.h"
#include "balance.h"
#include "slip_detect.h"
#include "INS_task.h"
#include "VOFA_Telemetry.h"
#include "dwt.h"
#include "RobotState.h"

extern vmc_t vmc_left_s, vmc_right_s;

// C 遥测和 Watch 继续读取这两份单腿状态
balance_t bal_left, bal_right;
FKResult fk_left, fk_right;
}

namespace {

// 遥控目标限制
#define MOVE_V_MAX          1.0f    // m/s
#define MOVE_A_MAX          5.0f    // m/s^2
#define TURN_W_MAX          5.0f    // rad/s
#define TURN_A_MAX          10.0f   // rad/s^2
#define RC_DEADZONE         3.0f    // 摇杆中位死区

#define LEG_LT_MIN      155.0f  // 最短目标腿长 [mm]
#define LEG_LT_MAX      320.0f  // 最长目标腿长 [mm]，留 5 mm 机械余量
#define LEG_LT_RATE      80.0f   // 满杆伸缩速度 [mm/s]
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

// 自救力矩限幅
#define RECOVERY_TORQUE_LIMIT 1.0f

struct MotionTarget
{
    float x, v;     // 前向位移、速度 [m]、[m/s]
    float yaw, w;   // 航向、偏航角速度 [rad]、[rad/s]
    float dLt;      // 双腿目标伸缩速度 [mm/s]
};

// 同一拍供两条腿和整车控制使用的输入
struct ControlFrame
{
    float move, turn, length;       // 摇杆量
    float phi, dphi;                // 模型俯仰和俯仰角速度 [rad]、[rad/s]
    float roll, droll, yaw, dyaw;    // IMU 姿态和角速度
    float x, v, wheelDiff;           // 车体位移、速度及右轮减左轮 [m]、[m/s]
};

float clampSymmetric(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

class Leg
{
public:
    Leg(vmc_t &vmc, balance_t &bal, unsigned first, float sign)
        : vmc_(vmc), bal_(bal), a_(DM8009_Ctrl[first]), b_(DM8009_Ctrl[first + 1U]),
          sign_(sign), qa_(0.0f), qb_(0.0f), dqa_(0.0f), dqb_(0.0f) {}

    void init(uint8_t can_a, uint8_t can_b);
    void enable();
    void readFeedback();
    void updateGeometry(float dt);
    void updateBalanceState(const ControlFrame &frame);
    void calcBalance(const ControlFrame &frame, const MotionTarget &target);
    void calcHip(float F_roll, float Tp_split, float phi, float dLt_set);
    void clearOutput();
    void sendTorque();
    void sendIdle();

    bool motorsReady() const { return a_.feedbackReady() && b_.feedbackReady(); }

    // 本腿正解与雅可比均有效
    bool geometryReady() const
    { return vmc_.fk_s.fk.status == FK_OK && vmc_.fk_s.jac_ok; }

    const FKResult &geometry() const { return vmc_.fk_s.fk; }
    // 图中的 alpha 是机体系腿角，防劈叉比较两侧的 alpha
    float alpha() const { return vmc_.alpha; }
    float dalpha() const { return vmc_.dalpha; }
    float lengthTarget() const { return vmc_.Lt_set; }
    void setLength(float length) { vmc_.Lt_set = length; }
    float wheelTorque() const { return bal_.T_drive; }

private:
    vmc_t &vmc_;
    balance_t &bal_;
    DM8009 a_, b_;
    const float sign_; // 右侧镜像，关节角/速度输入和关节力矩输出取反
    float qa_, qb_, dqa_, dqb_;
};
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
void Leg::calcHip(float F_roll, float Tp_split, float phi, float dLt_set)
{
    vmc_.F_roll = F_roll;
    vmc_.Tp = bal_.Tp + Tp_split;
    VMC_ForceCalc(&vmc_, qa_, qb_, phi, dLt_set);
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

class LegControl
{
public:
    LegControl()
        : left_(vmc_left_s, bal_left, 0U, 1.0f), right_(vmc_right_s, bal_right, 2U, -1.0f),
          target_(), T_left_(0.0f), T_right_(0.0f) {}

    void init();
    void step(const RC_ctrl_t &rc, const RobotState_t &robotstate, float dt);
			  
    bool MotorsReady() const;

private:
    Leg left_, right_;
    MotionTarget target_;
    float T_left_, T_right_; 	// 合成后的轮力矩 [N*m]
	RobotState_t last_state;  	// 状态记忆，用于识别进入 CAPTURE

    void readFrame(const RC_ctrl_t &rc, ControlFrame &frame);
    void updateMotion(const ControlFrame &frame, float dt);
    void updateLegLength(float ch, float dt);
	void calcBalanceOutputs(const ControlFrame &frame);

	// 状态机并列选择功能
	void initBalance(const ControlFrame &frame);
    void runBalance(const ControlFrame &frame, float dt);	// 站立核心功能，分支出departure，follow，spinner
	void runRecovery();										// 倒地恢复功能，直到tipping detection转为正常切出到prepare
	void runPrepare();										// 准备中间态，非倒地，劈叉或者腿长度/位置有误
	// 最终输出接口
    void resetControl(float yaw);
    void sendOutputs(bool balance_ok);
};

void LegControl::init()
{
    left_.init(LeftFrontCAN_ID, LeftBehindCAN_ID);
    right_.init(RightFrontCAN_ID, RightBehindCAN_ID);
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
    const float length = left_.lengthTarget();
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

    target_.dLt = dLt;
    left_.setLength(next);
    right_.setLength(next);
}

// 摇杆生成平移、转向和伸缩目标
void LegControl::updateMotion(const ControlFrame &frame, float dt)
{
    const float ch_v = fabsf(frame.move) < RC_DEADZONE ? 0.0f : frame.move;
    const float ch_w = fabsf(frame.turn) < RC_DEADZONE ? 0.0f : frame.turn;
    float v_ref = MOVE_V_MAX * ch_v / 660.0f;
    float w_ref = TURN_W_MAX * ch_w / 660.0f;

    v_ref = clampSymmetric(v_ref, MOVE_V_MAX);
    w_ref = clampSymmetric(w_ref, TURN_W_MAX);
    target_.v += clampSymmetric(v_ref - target_.v, MOVE_A_MAX * dt);
    target_.w += clampSymmetric(w_ref - target_.w, TURN_A_MAX * dt);
    target_.x += target_.v * dt;
    target_.yaw += target_.w * dt;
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
    left_.calcHip(F_roll, -Tp_split, frame.phi, target_.dLt);
    right_.calcHip(-F_roll, Tp_split, frame.phi, target_.dLt);

	// 差速环+航向环
    float T_diff = clampSymmetric(LQR_WHEEL_SIGN * frame.wheelDiff * WHEEL_DIFF_KD, WHEEL_DIFF_LIMIT_NM);
    float T_yaw = clampSymmetric(YAW_KP * (target_.yaw - frame.yaw) + YAW_KD * (target_.w - frame.dyaw), YAW_T_LIMIT);
    T_left_ = left_.wheelTorque() + T_diff + T_yaw;
    T_right_ = right_.wheelTorque() - T_diff - T_yaw;
}

void LegControl::initBalance(const ControlFrame &frame)
{
    target_.x = frame.x;
    target_.yaw = frame.yaw;
    target_.v = 0.0f;
    target_.w = 0.0f;
    target_.dLt = 0.0f;
}

void LegControl::runBalance(const ControlFrame &frame, float dt)
{
    updateMotion(frame, dt);
	calcBalanceOutputs(frame);
}

void LegControl::runRecovery()
{
	
}

void LegControl::runPrepare()
{

}


void LegControl::resetControl(float yaw)
{
    SlipDetect_ResetOrigin();
    target_.x = target_.v = target_.w = target_.dLt = 0.0f;
    target_.yaw = yaw;
    left_.clearOutput();
    right_.clearOutput();
    T_left_ = T_right_ = 0.0f;
}

// 平衡所需的四髋、双轮反馈及双腿几何均有效
bool LegControl::MotorsReady() const
{
    return left_.motorsReady() && right_.motorsReady()
        && Wheel_FeedbackReady()
        && left_.geometryReady() && right_.geometryReady();
}

// 同拍下发四髋和双轮；轮轴右侧符号由 3508 驱动处理
void LegControl::sendOutputs(bool balance_ok)
{
    if (balance_ok)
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

/**
 * @brief 执行一次双腿控制周期
 * @param rc 遥控器数据
 * @param dt 控制间隔 [s]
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

    bool balance_ok = robotstate.power;
    if (balance_ok)
    {
        runBalance(frame, dt);
    }
    else
    {
        resetControl(frame.yaw);
    }

    sendOutputs(balance_ok);
    // VOFA_TelemetryTick(&INS, balance_ok);
}

LegControl leg_control;

} // namespace

extern "C" bool Leg_MotorsReady(void)
{
    return leg_control.MotorsReady();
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
