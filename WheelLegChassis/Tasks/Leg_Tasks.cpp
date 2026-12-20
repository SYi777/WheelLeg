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

struct MotionTarget
{
    float x, v;     // 前向位移、速度 [m]、[m/s]
    float yaw, w;   // 航向、偏航角速度 [rad]、[rad/s]
    float Lt, dLt;  // 双腿目标腿长、伸缩速度 [mm]、[mm/s]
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

// 角度归一化到 [-pi, pi]
float wrapAngle(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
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
    void calcHip(float F_roll, float Tp_split, float phi, const MotionTarget &target, float rise_force);

	// 自救控制
	float lengthForce(float Lt_set);
	void calcRecovery(float Lt_set, float w_set, float F_ff = 0.0f);
	void calcRecoveryAngle(float Lt_set, float alpha_set, float F_ff = 0.0f);
	void initSwing();
	void calcSwing();		// 针对摆腿单独写一个从上面绕过去的

	// 腿部状态
	float length() const { return vmc_.Lt; }

	bool wheelLoaded(float phi);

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
    bool riseReady() const { return geometryReady() && !vmc_.axis_force_limited; }
    float wheelTorque() const { return bal_.T_drive; }

private:
    vmc_t &vmc_;
    balance_t &bal_;
    DM8009 a_, b_;
	float ta_fb_, tb_fb_;    	// 两关节反馈力矩 [N*m]
    const float sign_; 			// 右侧镜像，关节角/速度输入和关节力矩输出取反
    float qa_, qb_, dqa_, dqb_;

	bool swing_under_;    // 从车底收腿摆回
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
void Leg::calcHip(float F_roll, float Tp_split, float phi, const MotionTarget &target, float rise_force)
{
    vmc_.Lt_set = target.Lt;
    vmc_.F_roll = F_roll;
    vmc_.Tp = bal_.Tp + Tp_split;
    VMC_ForceCalc(&vmc_, qa_, qb_, phi, target.dLt, rise_force);
    a_.setTorque(sign_ * vmc_.fk_s.tau_a);
    b_.setTorque(sign_ * vmc_.fk_s.tau_b);
}

/**
 * @brief 判断本侧轮子是否开始承重
 * @param phi 机身俯仰角 [rad]
 * @return 承重判断结果
 */
bool Leg::wheelLoaded(float phi)
{
    const Jacobian &J = vmc_.fk_s.J;

    float det = J.j11 * J.j22 - J.j12 * J.j21;

    if (!geometryReady() || fabsf(det) < EPS)
    {
        vmc_.FN = 0.0f;
        return false;
    }

    // 根据反馈力矩反解末端力
    float Fx = 1000.0f * (J.j22 * ta_fb_ - J.j21 * tb_fb_) / det;
    float Fy = 1000.0f * (J.j11 * tb_fb_ - J.j12 * ta_fb_) / det;

    // 投影到世界系竖直方向
    vmc_.FN = Fy * cosf(phi) - Fx * sinf(phi);

    // 髋轴到轮心的竖直距离
    float h = vmc_.Lt * cosf(vmc_.alpha - phi);

    return h >= 118.0f
        && vmc_.FN > 30.0f
        && fabsf(vmc_.dLt) < REC_LEN_SPEED;
}

//------------------------------recovery---------------------------
/**
 * @brief 自救腿长位置与速度控制
 * @param Lt_set 目标腿长 [mm]
 * @return 腿轴力 [N]
 */
float Leg::lengthForce(float Lt_set)
{
    // 目标腿长限幅
    if (Lt_set > LEG_LT_MAX) Lt_set = LEG_LT_MAX;
    if (Lt_set < LEG_LT_MIN) Lt_set = LEG_LT_MIN;

    vmc_.Lt_set = Lt_set;

    // 位置外环，生成目标伸缩速度
    float v_set = REC_LEN_KP * (Lt_set - vmc_.Lt);

    v_set = clampSymmetric(v_set, REC_LEN_SPEED);

    // 速度内环，计算径向力
    float F = REC_LEN_KD * (v_set - vmc_.dLt);

    return clampSymmetric(F, REC_FORCE_MAX);
}

void Leg::calcRecovery(float Lt_set, float w_set, float F_ff)
{
    if (!geometryReady())
    {
        clearOutput();
        return;
    }

    // 腿长控制与重力补偿
	vmc_.F_gravity = F_ff;
	vmc_.F_axis = clampSymmetric(lengthForce(Lt_set) + F_ff, REC_FORCE_MAX);

    // 根据当前腿长限制轮心切向速度
    float w_max = REC_ROT_SPEED / vmc_.Lt;

    w_set = clampSymmetric(w_set, w_max);

    // 腿轴角速度闭环
    float Tp = REC_ROT_KP * (w_set - vmc_.dalpha);

    vmc_.Tp = clampSymmetric(Tp, REC_TP_MAX);

    // 极坐标力转换为直角坐标力
    vmc_.F_tan = vmc_.Tp * 1000.0f / vmc_.Lt;

    VMC_force_polar_to_cart(&vmc_.fk_s.fk.B, vmc_.F_axis, vmc_.Tp, &vmc_.Fx, &vmc_.Fy);

    // 雅可比力矩映射
    fivebar_force(&vmc_.fk_s.J,
                  vmc_.Fx, vmc_.Fy,
                  &vmc_.fk_s.tau_a,
                  &vmc_.fk_s.tau_b);

    // 设置两关节力矩，右腿镜像取反
    a_.setTorque(sign_ * vmc_.fk_s.tau_a);
    b_.setTorque(sign_ * vmc_.fk_s.tau_b);
}

void Leg::calcRecoveryAngle(float Lt_set, float alpha_set, float F_ff)
{
    float err = wrapAngle(alpha_set - vmc_.alpha);
    float w_set = REC_ANGLE_KP * err;

    calcRecovery(Lt_set, w_set, F_ff);
}
// 根据轮心和膝关节位置选择摆腿路径
void Leg::initSwing()
{
    const FKResult &fk = geometry();

    swing_under_ = false;

    // 轮心在车前下方，膝盖在车后
    if (fk.B.x > 0.0f && fk.B.y > 0.0f && fk.C.x <= 0.0f)
        swing_under_ = true;

    // 短腿已经位于车底后方
    if (fk.B.x <= 0.0f && fk.B.y > 0.0f && length() < 115.0f)
        swing_under_ = true;
}

// 摆腿至起身预备位置
void Leg::calcSwing()
{
    const Point2D &B = geometry().B;

    // 收腿逆时针，从车底摆回
    if (swing_under_)
    {
        if (alpha() < REC_SWING_ALPHA - REC_ANGLE_ERR)
        {
            calcRecoveryAngle(LEG_LT_MIN, REC_SWING_ALPHA);
            return;
        }

        swing_under_ = false;
    }

    // 伸腿顺时针，从车顶绕回
    if (B.x > 0.0f)
    {
        calcRecovery(REC_LONG_LT, -REC_TURN_W);
    }
    // 车后伸腿，调整至预备角
    else
    {
        calcRecoveryAngle(REC_LONG_LT, REC_SWING_ALPHA);
    }
}

//---------------------------safe------------------------------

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

class LegControl
{
public:
    LegControl()
        : left_(vmc_left_s, bal_left, 0U, 1.0f), right_(vmc_right_s, bal_right, 2U, -1.0f),
          target_(), T_left_(0.0f), T_right_(0.0f), rising_(false) {}

    void init();
    void step(const RC_ctrl_t &rc, const RobotState_t &robotstate, float dt);

	bool recoveryFinished() const;
    bool MotorsReady() const;

private:
    Leg left_, right_;
    MotionTarget target_;
    float T_left_, T_right_; 	// 合成后的轮力矩 [N*m]
	RobotState_t last_state;  	// 状态记忆
	RecoveryState recovery_state_;
	Tipping_e fall_dir_;    // 本次翻身方向
    float stable_time_;     // 回正或双轮承重持续时间 [s]
    bool rising_;           // 收腿摆正后开始撑起，双腿退出限力后结束

    void readFrame(const RC_ctrl_t &rc, ControlFrame &frame);
    void updateMotion(const ControlFrame &frame, float dt);
    void updateLegLength(float ch, float dt);
	void calcBalanceOutputs(const ControlFrame &frame);

	// 状态机并列选择功能
	void initBalance(const ControlFrame &frame);
    void runBalance(const ControlFrame &frame, float dt);							// 站立核心功能，分支出departure，follow，spinner
	void runRecovery(Tipping_e tipping, const ControlFrame &frame, float dt);		// 翻身、摆腿、收腿及交接


	// 自救函数实现
	// 自救阶段
	void initRecovery(Tipping_e tipping);					// 初始化车体倾倒情况和旋转方向
	bool turnOver(const ControlFrame &frame, float dt);		// 翻转车体
	bool yawFront();										// 云台回中
	bool swing(const ControlFrame &frame);					// 腿位置回正
	bool drawBack(const ControlFrame &frame, float dt);		// 收腿蹬地
	void holdRecoveryPose(const ControlFrame &frame);		// 等待接管

	// 动作完成判断
	bool swingReady(const ControlFrame &frame) const;
	bool standReady(const ControlFrame &frame) const;

	// 最终输出接口
    void resetControl(float yaw);
    void sendOutputs(bool working);
};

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
    // 起身时保持交接目标，LQR 和 VMC 继续执行
    if (rising_) return;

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
    float rise_force = rising_ ? REC_FORCE_MAX : 0.0f;
    left_.calcHip(F_roll, -Tp_split, frame.phi, target_, rise_force);
    right_.calcHip(-F_roll, Tp_split, frame.phi, target_, rise_force);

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

    // 两侧弹簧力均已回到正常范围，下一拍开放摇杆
    if (rising_ && left_.riseReady() && right_.riseReady())
        rising_ = false;
}
// 自救状态切换与执行
void LegControl::runRecovery(Tipping_e tipping, const ControlFrame &frame, float dt)
{
    switch (recovery_state_)
    {
        // 自救初始化
        case RECOVERY_INIT:
        {
            initRecovery(tipping);
            break;
        }

        // 翻身
        case RECOVERY_TURNOVER:
        {
            if (turnOver(frame, dt))
                recovery_state_ = RECOVERY_YAW_FRONT;
            break;
        }

        // 云台归位
		case RECOVERY_YAW_FRONT:
		{
			if (yawFront())
			{
				if (swingReady(frame))
				{
					recovery_state_ = RECOVERY_DRAWBACK;
				}
				else
				{
					left_.initSwing();
					right_.initSwing();
		
					recovery_state_ = RECOVERY_SWING;
				}
			}

			break;
		}

        // 摆腿到起身预备位
        case RECOVERY_SWING:
        {
            if (swing(frame))
                recovery_state_ = RECOVERY_DRAWBACK;

            break;
        }

		case RECOVERY_DRAWBACK:
		{
			if (drawBack(frame, dt))
			{
				stable_time_ = 0.0f;

				// 重置控制位移原点
				SlipDetect_ResetOrigin();

				recovery_state_ = RECOVERY_RETURN;
			}

			break;
		}

		case RECOVERY_RETURN:
		{
			holdRecoveryPose(frame);
			break;
		}
    }
}
// 选择翻身路径
void LegControl::initRecovery(Tipping_e tipping)
{
    stable_time_ = 0.0f;
    target_.Lt = REC_LONG_LT;

    // 锁定本次翻身方向
    fall_dir_ = tipping;

	// 倒扣且无历史翻倒方向，默认前翻
	if (fall_dir_ == TIPPING_NONE && INS.zn[2] <= TIP_ENTER_Z)
		fall_dir_ = TIPPING_FRONT;

	switch (fall_dir_)
    {
        case TIPPING_FRONT:
        case TIPPING_BACK:
            recovery_state_ = RECOVERY_TURNOVER;
            break;

        case TIPPING_NONE:
            // 确认机体朝上，跳过翻身
            if (INS.zn[2] >= TIP_EXIT_Z)
                recovery_state_ = RECOVERY_YAW_FRONT;

            break;
    }
}
/**
 * @brief 双腿同向旋转翻身
 * @param frame 机体姿态
 * @param dt    控制周期 [s]
 * @return 翻身完成
 */
bool LegControl::turnOver(const ControlFrame &frame, float dt)
{
    float w;

    // 前翻逆时针，后翻顺时针
    if (fall_dir_ == TIPPING_FRONT)
        w = REC_TURN_W;
    else
        w = -REC_TURN_W;

    // 左右腿角度同步
    float err = wrapAngle(left_.alpha() - right_.alpha());

    float sync = REC_SYNC_KP * err;

    sync = clampSymmetric(sync, REC_TURN_W);

    // 机体回正后停止主动旋转
    if (INS.zn[2] >= TIP_EXIT_Z)
    {
        w = 0.0f;
        sync = 0.0f;
    }

    // 双腿伸长并旋转
    left_.calcRecovery(REC_LONG_LT, w - sync);
    right_.calcRecovery(REC_LONG_LT, w + sync);

    // 回正且机体旋转速度较小
    if (INS.zn[2] >= TIP_EXIT_Z &&
        fabsf(frame.dphi) < REC_BODY_W &&
        fabsf(frame.droll) < REC_BODY_W)
    {
        stable_time_ += dt;
    }
    else
    {
        stable_time_ = 0.0f;
    }

    return stable_time_ >= REC_STABLE_TIME;
}
// 云台归位:申请+判定
bool LegControl::yawFront()
{
    // 保持腿长，停止主动旋转
    left_.calcRecovery(left_.length(), 0.0f);
    right_.calcRecovery(right_.length(), 0.0f);

    // TODO 请求云台归位
    // TODO 判断云台归位完成

    return true;
}
// 左右腿独立选路，双腿到位后再收腿
bool LegControl::swing(const ControlFrame &frame)
{
    left_.calcSwing();
    right_.calcSwing();

    return swingReady(frame);
}
// 双腿是否到达起身预备位置
bool LegControl::swingReady(const ControlFrame &frame) const
{
    // 腿角偏差
    float err_l = wrapAngle(REC_SWING_ALPHA - left_.alpha());
    float err_r = wrapAngle(REC_SWING_ALPHA - right_.alpha());

    return fabsf(err_l) < REC_ANGLE_ERR
        && fabsf(err_r) < REC_ANGLE_ERR

        && fabsf(left_.length() - REC_LONG_LT) < REC_LT_ERR
        && fabsf(right_.length() - REC_LONG_LT) < REC_LT_ERR

        && fabsf(frame.phi) < 0.52f
        && fabsf(frame.roll) < 0.35f;
}
/**
 * @brief 收腿并将轮心摆到髋轴下方
 * @param frame 机体姿态
 * @param dt    控制周期 [s]
 * @return 满足平衡交接条件
 */
bool LegControl::drawBack(const ControlFrame &frame, float dt)
{
    if (!rising_)
    {
        // 逐渐缩短腿长
        target_.Lt -= REC_DRAW_V * dt;
        if (target_.Lt < LEG_LT_MIN)
            target_.Lt = LEG_LT_MIN;

        // 根据腿长参考计算收腿进度 0~1
        float s = (REC_LONG_LT - target_.Lt) / (REC_LONG_LT - LEG_LT_MIN);

        // 从预备角逐渐过渡到平衡角
        float alpha_end = Balance_ThetaE(LEG_LT_MIN) + frame.phi;
        float alpha_ref = REC_SWING_ALPHA + s * (alpha_end - REC_SWING_ALPHA);

        // 双腿同步收腿
        left_.calcRecoveryAngle(target_.Lt, alpha_ref);
        right_.calcRecoveryAngle(target_.Lt, alpha_ref);

        // 双腿收短并摆正
        if (target_.Lt == LEG_LT_MIN
            && left_.length() < 114.0f
            && right_.length() < 114.0f
            && standReady(frame))
        {
            rising_ = true;
            target_.Lt = 185.0f;
            stable_time_ = 0.0f;
        }

        return false;
    }

	// 保持配平腿角，开始撑起底盘
	holdRecoveryPose(frame);

	// 判断双轮是否承重
	bool left_load  = left_.wheelLoaded(frame.phi);
	bool right_load = right_.wheelLoaded(frame.phi);

	// 双轮承重且满足平衡接管条件
	if (left_load && right_load && standReady(frame))
		stable_time_ += dt;
	else
		stable_time_ = 0.0f;

	return stable_time_ >= 0.005f;
}
// 检查机体和双腿是否进入平衡接管范围
bool LegControl::standReady(const ControlFrame &frame) const
{
    // 世界系腿角
    float theta_l = wrapAngle(left_.alpha() - frame.phi);
    float theta_r = wrapAngle(right_.alpha() - frame.phi);

    return fabsf(left_.length() - LEG_LT_MIN) < 50.0f
        && fabsf(right_.length() - LEG_LT_MIN) < 50.0f
        && fabsf(left_.length() - right_.length()) < 40.0f

        && fabsf(theta_l) < 0.261799f
        && fabsf(theta_r) < 0.261799f

        && fabsf(frame.phi) < 0.45f
        && fabsf(frame.roll) < 0.349066f;
}
// 保持配平腿角，提供支撑力，等待平衡接管
void LegControl::holdRecoveryPose(const ControlFrame &frame)
{
    float alpha_set = Balance_ThetaE(target_.Lt) + frame.phi;

    float F_l = VMC_Gravity(left_.alpha() - frame.phi);
    float F_r = VMC_Gravity(right_.alpha() - frame.phi);

    left_.calcRecoveryAngle(target_.Lt, alpha_set, F_l);
    right_.calcRecoveryAngle(target_.Lt, alpha_set, F_r);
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
    rising_ = false;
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
        VOFA_TelemetryTick(&INS, 0U, robotstate.mode, recovery_state_);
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
    VOFA_TelemetryTick(&INS, 1U, robotstate.mode, recovery_state_);
}

LegControl leg_control;

} // namespace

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
