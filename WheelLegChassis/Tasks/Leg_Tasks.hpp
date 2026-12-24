#ifndef LEG_TASKS_HPP
#define LEG_TASKS_HPP

#include "Leg_Tasks.h"
#include "DM8009.hpp"
#include <math.h>

extern "C" {
#include "VMC.h"
#include "balance.h"
#include "RobotState.h"
#include "Remote_control.h"
}

//---------------- 控制参数 ----------------//

// 遥控目标限制
#define MOVE_V_MAX          	1.0f    	// m/s
#define MOVE_A_MAX          	5.0f    	// m/s^2
#define TURN_W_MAX          	5.0f    	// rad/s
#define TURN_A_MAX          	10.0f   	// rad/s^2
#define RC_DEADZONE         	3.0f    	// 摇杆中位死区
	
#define LEG_LT_RATE        		80.0f   	// 满杆伸缩速度 [mm/s]
#define LEG_LT_ACCEL       		250.0f  	// 伸缩加减速度 [mm/s^2]

// 轮轴力矩估算与转向、差速限制
#define WHEEL_TORQUE_PER_AMP 	0.30f  		// M3508 标称转矩常数 [N*m/A], 待实测校准
#define WHEEL_CTRL_T_LIMIT_NM 	3.0f  		// 轮轴连续额定力矩对应的控制请求 [N*m]
#define YAW_KP              	0.40f   	// N*m/rad
#define YAW_KD              	0.30f   	// N*m/(rad/s)
#define YAW_T_LIMIT         	3.00f   	// 单侧转向轮力矩 [N*m]
#define WHEEL_DIFF_KD       	1.0f    	// 差速阻尼 [N*m/(m/s)]
#define WHEEL_DIFF_LIMIT_NM 	3.0f    	// 差速轮力矩 [N*m]

// 横滚轴力 [N]、防劈叉虚拟髋力矩 [N*m]
#define ROLL_KP             	30.0f
#define ROLL_KD             	10.0f
#define ROLL_MAX_OUT        	5.0f
#define ANTI_SPLIT_KP       	18.0f   	// N*m/rad
#define ANTI_SPLIT_KD       	1.0f    	// N*m/(rad/s)
#define ANTI_SPLIT_MAX      	5.0f    	// N*m

// 自救腿长控制
#define REC_LEN_KP          	8.0f   		// 腿长位置环 [1/s]
#define REC_LEN_KD         		0.15f   	// 伸缩速度环 [N/(mm/s)]
#define REC_LEN_SPEED     		150.0f   	// 最大目标伸缩速度 [mm/s]
#define REC_FORCE_MAX      		120.0f  	// 单腿径向力限幅 [N]

// 自救摆腿控制
#define REC_ROT_KP         		12.0f   	// 角速度环 [N*m/(rad/s)]
#define REC_ROT_SPEED     		800.0f   	// 最大目标切向速度 [mm/s]
#define REC_TP_MAX         		30.0f   	// 虚拟髋力矩限幅 [N*m]
	
// 自救完成姿态	
#define REC_LONG_LT       		370.0f   	// 翻身及摆腿长度 [mm]
#define REC_SWING_ALPHA    		1.26f   	// 预备腿角 [rad]，待标定
	
// 自救旋转	
#define REC_ANGLE_KP        	4.0f   		// 腿角位置环
#define REC_TURN_W          	2.0f   		// 翻身及绕顶角速度 [rad/s]
#define REC_SYNC_KP         	2.0f   		// 双腿同步修正
	
// 收腿轨迹	
#define REC_DRAW_V        		120.0f   	// 向 LEG_LT_MIN 收腿的参考速度 [mm/s]
	
// 自救动作完成条件	
#define REC_LT_ERR         		10.0f   	// 腿长允许误差 [mm]
#define REC_ANGLE_ERR      		0.10f   	// 腿角允许误差 [rad]
#define REC_BODY_W         		 0.5f   	// 机身允许角速度 [rad/s]
#define REC_STABLE_TIME    		0.10f   	// 回正确认时间 [s]

//---------------- 状态枚举 ----------------//

// 腿部自救状态机
enum RecoveryState
{
    RECOVERY_INIT,          // 初始化
    RECOVERY_TURNOVER,      // 翻身
    RECOVERY_YAW_FRONT,     // 云台归位
    RECOVERY_SWING,         // 摆腿
    RECOVERY_DRAWBACK,      // 收腿起身
    RECOVERY_RETURN         // 交接平衡
};

//---------------- 数据结构 ----------------//

struct MotionTarget
{
    float x, v;
    float yaw, w;
    float Lt, dLt;
};

struct ControlFrame
{
    float move, turn, length;
    float phi, dphi;
    float roll, droll;
    float yaw, dyaw;
    float x, v, wheelDiff;
};

//---------------- 公共函数 ----------------//

// 对称限幅
inline float clampSymmetric(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;

    return value;
}

// 角度归一化到 [-pi, pi]
inline float wrapAngle(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

//---------------- 单腿对象 ----------------//
class Leg
{
public:
	Leg(vmc_t &vmc, balance_t &bal, unsigned first, float sign):
		vmc_(vmc), bal_(bal),
		a_(DM8009_Ctrl[first]),
		b_(DM8009_Ctrl[first + 1U]),
		sign_(sign),
		qa_(0.0f), qb_(0.0f),
		dqa_(0.0f), dqb_(0.0f),
		swing_under_(false) {}

    void init(uint8_t can_a, uint8_t can_b);
    void enable();
    void readFeedback();
    void updateGeometry(float dt);
    void updateBalanceState(const ControlFrame &frame);
    void calcBalance(const ControlFrame &frame, const MotionTarget &target);
    void calcHip(float F_roll, float Tp_split, float phi, const MotionTarget &target, float rise_weight);

	// 自救控制
	float lengthForce(float Lt_set);
	void calcRecovery(float Lt_set, float w_set, float F_ff = 0.0f);
	void calcRecoveryAngle(float Lt_set, float alpha_set, float F_ff = 0.0f);

	// 摆腿与收腿
	void initSwing(bool allow_under);
	void calcSwing(float phi);
	void calcDrawBack(float Lt, float alpha_ref, float alpha_end);

	// 自救动作完成判断
	bool swingReady(float phi) const;
	bool drawReady(float phi) const;
	bool wheelLoaded(float phi);

	// 本腿状态
	bool swingUnder() const { return swing_under_; }
	float length() const { return vmc_.Lt; }

    void clearOutput();
    void sendTorque();
    void sendIdle();

    // 本腿正解与雅可比均有效
    bool geometryReady() const { return vmc_.fk_s.fk.status == FK_OK && vmc_.fk_s.jac_ok; }
	const FKResult &geometry() const { return vmc_.fk_s.fk; }
	// 电机可用
	bool motorsReady() const { return a_.feedbackReady() && b_.feedbackReady(); }

    float alpha() const { return vmc_.alpha; }
    float dalpha() const { return vmc_.dalpha; }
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

//---------------- 整车腿部控制 ----------------//
class LegControl
{
public:
    LegControl();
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
    float rise_ratio_;      // 撑起时为 1，平衡接管后逐渐降至 0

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
    void sendTelemetry(const ControlFrame &frame, uint8_t working, uint8_t mode) const;
};

#endif
