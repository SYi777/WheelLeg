/**
*@file Recovery.cpp
*@brief 双腿倒地自救与起身控制
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/12/23
**/
#include "Leg_Tasks.hpp"

extern "C" {
#include "INS_task.h"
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
    fivebar_force(&vmc_.fk_s.J,  vmc_.Fx, vmc_.Fy, &vmc_.fk_s.tau_a, &vmc_.fk_s.tau_b);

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
void Leg::initSwing(bool allow_under)
{
    swing_under_ = false;
    if (!allow_under) return;

    const FKResult &fk = geometry();

    // 轮心在车前下方，膝关节在车后下方
    if (fk.B.x > 0.0f && fk.B.y > 0.0f
        && fk.C.x < 0.0f && fk.C.y > 0.0f)
    {
        swing_under_ = true;
    }

    // 短腿已经位于车底后方
    if (fk.B.x <= 0.0f && fk.B.y > 0.0f
        && length() < LEG_LT_MIN + REC_LT_ERR)
    {
        swing_under_ = true;
    }
}
// 摆腿至起身预备位置
void Leg::calcSwing(float phi)
{
    // 已折叠的短腿直接摆到髋轴下方等待
    if (swing_under_)
    {
        float alpha_set = Balance_ThetaE(LEG_LT_MIN) + phi;

        calcRecoveryAngle(LEG_LT_MIN, alpha_set);
        return;
    }

    // 车前长腿顺时针绕顶
    if (geometry().B.x > 0.0f)
    {
        calcRecovery(REC_LONG_LT, -REC_TURN_W);
        return;
    }

    // 车后长腿摆到收腿预备角
    calcRecoveryAngle(REC_LONG_LT, REC_SWING_ALPHA);
}

// 本腿已到达起身预备位置
bool Leg::swingReady(float phi) const
{
    // 短腿直接检查收腿完成
    if (swing_under_) return drawReady(phi);

    // 长腿检查车后预备位置
    return fabsf(length() - REC_LONG_LT) < REC_LT_ERR && fabsf(wrapAngle(alpha() - REC_SWING_ALPHA)) < REC_ANGLE_ERR;
}
// 根据本腿摆腿路径执行收腿
void Leg::calcDrawBack(float Lt, float alpha_ref, float alpha_end)
{
    // 短腿已经到位，保持髋轴下方
    if (swing_under_)
    {
        calcRecoveryAngle(LEG_LT_MIN, alpha_end);
        return;
    }

    // 长腿沿收腿轨迹摆回
    calcRecoveryAngle(Lt, alpha_ref);
}
// 本腿已收短并摆到髋轴下方
bool Leg::drawReady(float phi) const
{
    float theta = wrapAngle(alpha() - phi);
    float theta_e = Balance_ThetaE(LEG_LT_MIN);

    return fabsf(length() - LEG_LT_MIN) < REC_LT_ERR && fabsf(wrapAngle(theta - theta_e)) < REC_ANGLE_ERR;
}

//-------------双腿控制例化---------------
// 选择翻身路径
void LegControl::initRecovery(Tipping_e tipping)
{
    stable_time_ = 0.0f;
    rise_ratio_ = 0.0f;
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
            // 两腿共同翻身，清除上次起身的车底短腿路径
            left_.initSwing(false);
            right_.initSwing(false);
            recovery_state_ = RECOVERY_TURNOVER;
            break;

        case TIPPING_NONE:
            // 确认机体朝上，跳过翻身
            if (INS.zn[2] >= TIP_EXIT_Z)
                recovery_state_ = RECOVERY_YAW_FRONT;

            break;
    }
}
// 双腿同向旋转翻身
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
// 左右腿独立摆回
bool LegControl::swing(const ControlFrame &frame)
{
    left_.calcSwing(frame.phi);
    right_.calcSwing(frame.phi);

    return swingReady(frame);
}
// 双腿到达预备位置且机体姿态允许收腿
bool LegControl::swingReady(const ControlFrame &frame) const
{
    return left_.swingReady(frame.phi)
        && right_.swingReady(frame.phi)
        && fabsf(frame.phi) < 0.52f
        && fabsf(frame.roll) < 0.35f;
}
/**
 * @brief 收腿摆正并撑起车体
 * @param frame 机体状态
 * @param dt    控制周期 [s]
 * @return 满足平衡交接条件
 */
bool LegControl::drawBack(const ControlFrame &frame, float dt)
{
    // 收腿并将轮心摆到髋轴下方
    if (rise_ratio_ == 0.0f)
    {
        // 更新收腿目标
        target_.Lt -= REC_DRAW_V * dt;

        if (target_.Lt < LEG_LT_MIN) target_.Lt = LEG_LT_MIN;

        // 根据腿长计算收腿进度
        float s = (REC_LONG_LT - target_.Lt) / (REC_LONG_LT - LEG_LT_MIN);

        // 从预备角逐渐过渡到配平角
        float alpha_end = Balance_ThetaE(LEG_LT_MIN) + frame.phi;
        float alpha_ref = REC_SWING_ALPHA + s * (alpha_end - REC_SWING_ALPHA);

        // 双腿按各自路径收腿
        left_.calcDrawBack(target_.Lt, alpha_ref, alpha_end);
        right_.calcDrawBack(target_.Lt, alpha_ref, alpha_end);

        // 双腿到位，开始撑起车体
        if (target_.Lt == LEG_LT_MIN
            && left_.drawReady(frame.phi)
            && right_.drawReady(frame.phi)
            && standReady(frame))
        {
            target_.Lt = 155.0f;
            rise_ratio_ = 1.0f;
            stable_time_ = 0.0f;
        }

        return false;
    }

    // 保持配平腿角，加入重力补偿撑起车体
    holdRecoveryPose(frame);

    // 判断双轮是否承重
    bool left_load  = left_.wheelLoaded(frame.phi);
    bool right_load = right_.wheelLoaded(frame.phi);

    // 双轮承重且姿态满足平衡接管条件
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
