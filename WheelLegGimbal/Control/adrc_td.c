/**
 * @file    adrc_td.c
 * @brief   ADRC 跟踪微分器（TD）实现：视觉帧差估速 + 换板时间最优最速过渡。
 */
#include "adrc_td.h"
#include <math.h>
#include <string.h>

#define TD_PI              3.14159265358979323846f
#define TD_TWO_PI          6.28318530717958647692f
#define TD_FRAME_DT_MIN_MS 10U      /* 过滤极短连发帧，适配 ~64 Hz 视觉帧率 */
#define TD_FRAME_DT_MAX_MS 100U     /* 超过此间隔视为断帧或超时，清零估速 */
#define TD_TRAJ_FINISH_RAD 0.0009f  /* 约 0.05°，接近目标即交还常规 LADRC 精锁 */
#define TD_TRAJ_TIMEOUT_MS 400U     /* 过渡轨迹最长持续时间，超时直接交回目标角 */
#define TD_MAX_DT_MS       10U      /* 调试暂停恢复后的单步周期封顶 (ms) */
#define TD_FALLBACK_DT_MS  2U       /* 异常大步长时的回退控制周期 (ms) */

/* 把循环轴角度折叠到 [-pi, +pi]，保证跨圈取最短弧。 */
static float wrap_angle(float angle)
{
    float wrapped = fmodf(angle, TD_TWO_PI);
    // 超过半圈减一整圈
    if (wrapped > TD_PI)
    {
        wrapped = wrapped - TD_TWO_PI;
    }
    // 低于负半圈加一整圈
    if (wrapped < -TD_PI)
    {
        wrapped = wrapped + TD_TWO_PI;
    }
    return wrapped;
}

/* 对称限幅到 [-limit, +limit]。 */
static float clamp_sym(float value, float limit)
{
    // 超过正上限时钳位
    if (value > limit)
    {
        return limit;
    }
    // 低于负上限时钳位
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

/* 收到新视觉目标时，判断是否发生大跳变并触发最速过渡轨迹。 */
static void try_trigger_jump_traj(adrc_td_t *td, float new_angle, uint32_t now_ms,
                                  float actual_angle, float actual_speed)
{
    float angle_diff = wrap_angle(new_angle - td->traj_ref_angle);
    float jump = fabsf(angle_diff);
    // 跳变幅度小于阈值属于连续跟踪，不触发换板过渡
    if (jump < td->jump_rad)
    {
        return;
    }

    // 确认发生换板大跳变：刷新帧差基准并清零旧斜率速度，重记轨迹超时起点
    td->frame_angle = new_angle;
    td->frame_time_ms = now_ms;
    td->frame_speed = 0.0f;
    td->traj_start_ms = now_ms;

    // 已在执行过渡轨迹时，沿当前轨迹状态无缝改追最新目标
    if (td->traj_active != 0U)
    {
        return;
    }

    // 新启动一段最速过渡：从云台当前实际角度和当前转速平滑起步
    float start_speed = clamp_sym(actual_speed, td->max_speed);
    td->traj_angle = actual_angle;
    td->traj_speed = start_speed;
    td->traj_accel = 0.0f;
    td->traj_active = 1U;
}

void ADRC_TD_init(adrc_td_t *td, float ff_gain, float ff_speed_max,
                  float jump_rad, float max_accel, float max_speed)
{
    memset(td, 0, sizeof(*td));
    td->ff_gain = ff_gain;
    td->ff_speed_max = ff_speed_max;
    td->jump_rad = jump_rad;
    td->max_accel = max_accel;
    td->max_speed = max_speed;
}

void ADRC_TD_reset_traj(adrc_td_t *td, float ref_angle)
{
    td->traj_active = 0U;
    td->traj_speed = 0.0f;
    td->traj_accel = 0.0f;
    td->traj_ref_angle = ref_angle;
}

void ADRC_TD_reset(adrc_td_t *td, float ref_angle)
{
    td->frame_valid = 0U;
    td->frame_speed = 0.0f;
    td->ext_speed_valid = 0U;
    td->ext_speed = 0.0f;
    ADRC_TD_reset_traj(td, ref_angle);
}

void ADRC_TD_on_frame(adrc_td_t *td, float new_angle, uint32_t now_ms,
                      float actual_angle, float actual_speed)
{
    // --- 以下为防御保护：目标角无效时不参与估速或跳变判断 ---
    if (!isfinite(new_angle))
    {
        return;
    }
    // --- 以上为防御保护 ---

    // 首帧只建立基准角，不计算帧差速度
    if (td->frame_valid == 0U)
    {
        td->frame_angle = new_angle;
        td->frame_time_ms = now_ms;
        td->frame_speed = 0.0f;
        td->frame_valid = 1U;
        try_trigger_jump_traj(td, new_angle, now_ms, actual_angle, actual_speed);
        return;
    }

    uint32_t frame_dt_ms = now_ms - td->frame_time_ms;
    float angle_change = wrap_angle(new_angle - td->frame_angle);
    float abs_change = fabsf(angle_change);

    // 帧间隔过短不用于估速；但若已发生换板大跳变，必须同步刷新基准，防止下帧算出反号速度
    if (frame_dt_ms < TD_FRAME_DT_MIN_MS)
    {
        if (abs_change >= td->jump_rad)
        {
            td->frame_angle = new_angle;
            td->frame_time_ms = now_ms;
            td->frame_speed = 0.0f;
        }
        try_trigger_jump_traj(td, new_angle, now_ms, actual_angle, actual_speed);
        return;
    }

    // 帧间隔过长说明中间断过帧，重置基准并清零旧速度
    if (frame_dt_ms > TD_FRAME_DT_MAX_MS)
    {
        td->frame_angle = new_angle;
        td->frame_time_ms = now_ms;
        td->frame_speed = 0.0f;
        try_trigger_jump_traj(td, new_angle, now_ms, actual_angle, actual_speed);
        return;
    }

    float dt_sec = (float)frame_dt_ms * 0.001f;
    float speed = angle_change / dt_sec;
    // 超过连续跟踪速度上限视为切靶跳变，不加连续速度前馈
    if (fabsf(speed) > td->ff_speed_max)
    {
        speed = 0.0f;
    }

    td->frame_angle = new_angle;
    td->frame_time_ms = now_ms;
    td->frame_speed = speed;
    try_trigger_jump_traj(td, new_angle, now_ms, actual_angle, actual_speed);
}

void ADRC_TD_set_external_speed(adrc_td_t *td, float speed, float ref_angle)
{
    ADRC_TD_reset_traj(td, ref_angle);
    td->ext_speed = speed;
    td->ext_speed_valid = 1U;
}

void ADRC_TD_step(adrc_td_t *td, uint8_t active, float target_angle,
                  float actual_angle, uint32_t now_ms, uint32_t dt_ms,
                  adrc_td_out_t *out)
{
    // 1. 提取本拍基础速度前馈（优先外部波形精确速度，其次未超时的视觉帧差速度）
    float base_speed = 0.0f;
    if (td->ext_speed_valid != 0U)
    {
        base_speed = td->ext_speed;
        td->ext_speed_valid = 0U;
        td->ext_speed = 0.0f;
    }
    else if (active != 0U)
    {
        if (td->frame_valid != 0U)
        {
            uint32_t age_ms = now_ms - td->frame_time_ms;
            // 视觉帧未超时时沿用最近一帧估出的目标速度
            if (age_ms <= TD_FRAME_DT_MAX_MS)
            {
                base_speed = td->frame_speed;
            }
        }
    }

    // 2. 推进大跳变时间最优过渡轨迹（非自瞄模式下自动复位）
    td->traj_accel = 0.0f;
    if (active == 0U)
    {
        ADRC_TD_reset_traj(td, target_angle);
    }
    else if (td->traj_active == 0U)
    {
        // 非跳变期，轨迹基准角紧跟当前目标角，供下帧判断是否发生大跳变
        td->traj_ref_angle = target_angle;
    }
    else
    {
        uint32_t elapsed_ms = now_ms - td->traj_start_ms;
        // 过渡超时仍未到达时直接交还常规 LADRC
        if (elapsed_ms > TD_TRAJ_TIMEOUT_MS)
        {
            ADRC_TD_reset_traj(td, target_angle);
        }
        else if (dt_ms == 0U)
        {
            // 同毫秒重复调用时不推进轨迹，保持当前过渡位置
            td->traj_ref_angle = td->traj_angle;
        }
        else
        {
            uint32_t step_dt_ms = dt_ms;
            // 调试暂停恢复导致步长异常偏大时，回退为单拍步长
            if (step_dt_ms > TD_MAX_DT_MS)
            {
                step_dt_ms = TD_FALLBACK_DT_MS;
            }
            float dt = (float)step_dt_ms * 0.001f;

            // 按最速刹车曲线 v = sqrt(2 * a * dist) 算目标速度，并受最大角速度限幅
            float err_before = wrap_angle(target_angle - td->traj_angle);
            float distance = fabsf(err_before);
            float want_speed = sqrtf(2.0f * td->max_accel * distance);
            if (want_speed > td->max_speed)
            {
                want_speed = td->max_speed;
            }
            if (err_before < 0.0f)
            {
                want_speed = -want_speed;
            }

            // 限制单拍速度变化不超过 max_accel * dt，同步得到轨迹加速度前馈
            float max_change = td->max_accel * dt;
            float speed_change = clamp_sym(want_speed - td->traj_speed, max_change);
            td->traj_speed = td->traj_speed + speed_change;
            td->traj_accel = speed_change / dt;
            td->traj_angle = wrap_angle(td->traj_angle + td->traj_speed * dt);

            // 接近目标或这一步跨过目标时结束最速过渡，交还常规 LADRC 精锁
            float err_after = wrap_angle(target_angle - td->traj_angle);
            uint8_t finished = 0U;
            if (fabsf(err_after) < TD_TRAJ_FINISH_RAD)
            {
                finished = 1U;
            }
            if (err_before > 0.0f)
            {
                if (err_after < 0.0f)
                {
                    finished = 1U;
                }
            }
            if (err_before < 0.0f)
            {
                if (err_after > 0.0f)
                {
                    finished = 1U;
                }
            }

            if (finished != 0U)
            {
                ADRC_TD_reset_traj(td, target_angle);
            }
            else
            {
                td->traj_ref_angle = td->traj_angle;
            }
        }
    }

    // 3. 统一输出供 LADRC 消费的 (ref, ref_dot, ref_ddot)
    if (td->traj_active != 0U)
    {
        out->ref = td->traj_angle;
        out->ref_dot = td->traj_speed;
        out->ref_ddot = td->traj_accel;
        return;
    }

    float ref_dot = td->ff_gain * base_speed;
    float yaw_err = wrap_angle(target_angle - actual_angle);
    // 大角度切靶过程中，若新装甲板速度前馈与当前纠偏方向相反，暂时屏蔽避免拖慢切靶
    if (fabsf(yaw_err) >= td->jump_rad)
    {
        if (yaw_err * ref_dot < 0.0f)
        {
            ref_dot = 0.0f;
        }
    }

    out->ref = target_angle;
    out->ref_dot = ref_dot;
    out->ref_ddot = 0.0f;
}
