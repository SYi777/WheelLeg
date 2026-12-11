/**
 * @file    ladrc.c
 * @brief   通用云台线性自抗扰控制器（延迟对齐降阶离散 ESO + 限速线性 PD + 加速度前馈）。
 */
#include "ladrc.h"
#include <math.h>
#include <string.h>

#define LADRC_PI       3.14159265358979323846f
#define LADRC_TWO_PI   6.28318530717958647692f
#define LADRC_MAX_DT_S 0.01f

/* 把角度折叠到 [-pi, +pi]，用于 Yaw 循环轴取最短弧。 */
static float wrap_angle(float angle)
{
    float wrapped = fmodf(angle, LADRC_TWO_PI);
    // 超过半圈减一整圈，保证走最短弧
    if (wrapped > LADRC_PI)
    {
        wrapped = wrapped - LADRC_TWO_PI;
    }
    // 低于负半圈加一整圈，保证走最短弧
    if (wrapped < -LADRC_PI)
    {
        wrapped = wrapped + LADRC_TWO_PI;
    }
    return wrapped;
}

/* 对称限幅到 [-limit, +limit]。 */
static float clamp_sym(float value, float limit)
{
    // 超过正上限时钳位到正上限
    if (value > limit)
    {
        return limit;
    }
    // 低于负上限时钳位到负上限
    if (value < -limit)
    {
        return -limit;
    }
    return value;
}

/* 把控制输出推进延迟历史队列，u_hist[0] 始终保存最近一拍的实际输出。 */
static void push_u_history(ladrc_t *c, float u_now)
{
    for (uint8_t i = LADRC_MAX_DELAY_STEPS - 1U; i > 0U; --i)
    {
        c->u_hist[i] = c->u_hist[i - 1U];
    }
    c->u_hist[0] = u_now;
}

void LADRC_init(ladrc_t *c, float b0, float wc, float wo,
                float max_out, float max_dist_out, float max_speed,
                uint8_t u_delay_steps, uint8_t is_circle)
{
    memset(c, 0, sizeof(*c));
    c->b0 = b0;
    c->wc = wc;
    c->wo = wo;
    c->max_out = max_out;
    // 未单独指定扰动上限时，默认与电机输出上限一致
    if (max_dist_out > 0.0f)
    {
        c->max_dist_out = max_dist_out;
    }
    else
    {
        c->max_dist_out = max_out;
    }
    c->max_speed = max_speed;
    // 延迟拍数至少为 1 拍（上一拍实际生效输出）
    if (u_delay_steps < 1U)
    {
        c->u_delay_steps = 1U;
    }
    else
    {
        c->u_delay_steps = u_delay_steps;
    }
    c->is_circle = is_circle;
}

void LADRC_clear(ladrc_t *c, float gyro)
{
    c->z1 = gyro;
    // --- 以下为防御保护：防止清零时把 NaN 写进速度状态 ---
    if (!isfinite(c->z1))
    {
        c->z1 = 0.0f;
    }
    // --- 以上为防御保护 ---
    c->z2 = 0.0f;
    for (uint8_t i = 0U; i < LADRC_MAX_DELAY_STEPS; ++i)
    {
        c->u_hist[i] = 0.0f;
    }
    c->target_speed = 0.0f;
    c->pd_out = 0.0f;
    c->dist_out = 0.0f;
    c->out = 0.0f;
}

float LADRC_calc(ladrc_t *c, float ref, float ref_dot, float ref_ddot,
                 float angle, float gyro, float dt)
{
    // --- 以下为防御保护：防止调试器误填非正参数导致除零或反推 ---
    if (c->b0 <= 0.0f)
    {
        c->out = 0.0f;
        push_u_history(c, 0.0f);
        return 0.0f;
    }
    if (c->wc <= 0.0f)
    {
        c->out = 0.0f;
        push_u_history(c, 0.0f);
        return 0.0f;
    }
    if (c->wo <= 0.0f)
    {
        c->out = 0.0f;
        push_u_history(c, 0.0f);
        return 0.0f;
    }
    // --- 以上为防御保护 ---

    // 第一步：降阶离散 ESO——拿延迟对齐后真正生效的历史输出预测速度，和陀螺仪对账，估出总扰动 z2
    if (dt > 0.0f)
    {
        // --- 以下为防御保护：调试暂停导致 dt 过大时封顶，防止观测器一步跳飞 ---
        if (dt > LADRC_MAX_DT_S)
        {
            dt = LADRC_MAX_DT_S;
        }
        // --- 以上为防御保护 ---

        // 限制延迟拍数在有效范围内，避免调试器误改越界
        uint8_t delay_steps = c->u_delay_steps;
        if (delay_steps < 1U)
        {
            delay_steps = 1U;
        }
        if (delay_steps > LADRC_MAX_DELAY_STEPS)
        {
            delay_steps = LADRC_MAX_DELAY_STEPS;
        }
        float u_for_eso = c->u_hist[delay_steps - 1U];

        // 离散极点配置：lambda = exp(-wo * dt)，重极点全部落在 lambda 处
        float v_pred = c->z1 + (c->z2 + c->b0 * u_for_eso) * dt;
        float lambda = expf(-c->wo * dt);
        float one_minus_lambda = 1.0f - lambda;

        // 离散降阶 ESO 观测增益，随 dt 自适应更新
        float l1 = 1.0f - lambda * lambda;
        float l2 = (one_minus_lambda * one_minus_lambda) / dt;
        float v_err = gyro - v_pred;

        c->z1 = v_pred + l1 * v_err;
        c->z2 = c->z2 + l2 * v_err;

        // 计算允许 ESO 补偿的最大扰动出力，防止发弹后坐力等瞬时冲击把 z2 冲到满电压
        float dist_limit = c->max_out;
        if (c->max_dist_out > 0.0f)
        {
            if (c->max_dist_out < dist_limit)
            {
                dist_limit = c->max_dist_out;
            }
        }

        // --- 以下为防御保护：限制扰动估计不超过允许补偿能力，防发弹冲击或碰撞时跑飞 ---
        float max_dist_accel = dist_limit * c->b0;
        c->z2 = clamp_sym(c->z2, max_dist_accel);
        // --- 以上为防御保护 ---
    }

    // 第二步：算角度误差，循环轴做 ±pi 最短弧折叠
    float pos_err = ref - angle;
    if (c->is_circle != 0U)
    {
        pos_err = wrap_angle(pos_err);
    }

    // 第三步：临界阻尼线性 PD + 速度前馈 + 加速度前馈，大角度做限速保护
    float speed_target = 0.5f * c->wc * pos_err + ref_dot;
    if (c->max_speed > 0.0f)
    {
        speed_target = clamp_sym(speed_target, c->max_speed);
    }
    float accel_ff = ref_ddot;
    // --- 以下为防御保护：加速度前馈出现 NaN/Inf 时清零 ---
    if (!isfinite(accel_ff))
    {
        accel_ff = 0.0f;
    }
    // --- 以上为防御保护 ---
    float u0 = 2.0f * c->wc * (speed_target - gyro) + accel_ff;

    // 第四步：纠偏输出 + 反向抵消总扰动，最后按电机上限限幅
    float pd_out = u0 / c->b0;
    float dist_out = -c->z2 / c->b0;
    float out = clamp_sym(pd_out + dist_out, c->max_out);

    // --- 以下为防御保护：传感器或算术出现 NaN/Inf 时输出兜底清零 ---
    if (!isfinite(out))
    {
        out = 0.0f;
    }
    // --- 以上为防御保护 ---

    // 第五步：把限幅后的真实输出送入延迟队列，供后续 ESO 对账（天然抗饱和）
    push_u_history(c, out);
    c->target_speed = speed_target;
    c->pd_out = pd_out;
    c->dist_out = dist_out;
    c->out = out;
    return out;
}
