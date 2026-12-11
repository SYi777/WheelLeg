#include "slip_detect.h"
#include "kalman_filter.h"
#include "balance.h"
#include "VMC.h"
#include "INS_task.h"
#include "3508_CtrlApplications.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "dwt.h"
#include <math.h>
#include <string.h>

// IMU 轴与车前方向的关系尚未实测；校准前状态码只作诊断参考
#define SLIP_IMU_AXIS        1U       // MotionAccel_b 的候选前向轴：0 或 1
#define SLIP_IMU_SIGN        1.0f     // 候选前向符号：+1 或 -1
#define SLIP_PERIOD_MS       3U       // 滤波任务周期 [ms]
#define SLIP_WHEEL_R         0.0025f  // 正常轮速观测方差 [(m/s)^2]
#define SLIP_REJECT_R        100.0f   // 轮速不可信时的观测方差 [(m/s)^2]
#define SLIP_RESIDUAL        0.15f    // 最小轮速残差阈值 [m/s]
#define SLIP_NIS             9.0f     // 归一化残差平方阈值
#define SLIP_MAX_LEG_V       30.0f    // 腿长变化速度门限 [mm/s]
#define SLIP_MAX_LEG_W       0.20f    // 机体系腿角速度门限 [rad/s]
#define SLIP_MAX_PITCH_W     0.20f    // 机身俯仰角速度门限 [rad/s]
#define SLIP_CONFIRM_S       0.030f   // 残差持续超限后报疑似打滑 [s]
#define SLIP_CLEAR_S         0.100f   // 残差持续正常后清除疑似状态 [s]
#define SLIP_MAX_FB_AGE_MS   20U      // 轮电机反馈最大允许间隔 [ms]

volatile slip_detect_diag_t slip_detect_diag; // 对外发布的诊断快照
volatile slip_motion_t slip_motion;           // 平衡控制读取的整车前向运动状态
extern vmc_t vmc_left_s, vmc_right_s;
static KalmanFilter_t kf;                    // 二状态 KF，仅由本任务更新
static float bad_time_s, good_time_s;        // 超限/正常持续时间 [s]
static uint8_t initialized;                  // 当前有效观测段是否完成初始化
static float motion_abs_x, motion_origin_x;  // 最近发布的积分位移及控制原点 [m]

// 一次读取到的 IMU、轮电机与双腿状态
typedef struct {
    INS_t ins;                               // 去重力加速度、陀螺仪等
    float rpm_l, rpm_r;                     // 左右轮转子反馈 [RPM]
    float leg_v_l, leg_v_r;                 // 左右腿长度变化速度 [mm/s]
    float leg_w_l, leg_w_r;                 // 左右腿机体系角速度 [rad/s]
    uint8_t valid;                          // 双腿 FK 有效且双轮反馈未超时
} slip_sample_t;

// 初始化状态 [前向速度, 前向加速度]，观测 [轮速, IMU 加速度]
static void initFilter(void)
{
    memset(&kf, 0, sizeof(kf));
    Kalman_Filter_Init(&kf, 2, 0, 2);
    kf.F_data[0] = kf.F_data[3] = 1.0f;
    kf.H_data[0] = kf.H_data[3] = 1.0f;
    kf.P_data[0] = 0.01f;
    kf.P_data[3] = 0.25f;
    kf.Q_data[0] = 0.0004f;
    kf.Q_data[3] = 0.04f;
    kf.R_data[0] = SLIP_WHEEL_R;
    kf.R_data[3] = 0.25f;
    kf.StateMinVariance[0] = 0.0001f;
    kf.StateMinVariance[1] = 0.001f;
}

// 同一临界区取 IMU、轮反馈和腿速度
static void readSample(slip_sample_t *s)
{
    uint32_t now = HAL_GetTick();
    taskENTER_CRITICAL();
    s->ins = INS;
    s->rpm_l = (float)motor_measure_L.speed_rpm;
    s->rpm_r = (float)motor_measure_R.speed_rpm;
    s->leg_v_l = vmc_left_s.dLt;
    s->leg_v_r = vmc_right_s.dLt;
    s->leg_w_l = vmc_left_s.dtheta_b;
    s->leg_w_r = vmc_right_s.dtheta_b;
    s->valid = (uint8_t)(vmc_left_s.fk_s.fk.status == FK_OK &&
                         vmc_right_s.fk_s.fk.status == FK_OK &&
                         now - wheel_drive_diag.last_fb_tick[0] <= SLIP_MAX_FB_AGE_MS &&
                         now - wheel_drive_diag.last_fb_tick[1] <= SLIP_MAX_FB_AGE_MS);
    taskEXIT_CRITICAL();
}

// 腿或机身快速转动时，当前轮速还不能直接代表 IMU 所在点的速度
static uint8_t measurementReady(const slip_sample_t *s)
{
    return s->valid &&
           fabsf(s->leg_v_l) < SLIP_MAX_LEG_V &&
           fabsf(s->leg_v_r) < SLIP_MAX_LEG_V &&
           fabsf(s->leg_w_l) < SLIP_MAX_LEG_W &&
           fabsf(s->leg_w_r) < SLIP_MAX_LEG_W &&
           fabsf(s->ins.Gyro[PITCH_GYRO_AXIS]) < SLIP_MAX_PITCH_W;
}

/**
 * @brief  更新 IMU 与轮速的融合状态及打滑残差
 * @param  s   同周期采样数据
 * @param  dt  采样间隔 [s]
 * @return 无
 */
static void updateFilter(const slip_sample_t *s, float dt)
{
    float vl = Balance_WheelVelocity(s->rpm_l, -1.0f); // 左轮反馈正转对应车后
    float vr = Balance_WheelVelocity(s->rpm_r, +1.0f); // 右轮反馈正转对应车前
    float vw = 0.5f * (vl + vr);
    float ai = SLIP_IMU_SIGN * s->ins.MotionAccel_b[SLIP_IMU_AXIS];
    uint8_t ready = measurementReady(s);

    slip_detect_diag.dt_s = dt;
    slip_detect_diag.tick_ms = HAL_GetTick();
    slip_detect_diag.wheel_v_m_s = vw;
    slip_detect_diag.imu_a_m_s2 = ai;
    slip_detect_diag.wheel_x_m += vw * dt;

    if (!ready) {
        initialized = 0U;
        bad_time_s = good_time_s = 0.0f;
        slip_detect_diag.state = SLIP_UNKNOWN;
        slip_detect_diag.residual_m_s = 0.0f;
        slip_detect_diag.nis = 0.0f;
        slip_detect_diag.est_v_m_s = vw;
        slip_detect_diag.est_a_m_s2 = ai;
        slip_detect_diag.est_x_m += vw * dt;
        return;
    }

    if (!initialized) {
        kf.xhat_data[0] = vw;
        kf.xhat_data[1] = ai;
        kf.P_data[0] = 0.01f;
        kf.P_data[1] = kf.P_data[2] = 0.0f;
        kf.P_data[3] = 0.25f;
        initialized = 1U;
        slip_detect_diag.state = SLIP_UNKNOWN;
        slip_detect_diag.est_v_m_s = vw;
        slip_detect_diag.est_a_m_s2 = ai;
        slip_detect_diag.est_x_m += vw * dt;
        return;
    }
    kf.F_data[1] = dt;
    kf.Q_data[0] = 0.0004f * dt / 0.003f;
    kf.Q_data[3] = 0.04f * dt / 0.003f;

    // 先计算更新前的残差，再决定是否降低轮速观测权重
    float predicted_v = kf.xhat_data[0] + dt * kf.xhat_data[1];
    float predicted_p = kf.P_data[0] + 2.0f * dt * kf.P_data[1] +
                        dt * dt * kf.P_data[3] + kf.Q_data[0];
    float residual = vw - predicted_v;
    float nis = residual * residual / (predicted_p + SLIP_WHEEL_R);
    uint8_t bad = ready && fabsf(residual) > SLIP_RESIDUAL && nis > SLIP_NIS;

    if (bad) {
        bad_time_s += dt;
        good_time_s = 0.0f;
        if (bad_time_s >= SLIP_CONFIRM_S) slip_detect_diag.state = SLIP_SUSPECT;
    } else {
        bad_time_s = 0.0f;
        good_time_s += dt;
        if (good_time_s >= SLIP_CLEAR_S) slip_detect_diag.state = SLIP_NORMAL;
    }

    kf.R_data[0] = bad ? SLIP_REJECT_R : SLIP_WHEEL_R;
    kf.MeasuredVector[0] = vw;
    kf.MeasuredVector[1] = ai;
    Kalman_Filter_Update(&kf);

    slip_detect_diag.est_v_m_s = kf.FilteredValue[0];
    slip_detect_diag.est_a_m_s2 = kf.FilteredValue[1];
    slip_detect_diag.est_x_m += kf.FilteredValue[0] * dt;
    slip_detect_diag.residual_m_s = residual;
    slip_detect_diag.nis = nis;
}

/**
 * @brief  发布一帧前向运动状态
 * @param  s  本周期轮速采样
 * @return 无
 */
static void publishMotion(const slip_sample_t *s)
{
    float vl = Balance_WheelVelocity(s->rpm_l, -1.0f); // 左轮取反, 车前为正
    float vr = Balance_WheelVelocity(s->rpm_r, +1.0f); // 右轮保持原符号
#if SLIP_USE_KF
    float x = slip_detect_diag.est_x_m;
    float v = slip_detect_diag.est_v_m_s;
#else
    float x = slip_detect_diag.wheel_x_m;
    float v = slip_detect_diag.wheel_v_m_s;
#endif

    taskENTER_CRITICAL();
    motion_abs_x = x;
    slip_motion.x = x - motion_origin_x;
    slip_motion.v = v;
    slip_motion.vL = vl;
    slip_motion.vR = vr;
    slip_motion.tick_ms = slip_detect_diag.tick_ms;
    taskEXIT_CRITICAL();
}

/**
 * @brief  将当前车轮位置设为控制位移原点
 * @return 无
 */
void SlipDetect_ResetOrigin(void)
{
    taskENTER_CRITICAL();
    motion_origin_x = motion_abs_x;
    slip_motion.x = 0.0f;
    taskEXIT_CRITICAL();
}

/**
 * @brief  每 3 ms 更新一次 IMU 与轮速融合诊断
 * @param  argument  未使用
 * @return 无
 */
void SlipDetect_task(void *argument)
{
    (void)argument;
    osDelay(500);
    initFilter();
    uint32_t next_wake = osKernelGetTickCount();
    uint32_t dwt_last = 0U;
    (void)DWT_GetDeltaT(&dwt_last);

    while (1) {
        slip_sample_t sample;
        float dt = DWT_GetDeltaT(&dwt_last);
        if (dt <= 0.0f || dt > 0.03f) dt = 0.003f;
        readSample(&sample);
        updateFilter(&sample, dt);
        publishMotion(&sample);
        next_wake += SLIP_PERIOD_MS;
        if ((int32_t)(next_wake - osKernelGetTickCount()) <= 0)
            next_wake = osKernelGetTickCount() + SLIP_PERIOD_MS;
        osDelayUntil(next_wake);
    }
}


