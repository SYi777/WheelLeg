/**
 * @file    gimbal_task.c
 * @brief   云台控制任务（2 ms 固定节拍，完整 ADRC 架构：TD 跟踪微分器 + 延迟对齐 LADRC）。
 *
 * 整个云台从反馈读取、模式/目标更新、TD+LADRC 控制、开火门控到 CAN 发送都在本文件按顺序完成，
 * 方便团队成员自顶向下一次读懂，也便于移植到其他车型。
 */
#include "gimbal_task.h"
#include "adrc_td.h"
#include "shoot_task.h"
#include "remote_control.h"
#include "CAN_recieve_send.h"
#include "INS_task.h"
#include "NX_communicate.h"
#include "robot_total_mode.h"
#include "cmsis_os.h"
#include "main.h"
#include <math.h>
#include <stddef.h>

// ===================== 云台核心参数（移植到新车型时只需改这里） =====================
#define GIMBAL_TASK_CTRL_TIME    2         // 控制周期 (ms)
#define GIMBAL_CTRL_DELAY_STEPS  3U        // 3 拍 = 6 ms，对齐 CAN/电调/IMU 硬件响应延迟
#define GIMBAL_GYRO_LPF_HZ       120.0f    // 陀螺角速度轻度低通 (Hz)，滤发弹机械冲击（0=关）

// 电机输出上限（GM6020 硬件电压协议范围 -25000 ~ +25000）
#define PITCH_VOLT_MAX_OUT       25000.0f
#define YAW_VOLT_MAX_OUT         25000.0f

// Yaw 轴 LADRC 核心参数（含义见 Control/ladrc.h）
#define YAW_LADRC_B0             0.0058f
#define YAW_LADRC_WC             38.0f
#define YAW_LADRC_WO             92.0f
#define YAW_LADRC_MAX_DIST_OUT   6500.0f   // 覆盖静摩擦与小陀螺扰动，抑制后坐力尖峰
#define YAW_LADRC_MAX_SPEED      8.0f      // 大角度切靶限速 (rad/s)

// Yaw 轴 TD（跟踪微分器）核心参数（含义见 Control/adrc_td.h）
#define YAW_TD_FF_GAIN           0.90f     // 连续斜坡速度前馈比例
#define YAW_TD_FF_SPEED_MAX      2.2f      // 连续估速上限，超过视为切靶跳变 (rad/s)
#define YAW_TD_JUMP_RAD          0.033f    // 约 1.89°，触发换板最速过渡的角度阈值
#define YAW_TD_MAX_ACCEL         56.0f     // 换板最速加减速上限 (rad/s^2)

// Pitch 轴 LADRC 核心参数
#define PITCH_LADRC_B0           0.010f
#define PITCH_LADRC_WC           26.0f
#define PITCH_LADRC_WO           80.0f
#define PITCH_LADRC_MAX_DIST_OUT 5500.0f   // 覆盖重力矩与静摩擦，抑制连发枪口弹跳
#define PITCH_LADRC_MAX_SPEED    5.0f

// 摇杆与鼠标灵敏度
#define YAW_RC_SEN               -0.000004f
#define PITCH_RC_SEN             -0.000005f
#define YAW_MOUSE_SEN            -0.000005f
#define PITCH_MOUSE_SEN          -0.000005f

// 编码器刻度、摇杆死区与滤波异常步长封顶
#define ECD_FULL_ROUND           8192
#define RC_DEADLINE              10
#define GIMBAL_LPF_MAX_DT_MS     10U
// ====================================================================================

// 云台双轴状态结构体
struct GimbalMotorCtrl_s PitchCtrl, YawCtrl;
static struct GimbalMotorCtrl_s *gimbalCtrl[2] = {&PitchCtrl, &YawCtrl};

// 模式与外部输入指针
static const enum RobotState_e *robotMode;
static enum RobotState_e lastMode;
static const RC_ctrl_t *rc_p;
extern volatile uint8_t rc_online;

// Yaw 轴 ADRC 跟踪微分器（统一负责视觉估速与换板最速过渡）
volatile fp32 yaw_ff_speed_gain = YAW_TD_FF_GAIN;
static adrc_td_t yaw_td;

// 陀螺仪欧拉角速度一阶低通状态
static uint8_t gyro_lpf_initialized;
static fp32 yaw_gyro_lpf_state;
static fp32 pitch_gyro_lpf_state;

static void initGimbalCtrl(void);
static void refreshAngleStates(void);
static void getControlAngles(void);
static void unitGimbal_calc(void);
static void updateFireGate(void);

/* 摇杆死区处理 */
static int16_t applyDeadband(int16_t input, int16_t deadband)
{
    if (input > deadband)
    {
        return input;
    }
    if (input < -deadband)
    {
        return input;
    }
    return 0;
}

/* 云台 2 ms 主控制任务：读取反馈 -> 更新目标 -> TD+LADRC 计算 -> 开火门控 -> CAN 输出 */
void gimbal_task(void const *pvParameters)
{
    (void)pvParameters;
    osDelay(500);

    initGimbalCtrl();
    robotMode = getRobotPresentMode();
    rc_p = get_remote_control_point();

    osDelay(500);

    lastMode = RobotState_e_Powerless;
    YawCtrl.nopowerflag = 0;
    PitchCtrl.nopowerflag = 0;
    YawCtrl.want_AbsoluteAngleCtrl = YawCtrl.nowAbsoluteAngle;
    PitchCtrl.want_AbsoluteAngleCtrl = PitchCtrl.nowAbsoluteAngle;

    const TickType_t periodTicks = pdMS_TO_TICKS(GIMBAL_TASK_CTRL_TIME);
    TickType_t lastWakeTick = xTaskGetTickCount();

    while (1)
    {
        // 1. 刷新姿态角和 IMU 欧拉角速度
        refreshAngleStates();

        // 2. 更新遥控器 / 鼠标 / 视觉目标角度
        getControlAngles();

        // 3. 计算双轴 TD + LADRC 控制量
        unitGimbal_calc();

        // 4. 按限幅后的目标角更新自瞄开火门控
        updateFireGate();

        // 5. 下发 CAN1 云台电机指令（轮腿拨弹2006已迁至CAN2，由shoot_task发送）
        CAN_cmd_gimbal(YawCtrl.Volt_out, PitchCtrl.Volt_out, 0, 0);

        // --- 以下为防御保护：任务超期时重新对齐节拍，防止 vTaskDelayUntil 连续追赶 ---
        const TickType_t nowTick = xTaskGetTickCount();
        if ((TickType_t)(nowTick - lastWakeTick) >= periodTicks)
        {
            lastWakeTick = nowTick;
        }
        // --- 以上为防御保护 ---
        vTaskDelayUntil(&lastWakeTick, periodTicks);
    }
}

/* 初始化云台传感器指针、双轴 LADRC 与 Yaw 跟踪微分器 TD */
static void initGimbalCtrl(void)
{
    YawCtrl.AnglePoint = &(get_INS()->Yaw);
    PitchCtrl.AnglePoint = &(get_INS()->Pitch);
    YawCtrl.ECDPoint = &(get_yaw_gimbal_motor_measure_point()->ecd);
    PitchCtrl.ECDPoint = &(get_pitch_gimbal_motor_measure_point()->ecd);

    LADRC_init(&YawCtrl.ladrc,
               YAW_LADRC_B0, YAW_LADRC_WC, YAW_LADRC_WO,
               YAW_VOLT_MAX_OUT, YAW_LADRC_MAX_DIST_OUT, YAW_LADRC_MAX_SPEED,
               GIMBAL_CTRL_DELAY_STEPS, 1U);

    LADRC_init(&PitchCtrl.ladrc,
               PITCH_LADRC_B0, PITCH_LADRC_WC, PITCH_LADRC_WO,
               PITCH_VOLT_MAX_OUT, PITCH_LADRC_MAX_DIST_OUT, PITCH_LADRC_MAX_SPEED,
               GIMBAL_CTRL_DELAY_STEPS, 0U);

    ADRC_TD_init(&yaw_td,
                 YAW_TD_FF_GAIN, YAW_TD_FF_SPEED_MAX,
                 YAW_TD_JUMP_RAD, YAW_TD_MAX_ACCEL, YAW_LADRC_MAX_SPEED);

    gyro_lpf_initialized = 0U;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        gimbalCtrl[i]->nopowerflag = 0;
        gimbalCtrl[i]->nowAbsoluteAngle = *(gimbalCtrl[i]->AnglePoint);
        gimbalCtrl[i]->nowTime = xTaskGetTickCount();
        gimbalCtrl[i]->want_AbsoluteAngleCtrl = gimbalCtrl[i]->nowAbsoluteAngle;
    }

    ADRC_TD_reset(&yaw_td, YawCtrl.want_AbsoluteAngleCtrl);
}

/* 读取同一帧 INS 姿态角和陀螺仪角速度，投影成真正的欧拉角速度 (rad/s) */
static void refreshAngleStates(void)
{
    fp32 insYaw, insPitch, insRoll;
    fp32 gyroX, gyroY, gyroZ;

    // 一次拷贝同一帧角度与去零偏后的陀螺仪数据，避免被 1 kHz INS 任务打断撕裂
    uint32_t irqKey = __get_PRIMASK();
    __disable_irq();
    insYaw = INS.Yaw;
    insPitch = INS.Pitch;
    insRoll = INS.Roll;
    gyroX = QEKF_INS.Gyro[0];
    gyroY = QEKF_INS.Gyro[1];
    gyroZ = QEKF_INS.Gyro[2];
    __set_PRIMASK(irqKey);

    uint32_t nowTick = xTaskGetTickCount();

    // 更新 Pitch 和 Yaw 的当前角度与时间戳
    PitchCtrl.lastAbsoluteAngle = PitchCtrl.nowAbsoluteAngle;
    PitchCtrl.lastTime = PitchCtrl.nowTime;
    PitchCtrl.nowAbsoluteAngle = insPitch;
    PitchCtrl.nowTime = nowTick;

    YawCtrl.lastAbsoluteAngle = YawCtrl.nowAbsoluteAngle;
    YawCtrl.lastTime = YawCtrl.nowTime;
    YawCtrl.nowAbsoluteAngle = insYaw;
    YawCtrl.nowTime = nowTick;

    // 按 Z(Yaw)-Y(Roll)-X(Pitch) 欧拉角定义，把机体系陀螺角速度投影为欧拉角速度
    fp32 cosRoll = cosf(insRoll);
    // --- 以下为防御保护：翻滚角接近正负 90° 时避免除零 ---
    if (fabsf(cosRoll) < 0.1f)
    {
        gyro_lpf_initialized = 0U;
        YawCtrl.radspeed = 0.0f;
        PitchCtrl.radspeed = 0.0f;
        return;
    }
    // --- 以上为防御保护 ---

    fp32 yawSpeed = (sinf(insPitch) * gyroY + cosf(insPitch) * gyroZ) / cosRoll;
    fp32 pitchSpeed = gyroX + sinf(insRoll) * yawSpeed;

    // --- 以下为防御保护：IMU 出现 NaN/Inf 时速度清零 ---
    if (!isfinite(yawSpeed))
    {
        yawSpeed = 0.0f;
    }
    if (!isfinite(pitchSpeed))
    {
        pitchSpeed = 0.0f;
    }
    // --- 以上为防御保护 ---

    // 对陀螺仪角速度做轻度一阶低通，削弱连发瞬间的高频机械震动尖峰
    if (GIMBAL_GYRO_LPF_HZ > 0.0f)
    {
        uint32_t dtMs = nowTick - YawCtrl.lastTime;
        uint8_t resetFilter = 0U;
        // 首拍、同毫秒重复调用或长时间停顿后，直接对齐当前值不带入旧滤波记忆
        if (gyro_lpf_initialized == 0U)
        {
            resetFilter = 1U;
        }
        if (dtMs == 0U)
        {
            resetFilter = 1U;
        }
        if (dtMs > GIMBAL_LPF_MAX_DT_MS)
        {
            resetFilter = 1U;
        }

        if (resetFilter != 0U)
        {
            yaw_gyro_lpf_state = yawSpeed;
            pitch_gyro_lpf_state = pitchSpeed;
            gyro_lpf_initialized = 1U;
        }
        else
        {
            fp32 dtSec = (fp32)dtMs * 0.001f;
            fp32 tauSec = 1.0f / (2.0f * PI * GIMBAL_GYRO_LPF_HZ);
            fp32 alpha = dtSec / (tauSec + dtSec);
            yaw_gyro_lpf_state = yaw_gyro_lpf_state + alpha * (yawSpeed - yaw_gyro_lpf_state);
            pitch_gyro_lpf_state = pitch_gyro_lpf_state + alpha * (pitchSpeed - pitch_gyro_lpf_state);
        }

        YawCtrl.radspeed = yaw_gyro_lpf_state;
        PitchCtrl.radspeed = pitch_gyro_lpf_state;
    }
    else
    {
        YawCtrl.radspeed = yawSpeed;
        PitchCtrl.radspeed = pitchSpeed;
    }
}

/* 更新目标角度：处理无力、手动（遥控+鼠标）和自瞄（视觉+串口模拟） */
static void getControlAngles(void)
{
    CAN_Send_to_MCU frame;
    uint8_t frame_source;
    static uint8_t auto_control_active;

    uint8_t automatic = 0U;
    if (robotIsAuto())
    {
        automatic = 1U;
    }
    if (rc_p->rc.s[1] == 2)
    {
        automatic = 1U;
    }

    // 退出自瞄、遥控掉线或进入无力时，切回 CAN 视觉源并清空测试/TD 状态
    uint8_t shouldClearAuto = 0U;
    if (automatic == 0U)
    {
        shouldClearAuto = 1U;
    }
    if (rc_online == 0U)
    {
        shouldClearAuto = 1U;
    }
    if (*robotMode == RobotState_e_Powerless)
    {
        shouldClearAuto = 1U;
    }
    if (shouldClearAuto != 0U)
    {
        auto_control_active = 0U;
        NX_SelectSource(NX_SOURCE_CAN);
        gimbal_yaw_clear_vision();
    }

    int16_t yaw_channel = applyDeadband(rc_p->rc.ch[0], RC_DEADLINE);
    int16_t pitch_channel = applyDeadband(rc_p->rc.ch[1], RC_DEADLINE);

    // 1. 无力模式：置标志后直接返回，电机输出清零
    if (*robotMode == RobotState_e_Powerless)
    {
        YawCtrl.nopowerflag = 1;
        PitchCtrl.nopowerflag = 1;
        lastMode = *robotMode;
        return;
    }

    YawCtrl.nopowerflag = 0;
    PitchCtrl.nopowerflag = 0;

    // 刚从无力恢复上电：目标对齐到当前实际角度，避免猛跳
    if (lastMode == RobotState_e_Powerless)
    {
        PitchCtrl.want_AbsoluteAngleCtrl = PitchCtrl.nowAbsoluteAngle;
        YawCtrl.want_AbsoluteAngleCtrl = YawCtrl.nowAbsoluteAngle;
    }

    // 2. 自动瞄准模式
    uint8_t autoOnline = 0U;
    if (automatic != 0U)
    {
        if (rc_online != 0U)
        {
            autoOnline = 1U;
        }
    }
    if (autoOnline != 0U)
    {
        // 刚切入自瞄：先丢掉积压的旧帧，锁在当前位置，等新帧到来再接管
        if (auto_control_active == 0U)
        {
            NX_TakeControlFrame(&frame, &frame_source);
            YawCtrl.want_AbsoluteAngleCtrl = YawCtrl.nowAbsoluteAngle;
            PitchCtrl.want_AbsoluteAngleCtrl = PitchCtrl.nowAbsoluteAngle;
            gimbal_yaw_clear_vision();
            auto_control_active = 1U;
        }

        // 收到视觉新帧：更新双轴绝对目标、记录开火门控帧并送入 Yaw TD
        if (NX_TakeControlFrame(&frame, &frame_source))
        {
            shoot_record_fire_frame(&frame, frame_source, PitchCtrl.nowTime);

            fp32 targetPitch = -(fp32)frame.pitch * 3.1415926f / 32767.0f;
            fp32 targetYaw = (fp32)frame.yaw * 3.1415926f / 32767.0f;
            PitchCtrl.want_AbsoluteAngleCtrl = targetPitch;
            YawCtrl.want_AbsoluteAngleCtrl = targetYaw;

            gimbal_yaw_new_frame(targetYaw);
        }
    }
    // 3. 手动控制模式（遥控器摇杆 + 鼠标累加）
    else
    {
        PitchCtrl.want_AbsoluteAngleCtrl +=
            1 * pitch_channel * PITCH_RC_SEN
            - 10 * rc_p->mouse.y * PITCH_MOUSE_SEN;

        YawCtrl.want_AbsoluteAngleCtrl +=
            5 * yaw_channel * YAW_RC_SEN
            + 20 * rc_p->mouse.x * YAW_MOUSE_SEN;

        YawCtrl.want_AbsoluteAngleCtrl = radFormat(YawCtrl.want_AbsoluteAngleCtrl);
    }

    lastMode = *robotMode;
}

/* 双轴核心控制计算：Pitch 软限位 + Yaw(TD+LADRC) + Pitch(LADRC) */
static void unitGimbal_calc(void)
{
    // 1. Pitch 轴软限位
    if (PitchCtrl.want_AbsoluteAngleCtrl > PITCH_MAX_ANGLE)
    {
        PitchCtrl.want_AbsoluteAngleCtrl = PITCH_MAX_ANGLE;
    }
    else if (PitchCtrl.want_AbsoluteAngleCtrl < PITCH_MIN_ANGLE)
    {
        PitchCtrl.want_AbsoluteAngleCtrl = PITCH_MIN_ANGLE;
    }

    // 2. Yaw 轴控制（无力或遥控掉线时清零并复位 ESO/TD，正常走 TD -> LADRC）
    uint8_t yawDisabled = 0U;
    if (YawCtrl.nopowerflag != 0U)
    {
        yawDisabled = 1U;
    }
    if (rc_online == 0U)
    {
        yawDisabled = 1U;
    }

    if (yawDisabled != 0U)
    {
        LADRC_clear(&YawCtrl.ladrc, YawCtrl.radspeed);
        ADRC_TD_reset_traj(&yaw_td, YawCtrl.want_AbsoluteAngleCtrl);
        YawCtrl.Volt_out = 0;
    }
    else
    {
        uint8_t automatic = gimbal_serial_control_enabled();
        uint32_t yawDtMs = YawCtrl.nowTime - YawCtrl.lastTime;
        fp32 yawDt = (fp32)yawDtMs * 0.001f;

        // 同步在线调参变量，由 TD 统一给出本拍参考角、参考速度和参考加速度
        adrc_td_out_t tdOut;
        yaw_td.ff_gain = yaw_ff_speed_gain;
        ADRC_TD_step(&yaw_td, automatic,
                     YawCtrl.want_AbsoluteAngleCtrl, YawCtrl.nowAbsoluteAngle,
                     YawCtrl.nowTime, yawDtMs, &tdOut);

        fp32 yawOut = LADRC_calc(&YawCtrl.ladrc,
                                 tdOut.ref, tdOut.ref_dot, tdOut.ref_ddot,
                                 YawCtrl.nowAbsoluteAngle, YawCtrl.radspeed, yawDt);
        YawCtrl.Volt_out = (int16_t)yawOut;
    }

    // 3. Pitch 轴控制（无力或遥控掉线时清零并复位 ESO，正常走纯 LADRC 且方向取反）
    uint8_t pitchDisabled = 0U;
    if (PitchCtrl.nopowerflag != 0U)
    {
        pitchDisabled = 1U;
    }
    if (rc_online == 0U)
    {
        pitchDisabled = 1U;
    }

    if (pitchDisabled != 0U)
    {
        LADRC_clear(&PitchCtrl.ladrc, PitchCtrl.radspeed);
        PitchCtrl.Volt_out = 0;
    }
    else
    {
        fp32 pitchDt = (fp32)(PitchCtrl.nowTime - PitchCtrl.lastTime) * 0.001f;
        fp32 pitchOut = LADRC_calc(&PitchCtrl.ladrc,
                                   PitchCtrl.want_AbsoluteAngleCtrl, 0.0f, 0.0f,
                                   PitchCtrl.nowAbsoluteAngle, PitchCtrl.radspeed, pitchDt);
        PitchCtrl.Volt_out = (int16_t)(-pitchOut);
    }
}

/* 提交限幅后的目标角和实测角，每 2 ms 更新自瞄开火门控 */
static void updateFireGate(void)
{
    shoot_fire_input_t input;
    input.now_ms = PitchCtrl.nowTime;
    input.automatic = robotIsAuto();
    input.remote_online = rc_online;
    input.pitch_powerless = PitchCtrl.nopowerflag;
    input.yaw_target_rad = YawCtrl.want_AbsoluteAngleCtrl;
    input.yaw_actual_rad = YawCtrl.nowAbsoluteAngle;
    input.pitch_target_rad = PitchCtrl.want_AbsoluteAngleCtrl;
    input.pitch_actual_rad = PitchCtrl.nowAbsoluteAngle;
    shoot_update_fire_gate(&input);
}

/* ===================== Yaw TD 对外桥接接口（供视觉自瞄调用） ===================== */

void gimbal_yaw_clear_vision(void)
{
    ADRC_TD_reset(&yaw_td, YawCtrl.want_AbsoluteAngleCtrl);
}

void gimbal_yaw_new_frame(fp32 angle)
{
    ADRC_TD_on_frame(&yaw_td, angle, YawCtrl.nowTime,
                     YawCtrl.nowAbsoluteAngle, YawCtrl.radspeed);
}

/* ===================== 常用角度工具与对外查询接口 ===================== */

fp32 radFormat(fp32 rawAngle)
{
    while (rawAngle > PI)
    {
        rawAngle -= (2.0f * PI);
    }
    while (rawAngle < (-PI))
    {
        rawAngle += (2.0f * PI);
    }
    return rawAngle;
}

fp32 ECD2Rad(uint16_t ecd)
{
    return ((fp32)ecd) * (2.0f * PI) / ECD_FULL_ROUND - PI;
}

uint8_t gimbal_serial_control_enabled(void)
{
    if (rc_online == 0U)
    {
        return 0U;
    }
    if (robotMode == NULL)
    {
        return 0U;
    }
    if (rc_p == NULL)
    {
        return 0U;
    }
    if (*robotMode == RobotState_e_Powerless)
    {
        return 0U;
    }
    if (robotIsAuto())
    {
        return 1U;
    }
    if (rc_p->rc.s[1] == 2)
    {
        return 1U;
    }
    return 0U;
}

const struct GimbalMotorCtrl_s *get_wantedyaw_point(void)
{
    return &YawCtrl;
}

const struct GimbalMotorCtrl_s *get_wantedpitch_point(void)
{
    return &PitchCtrl;
}

fp32 get_yaw_current_angle(void)
{
    return YawCtrl.nowAbsoluteAngle;
}

fp32 get_yaw_current_speed(void)
{
    return YawCtrl.radspeed;
}

fp32 get_pitch_current_angle(void)
{
    return PitchCtrl.nowAbsoluteAngle;
}

fp32 get_pitch_current_speed(void)
{
    return PitchCtrl.radspeed;
}
