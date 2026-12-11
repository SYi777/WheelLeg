#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "struct_typedef.h"
#include "ladrc.h"

#ifndef PI
#define PI 3.14159265354f
#endif

// Pitch 轴软件角度限幅 (rad)
#define PITCH_MAX_ANGLE  0.7f   // 约 +40.11°
#define PITCH_MIN_ANGLE -0.31f  // 约 -17.76°

/* 单轴云台控制结构体（角度单位 rad，角速度单位 rad/s，时间单位 ms）。 */
struct GimbalMotorCtrl_s
{
    const fp32 *AnglePoint;
    fp32 nowAbsoluteAngle;
    fp32 lastAbsoluteAngle;
    uint32_t nowTime;
    uint32_t lastTime;
    fp32 radspeed;               // IMU 欧拉角速度 (rad/s)
    fp32 want_AbsoluteAngleCtrl; // 目标绝对角度 (rad)

    const uint16_t *ECDPoint;    // 编码器指针

    ladrc_t ladrc;               // 线性自抗扰LADRC参数结构体

    int16_t Volt_out;            // 最终发给电机的控制指令
    uint8_t nopowerflag;         // 1 表示无力模式
};

extern struct GimbalMotorCtrl_s PitchCtrl, YawCtrl;
extern volatile fp32 yaw_ff_speed_gain;

void gimbal_task(void const *pvParameters);
fp32 radFormat(fp32 rawAngle);
fp32 ECD2Rad(uint16_t ecd);

const struct GimbalMotorCtrl_s *get_wantedyaw_point(void);
const struct GimbalMotorCtrl_s *get_wantedpitch_point(void);
fp32 get_yaw_current_angle(void);
fp32 get_yaw_current_speed(void);
fp32 get_pitch_current_angle(void);
fp32 get_pitch_current_speed(void);

/* 视觉自瞄辅助接口 */
uint8_t gimbal_serial_control_enabled(void);
void gimbal_yaw_clear_vision(void);
void gimbal_yaw_new_frame(fp32 angle);

#endif
