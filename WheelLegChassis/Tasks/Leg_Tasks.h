/**
*@file Leg_Tasks.h
*@brief 双腿控制任务接口
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026/9/30
**/
#ifndef __LEG_TASKS_H
#define __LEG_TASKS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// 自救腿长控制
#define REC_LEN_KP          8.0f   // 腿长位置环 [1/s]
#define REC_LEN_KD         0.15f   // 伸缩速度环 [N/(mm/s)]
#define REC_LEN_SPEED     150.0f   // 最大目标伸缩速度 [mm/s]
#define REC_FORCE_MAX      120.0f  // 单腿径向力限幅 [N]

// 自救摆腿控制
#define REC_ROT_KP         12.0f   // 角速度环 [N*m/(rad/s)]
#define REC_ROT_SPEED     800.0f   // 最大目标切向速度 [mm/s]
#define REC_TP_MAX         30.0f   // 虚拟髋力矩限幅 [N*m]

// 自救完成姿态
#define REC_LONG_LT       370.0f   // 翻身及摆腿长度 [mm]
#define REC_SWING_ALPHA    1.26f   // 预备腿角 [rad]，待标定

// 自救旋转
#define REC_ANGLE_KP        4.0f   // 腿角位置环
#define REC_TURN_W          2.0f   // 翻身及绕顶角速度 [rad/s]
#define REC_SYNC_KP         2.0f   // 双腿同步修正

// 收腿轨迹
#define REC_DRAW_V        120.0f   // 向 LEG_LT_MIN 收腿的参考速度 [mm/s]

// 动作完成条件
#define REC_LT_ERR         10.0f   // 腿长允许误差 [mm]
#define REC_ANGLE_ERR      0.10f   // 腿角允许误差 [rad]
#define REC_BODY_ERR       0.15f   // 机身允许倾角 [rad]
#define REC_BODY_W          0.5f   // 机身允许角速度 [rad/s]
#define REC_STABLE_TIME    0.10f   // 回正确认时间 [s]

// 1 ms 双腿控制任务
void Leg_task(void *argument);

// 检查平衡所需的电机反馈和双腿几何
bool Leg_MotorsReady(void);

// 判断自救流程是否完成
bool Leg_RecoveryFinished(void);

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

#ifdef __cplusplus
}
#endif

#endif
