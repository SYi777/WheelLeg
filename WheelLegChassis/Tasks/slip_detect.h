#ifndef __SLIP_DETECT_H
#define __SLIP_DETECT_H

#include <stdint.h>

// 0: 双轮平均速度积分; 1: KF 融合速度积分 (IMU 前向轴标定后再启用)
#define SLIP_USE_KF 	1U

// 整车前向运动状态, SlipDetect_task 唯一更新, 左右腿使用同一份 x/v
typedef struct {
    float x;                // 相对最近一次复位的前向位移 [m]
    float v;                // 前向速度 [m/s]
    float vL, vR;           // 左右轮换算速度 [m/s]
    uint32_t tick_ms;       // 最近一次更新时刻 [ms]
} slip_motion_t;

// 诊断状态；只用于观察，不参与电机控制
typedef enum {
    SLIP_UNKNOWN = 0,   // 测量条件不足，暂不判定
    SLIP_NORMAL = 1,    // 当前轮速残差未持续超限，不等于已证明无打滑
    SLIP_SUSPECT = 2    // 轮速与 IMU 预测持续不一致
} slip_state_t;

// 供 Keil Watch 和 VOFA 查看的一帧滤波结果
typedef struct {
    float dt_s;             // 本次滤波间隔 [s]
    float wheel_v_m_s;      // 左右轮换算速度的平均值，车前为正 [m/s]
    float imu_a_m_s2;       // 所选 IMU 轴的去重力加速度，符号待标定 [m/s^2]
    float est_v_m_s;        // KF 融合后的前向速度 [m/s]
    float est_a_m_s2;       // KF 融合后的前向加速度 [m/s^2]
    float wheel_x_m;       // 本任务独立计算的轮速积分 [m]
    float est_x_m;         // 融合速度积分 [m]，不是外部定位
    float residual_m_s;    // 轮速减去 KF 更新前的预测速度 [m/s]
    float nis;             // 归一化残差平方，无量纲
    uint32_t tick_ms;      // 本帧 HAL 时间戳 [ms]
    uint8_t state;         // slip_state_t 对应的 0/1/2
} slip_detect_diag_t;

extern volatile slip_detect_diag_t slip_detect_diag; // 任务写入，调试器/VOFA 读取
extern volatile slip_motion_t slip_motion;           // 对外运动状态, Keil Watch 可直接查看

void SlipDetect_ResetOrigin(void);
void SlipDetect_task(void *argument);

#endif
