/**
*@file DM8009.hpp
*@brief 达妙 8009 电机控制与反馈
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#ifndef DM8009_HPP
#define DM8009_HPP

#include "DM8009.h"

class DM8009
{
public:
    explicit DM8009(DM_Motor &motor) : m(motor) {}

    void init(uint8_t can_id);
    void setMIT(float pos, float vel, float kp, float kd, float t_ff);
    void setTorque(float torque);
    void stop();

    HAL_StatusTypeDef send(FDCAN_HandleTypeDef *hfdcan);
    HAL_StatusTypeDef enable(FDCAN_HandleTypeDef *hfdcan);
    void disable(FDCAN_HandleTypeDef *hfdcan);
    bool retryEnable(FDCAN_HandleTypeDef *hfdcan); // 返回本拍是否已尝试补发使能

    void updateFeedback(const uint8_t data[8]);
    bool feedbackReady() const;
    const DM_state &feedback() const { return m.fb; }

private:
    DM_Motor &m;  // 与 C 任务、CAN 回调和 Watch 共用同一份状态

    void pack(uint8_t data[8]) const;
    void unpack(const uint8_t data[8]);
    HAL_StatusTypeDef sendFrame(FDCAN_HandleTypeDef *hfdcan, const uint8_t data[8]);
};

#endif
