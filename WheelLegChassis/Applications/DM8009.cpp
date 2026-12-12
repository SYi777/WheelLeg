/**
*@file DM8009.cpp
*@brief 达妙 8009 电机控制、MIT 打包及反馈解包
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#include "DM8009.hpp"
#include "FreeRTOS.h"
#include "task.h"

static const uint32_t EnableRetryMs = 20U;

// 初始化一台电机的软件状态
void DM8009::init(uint8_t can_id)
{
    DM_Motor initial = {};
    initial.can_id = can_id;
    initial.last_tx_status = HAL_OK;
    initial.last_enable_tick = HAL_GetTick();

    taskENTER_CRITICAL();
    m = initial;
    taskEXIT_CRITICAL();
}

// 限幅并量化 MIT 指令，力矩单位为 N*m
void DM8009::setMIT(float pos, float vel, float kp, float kd, float t_ff)
{
    if (kp < DM_KP_MIN) kp = DM_KP_MIN;
    if (kp > DM_KP_MAX) kp = DM_KP_MAX;
    if (kd < DM_KD_MIN) kd = DM_KD_MIN;
    if (kd > DM_KD_MAX) kd = DM_KD_MAX;
    if (t_ff < -DM_T_LIMIT) t_ff = -DM_T_LIMIT;
    if (t_ff >  DM_T_LIMIT) t_ff =  DM_T_LIMIT;

    m.cmd.p_des = float_to_uint(pos, DM_POS_MIN, DM_POS_MAX, 16);
    m.cmd.v_des = float_to_uint(vel, DM_VEL_MIN, DM_VEL_MAX, 12);
    m.cmd.kp    = float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12);
    m.cmd.kd    = float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12);
    m.cmd.t_ff  = float_to_uint(t_ff, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
}

// 设置纯前馈力矩 [N*m]
void DM8009::setTorque(float torque)
{
    setMIT(0.0f, 0.0f, 0.0f, 0.0f, torque);
}

// 将待发送的 MIT 指令设为零输出
void DM8009::stop()
{
    setTorque(0.0f);
}

// 将量化的 MIT 指令按协议拼成 8 字节
void DM8009::pack(uint8_t data[8]) const
{
    const DM_Command &cmd = m.cmd;
    data[0] = (cmd.p_des >> 8) & 0xFFU;
    data[1] = cmd.p_des & 0xFFU;
    data[2] = (cmd.v_des >> 4) & 0xFFU;
    data[3] = ((cmd.v_des & 0x0FU) << 4) | ((cmd.kp >> 8) & 0x0FU);
    data[4] = cmd.kp & 0xFFU;
    data[5] = (cmd.kd >> 4) & 0xFFU;
    data[6] = ((cmd.kd & 0x0FU) << 4) | ((cmd.t_ff >> 8) & 0x0FU);
    data[7] = cmd.t_ff & 0xFFU;
}

// 反馈原始值换算到 rad、rad/s 和 N*m
void DM8009::unpack(const uint8_t data[8])
{
    DM_state &fb = m.fb;
    fb.motor_id   = data[0] & 0x0FU;
    fb.err        = data[0] >> 4;
    fb.enabled    = fb.err == 1U;
    fb.fault      = fb.err > 1U;
    fb.fault_code = fb.err;

    fb.pos_raw = (uint16_t)((data[1] << 8) | data[2]);
    fb.vel_raw = (uint16_t)((data[3] << 4) | (data[4] >> 4));
    fb.tor_raw = (uint16_t)(((data[4] & 0x0FU) << 8) | data[5]);
    fb.t_mos   = data[6];
    fb.t_rotor = data[7];

    fb.position = uint_to_float(fb.pos_raw, DM_POS_MIN, DM_POS_MAX, 16);
    fb.velocity = uint_to_float(fb.vel_raw, DM_VEL_MIN, DM_VEL_MAX, 12);
    fb.torque   = uint_to_float(fb.tor_raw, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
    fb.processed_pos = fb.position;
    if (fb.position < 0.0f) fb.processed_pos += 2.0f * DM_POS_MAX;
}

// 解析反馈，更新在线时间和收包计数
void DM8009::updateFeedback(const uint8_t data[8])
{
    unpack(data);
    m.last_fb_tick = HAL_GetTick();
    ++m.rx_cnt;
    m.online = 1U;
}

// 检查本台电机反馈是否允许正常控制
bool DM8009::feedbackReady() const
{
    const uint32_t last_fb_tick = m.last_fb_tick;
    return m.online && m.fb.enabled && !m.fb.fault && HAL_GetTick() - last_fb_tick <= DM_COMM_TIMEOUT_MS;
}

// 将单台电机的 8 字节帧加入 CAN 发送队列
HAL_StatusTypeDef DM8009::sendFrame(FDCAN_HandleTypeDef *hfdcan,
                                   const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef header = {};
    header.Identifier          = m.can_id;
    header.IdType              = FDCAN_STANDARD_ID;
    header.TxFrameType         = FDCAN_DATA_FRAME;
    header.DataLength          = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch       = FDCAN_BRS_OFF;
    header.FDFormat            = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;

    taskENTER_CRITICAL();
    HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, data);
    taskEXIT_CRITICAL();

    return status;
}

// 发送 MIT 控制帧并记录结果
HAL_StatusTypeDef DM8009::send(FDCAN_HandleTypeDef *hfdcan)
{
    uint8_t data[8];
    pack(data);

    HAL_StatusTypeDef status = sendFrame(hfdcan, data);
    if (status == HAL_OK)
    {
        ++m.tx_cnt;
        m.last_cmd_tick = HAL_GetTick();
    }
    else
    {
        ++m.tx_fail_cnt;
    }

    m.last_tx_status = status;
    return status;
}

// 发送使能帧
HAL_StatusTypeDef DM8009::enable(FDCAN_HandleTypeDef *hfdcan)
{
    const uint8_t data[8] = {
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC
    };

    m.last_enable_tick = HAL_GetTick();
    HAL_StatusTypeDef status = sendFrame(hfdcan, data);
    if (status != HAL_OK) ++m.tx_fail_cnt;
    m.last_tx_status = status;
    return status;
}

// 发送失能帧
void DM8009::disable(FDCAN_HandleTypeDef *hfdcan)
{
    const uint8_t data[8] = {
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD
    };

    sendFrame(hfdcan, data);
}

// 电机已经初始化且无故障时，按 20 ms 间隔补发使能
bool DM8009::retryEnable(FDCAN_HandleTypeDef *hfdcan)
{
    if (m.can_id == 0U || m.fb.enabled || m.fb.fault || HAL_GetTick() - m.last_enable_tick < EnableRetryMs)
    {
        return false;
    }

    enable(hfdcan);
    return true;
}

// 供 C 任务和 CAN 回调调用
extern "C" {

DM_Motor DM8009_Ctrl[4];

void DM_8009Motor_Init(DM_Motor *m, uint8_t can_id)
{
    if (m != NULL) DM8009(*m).init(can_id);
}

void DM_UpdateFeedback(DM_Motor *m, const uint8_t data[8])
{
    DM8009(*m).updateFeedback(data);
}

uint8_t DM_FeedbackReady(DM_Motor *m)
{
    return DM8009(*m).feedbackReady();
}

void DM_MITCtrl(DM_Motor *m, float pos, float vel, float kp, float kd, float t_ff)
{
    DM8009(*m).setMIT(pos, vel, kp, kd, t_ff);
}

void DM_SetTorque(DM_Motor *m, float torque)
{
    DM8009(*m).setTorque(torque);
}

void DM_CtrlStop(DM_Motor *m)
{
    DM8009(*m).stop();
}

HAL_StatusTypeDef DM_SendCmd(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
    return DM8009(*m).send(hfdcan);
}

HAL_StatusTypeDef DM_Enable(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
    return DM8009(*m).enable(hfdcan);
}

void DM_Disable(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
    DM8009(*m).disable(hfdcan);
}

void DM_RetryEnable(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
    DM8009(*m).retryEnable(hfdcan);
}

} // extern "C"
