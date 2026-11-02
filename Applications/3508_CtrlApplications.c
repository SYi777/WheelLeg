/**
*@file 3508_CtrlApplications.c
*@brief C620 轮电机力矩下发与发送状态记录
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
*
*左右轮共用 CAN ID 0x200 控制帧，反馈 ID 分别为 0x201、0x202。
*右轮电流方向在 WheelTorque_Send 中取反。
*力矩指令乘以 3000 换算为 C620 原始电流值。
**/
#include "3508_CtrlApplications.h"

volatile wheel_drive_diag_t wheel_drive_diag;

motor_measure_t motor_measure_L;   // 左轮反馈数据
motor_measure_t motor_measure_R;   // 右轮反馈数据

/**
 * @brief  下发左右轮力矩对应的 C620 电流帧
 * @param  hfdcan   轮电机 CAN 句柄
 * @param  T_left   左轮力矩指令 [N*m]
 * @param  T_right  右轮力矩指令 [N*m]
 * @return 无
 *
 * 力矩指令乘以 3000 换算为 C620 原始电流值，右轮再取反；
 * cur[2]、cur[3] 固定为 0（C620 第 3、4 通道未使用）。
 * 发送状态与原始电流指令记录到 wheel_drive_diag。
 */
void WheelTorque_Send(FDCAN_HandleTypeDef *hfdcan, float T_left, float T_right)
{
    int16_t cur[4];
    float left_raw = T_left * 3000.0f;
    float right_raw = -T_right * 3000.0f;
    // Clamp before float-to-int16 conversion; 50 N*m would overflow.
    if (left_raw > 15000.0f) left_raw = 15000.0f;
    if (left_raw < -15000.0f) left_raw = -15000.0f;
    if (right_raw > 15000.0f) right_raw = 15000.0f;
    if (right_raw < -15000.0f) right_raw = -15000.0f;
    cur[0] = (int16_t)left_raw;
    cur[1] = (int16_t)right_raw;
    cur[2] = 0;
    cur[3] = 0;

    FDCAN_TxHeaderTypeDef tx_header;
    uint8_t data[8];
    for (int i = 0; i < 4; i++)          // C620 0x200 帧: 4 路电流各 2 字节, 高字节在前
    {
        uint16_t raw = (uint16_t)cur[i];
        data[2*i]     = (uint8_t)(raw >> 8);
        data[2*i + 1] = (uint8_t)(raw & 0xFF);
    }
    tx_header.Identifier          = CTRL_ID;                 // 控制帧 ID 0x200
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0;
    wheel_drive_diag.current_cmd_raw[0] = cur[0];
    wheel_drive_diag.current_cmd_raw[1] = cur[1];
    HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, data);
    wheel_drive_diag.tx_status = (uint32_t)status;
    if (status == HAL_OK)
    {
        wheel_drive_diag.tx_cnt++;
        wheel_drive_diag.last_cmd_tick = HAL_GetTick();
    }
    else wheel_drive_diag.tx_fail_cnt++;
}
