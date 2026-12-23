/**
*@file 3508_CtrlApplications.c
*@brief C620 轮电机电流下发与发送状态记录
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
*
*左右轮共用 CAN ID 0x200 控制帧，反馈 ID 分别为 0x201、0x202。
*右轮电流方向在 WheelCurrent_Send 中取反。
*CAN 原始值 ±16384 对应转矩电流 ±20 A。
**/
#include "3508_CtrlApplications.h"

// C620 电流边界; 力矩到电流的估算留在腿任务
#define C620_CURRENT_LIMIT_A 20.0f
#define C620_RAW_PER_AMP 819.2f // 协议固定比例: 16384 / 20 A
#define WHEEL_FB_TIMEOUT_MS 20U // 轮电机反馈超时 [ms]

volatile wheel_drive_diag_t wheel_drive_diag;

motor_measure_t motor_measure_L;   // 左轮反馈数据
motor_measure_t motor_measure_R;   // 右轮反馈数据
motor_measure_t motor_measure_Yaw;

// 左右轮都收到过反馈，且最近一帧未超时
bool Wheel_FeedbackReady(void)
{
    for (unsigned i = 0U; i < 2U; ++i)
    {
        const uint32_t last_fb_tick = wheel_drive_diag.last_fb_tick[i];
        if (wheel_drive_diag.rx_cnt[i] == 0U ||
            HAL_GetTick() - last_fb_tick > WHEEL_FB_TIMEOUT_MS)
        {
            return false;
        }
    }

    return true;
}

/**
 * @brief  下发左右轮 C620 转矩电流
 * @param  hfdcan   轮电机 CAN 句柄
 * @param  I_left_A   左轮电流指令 [A]
 * @param  I_right_A  右轮电流指令 [A]
 * @return 无
 */
void WheelCurrent_Send(FDCAN_HandleTypeDef *hfdcan, float I_left_A, float I_right_A)
{
    int16_t cur[4];
    if (I_left_A >  C620_CURRENT_LIMIT_A) I_left_A =  C620_CURRENT_LIMIT_A;
    if (I_left_A < -C620_CURRENT_LIMIT_A) I_left_A = -C620_CURRENT_LIMIT_A;
    if (I_right_A >  C620_CURRENT_LIMIT_A) I_right_A =  C620_CURRENT_LIMIT_A;
    if (I_right_A < -C620_CURRENT_LIMIT_A) I_right_A = -C620_CURRENT_LIMIT_A;
    float left_raw = I_left_A * C620_RAW_PER_AMP;
    float right_raw = -I_right_A * C620_RAW_PER_AMP; // 右轮安装镜像, 电流符号取反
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
