/**
*@file FDCAN_MotorRx.c
*@brief FDCAN FIFO0 电机反馈分发
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-6-4
**/
#include "DM8009.h"
#include "3508_CtrlApplications.h"

/**
 * @brief  解析 FDCAN FIFO0 中的髋电机与轮电机反馈帧
 * @param  hfdcan  触发接收回调的 FDCAN 句柄
 * @param  RxFifo0ITs  FIFO0 中断事件标志
 * @return 无
 *
 * 根据反馈帧 ID 更新对应电机的反馈、在线标志与接收计数。
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[8];
        
        while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            // 按反馈 ID 匹配电机：J8009 反馈 ID = 0x10 + 电机 ID
            switch(RxHeader.Identifier)
            {
                case 0x11:
                case 0x12:
                case 0x13:
                case 0x14:
                    if (hfdcan == &hfdcan1 && RxHeader.IdType == FDCAN_STANDARD_ID
                        && RxHeader.RxFrameType == FDCAN_DATA_FRAME
                        && RxHeader.DataLength == FDCAN_DLC_BYTES_8)
                    {
                        DM_UpdateFeedback(&DM8009_Ctrl[RxHeader.Identifier - 0x11U], RxData);
                    }
                    break;
                    
				case CAN_3508_ML_ID:
				{
					if (hfdcan != &hfdcan2) break;
				
					get_motor_measure(&motor_measure_L, RxData);
					wheel_drive_diag.last_fb_tick[0] = HAL_GetTick();
					wheel_drive_diag.rx_cnt[0]++;
					break;
				}
				
				case CAN_3508_MR_ID:
				{
					if (hfdcan != &hfdcan2) break;
				
					get_motor_measure(&motor_measure_R, RxData);
					wheel_drive_diag.last_fb_tick[1] = HAL_GetTick();
					wheel_drive_diag.rx_cnt[1]++;
					break;
				}
				
				case CAN_YAW_MOTOR_ID: // 0x205 云台Yaw轴
				{
					if (hfdcan == &hfdcan3 &&
						RxHeader.IdType == FDCAN_STANDARD_ID &&
						RxHeader.RxFrameType == FDCAN_DATA_FRAME &&
						RxHeader.DataLength == FDCAN_DLC_BYTES_8)
					{
						get_motor_measure(&motor_measure_Yaw, RxData);
					}
					break;
				}
				
                default:
                    break;
            }
        }
    }
}
