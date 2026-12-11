#include "main.h"
#include "can.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "task.h"
#include "CAN_recieve_send.h"
#include "robot_total_mode.h"
#include "INS_task.h"	
#include "remote_control.h"
#include "gimbal_task.h"
#include "user_lib.h"
#include "pid.h"
#include "Robot_Information.h"
#include "NX_communicate.h"
#include <string.h>

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern volatile uint8_t  rc_online;     // 遥控器在线状态：0-离线，1-在线
extern volatile uint8_t data_ready;
extern uint8_t fire_t;

// CAN发送失败计数，可在调试器里观察是否出现邮箱满或总线异常
volatile uint32_t can1_tx_errors = 0;
volatile uint32_t can2_tx_errors = 0;

//用于存放所有信息。提供函数接口供外界使用
static motor_measure_t motor_chassis[7];//四个底盘3508，一个拨弹，一个yaw，一个pitch
static motor_measure_t motor_shoot[2];

extern CAN_Send_to_MCU NX_data;

HAL_StatusTypeDef CAN_safe_transmit(CAN_HandleTypeDef *hcan,
                                    const CAN_TxHeaderTypeDef *header,
                                    const uint8_t data[8])
{
    uint32_t send_mail_box = 0;
    CAN_TxHeaderTypeDef tx_header;
    uint8_t tx_data[8];
    HAL_StatusTypeDef status;

    if (hcan == NULL)
    {
        return HAL_ERROR;
    }
    if (header == NULL)
    {
        return HAL_ERROR;
    }
    if (data == NULL)
    {
        return HAL_ERROR;
    }

    tx_header = *header;
    memcpy(tx_data, data, sizeof(tx_data));

    // 多优先级任务共用同一路CAN总线，临界区避免高优先级任务抢占后覆盖同一发送邮箱
    taskENTER_CRITICAL();
    status = HAL_CAN_AddTxMessage(hcan, &tx_header, tx_data, &send_mail_box);
    taskEXIT_CRITICAL();

    // 记录发送失败次数，便于排查邮箱满或总线错误
    if (status != HAL_OK)
    {
        if (hcan == &hcan1)
        {
            can1_tx_errors++;
        }
        else if (hcan == &hcan2)
        {
            can2_tx_errors++;
        }
    }
    return status;
}

/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)//收取回调，理论上云台c板不会管底盘电机的数据的，应该收拨弹和yaw的数据
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

    switch (rx_header.StdId)
    {
        case CAN_3508_M1_ID:
        case CAN_3508_M2_ID:
        case CAN_3508_M3_ID:
        case CAN_3508_M4_ID:
        case CAN_YAW_MOTOR_ID:
        case CAN_PIT_MOTOR_ID:
        case CAN_TRIGGER_MOTOR_ID:
		{
			uint8_t i = (uint8_t)(rx_header.StdId - CAN_3508_M1_ID);
			// 摩擦轮挂载在CAN2的0x201/0x202上，单独存入motor_shoot
			if (hcan == &SHOOT_CAN)
			{
				if (i == 0 || i == 1)
				{
					get_motor_measure(&motor_shoot[i], rx_data);
					break;
				}
			}
			// 轮腿拨弹2006(0x207)挂载在CAN2上，限定只接收TRIGGER_CAN的反馈，防止CAN1误串台
			if (rx_header.StdId == CAN_TRIGGER_MOTOR_ID)
			{
				if (hcan == &TRIGGER_CAN)
				{
					get_motor_measure(&motor_chassis[6], rx_data);
				}
				break;
			}
			// 保护数组边界，避免异常标准ID越界写内存
			if (hcan == &GIMBAL_CAN && i < 7U)
			{
				get_motor_measure(&motor_chassis[i], rx_data);//yaw和pitch等CAN1电机反馈
			}
			break;
		}
		case 0x004://裁判系统发的东西，先不管
		{
//			typedef union
//				{
//					can_send_referee_s data_s;
//					uint8_t data_uint8_referee[sizeof(can_send_referee_s)];
//				}data_u_referee;
//				data_u_referee data_0;
//				for(int i=0;i<sizeof(can_send_referee_s);i++){
//					data_0.data_uint8_referee[i]=rx_data[i];
//				}
//				gimbal_rx_referee.shootspeed=data_0.data_s.shootspeed;
//				gimbal_rx_referee.robot_id=data_0.data_s.robot_id;
			//获取射速
				break;
		}
		case 0x005:
{
    if (rx_header.IDE == CAN_ID_STD && rx_header.RTR == CAN_RTR_DATA && rx_header.DLC == 8U)
        NX_ReceiveFrame(rx_data, NX_SOURCE_CAN);
    break;
}
        default:
        {
            break;
        }
    }
}
/**
  * @brief          发送云台电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      yaw: (0x205) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      pitch: (0x206) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      shoot: (0x207) 2006电机控制电流, 范围 [-10000,10000]
  * @param[in]      rev: (0x208) 保留，电机控制电流
  * @retval         none
  */
void CAN_cmd_gimbal(int16_t yaw, int16_t pitch, int16_t shoot, int16_t rev)
{
    CAN_TxHeaderTypeDef tx_message = {0};
    uint8_t send_data[8];

    tx_message.StdId = CAN_GIMBAL_ALL_ID;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;
    send_data[0] = (uint8_t)(yaw >> 8);
    send_data[1] = (uint8_t)yaw;
    send_data[2] = (uint8_t)(pitch >> 8);
    send_data[3] = (uint8_t)pitch;
    send_data[4] = (uint8_t)(shoot >> 8);
    send_data[5] = (uint8_t)shoot;
    send_data[6] = (uint8_t)(rev >> 8);
    send_data[7] = (uint8_t)rev;
    CAN_safe_transmit(&GIMBAL_CAN, &tx_message, send_data);
}
void CAN_cmd_yaw(int16_t yaw)
{
    CAN_TxHeaderTypeDef tx_message = {0};
    uint8_t send_data[8];

    tx_message.StdId = CAN_GIMBAL_ALL_ID;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;
    send_data[0] = (uint8_t)(yaw >> 8);
    send_data[1] = (uint8_t)yaw;
    send_data[2] = 0;
    send_data[3] = 0;
    send_data[4] = 0;
    send_data[5] = 0;
    send_data[6] = 0;
    send_data[7] = 0;
    CAN_safe_transmit(&CHASSIS_CAN, &tx_message, send_data);
}

//这个通道发送底盘控制量
typedef struct
{
	int16_t channel_2;
	int16_t channel_3;
	uint8_t mode;
	uint8_t onlineflag;
	uint16_t key_v;    // 键盘按键值
}can_send_encode_data_s;
void CAN1_send_channel()
{
    CAN_TxHeaderTypeDef tx_message = {0};
    const RC_ctrl_t *rc_chassis;

    typedef union {
        can_send_encode_data_s data;
        uint8_t data_1[8];
    } can_send_data_channel_u;
    
    can_send_data_channel_u data_u;
    memset(&data_u, 0, sizeof(data_u));
    
    // 获取遥控数据
    rc_chassis = get_remote_control_point();
	
	data_u.data.onlineflag= rc_online;
    data_u.data.mode      = (uint8_t)*getRobotPresentMode();
    data_u.data.channel_2 = rc_chassis->rc.ch[2];
    data_u.data.channel_3 = rc_chassis->rc.ch[3];
	data_u.data.key_v     = rc_chassis->key.v;
    
    tx_message.StdId = 0x003;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;
    
    // 通过安全封装发送CAN数据，避免与云台控制帧并发写穿邮箱
    CAN_safe_transmit(&hcan1, &tx_message, data_u.data_1);
}

//摩擦轮控制（CAN2, 0x200 -> 0x201/0x202）
void CAN_cmd_shoot(int16_t motor5, int16_t motor6)
{
    CAN_TxHeaderTypeDef tx_message = {0};
    uint8_t send_data[8];

    tx_message.StdId = CAN_SHOOT_ALL_ID;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;
    send_data[0] = (uint8_t)(motor5 >> 8);
    send_data[1] = (uint8_t)motor5;
    send_data[2] = (uint8_t)(motor6 >> 8);
    send_data[3] = (uint8_t)motor6;
    send_data[4] = 0;
    send_data[5] = 0;
    send_data[6] = 0;
    send_data[7] = 0;
    CAN_safe_transmit(&SHOOT_CAN, &tx_message, send_data);
}

//拨弹2006控制（CAN2, 0x1FF -> 0x207，保持C610 ID=7，经安全封装避免与NX/摩擦轮竞态写邮箱）
void CAN_cmd_trigger(int16_t trigger)
{
    CAN_TxHeaderTypeDef tx_message = {0};
    uint8_t send_data[8];

    tx_message.StdId = CAN_GIMBAL_ALL_ID;
    tx_message.IDE = CAN_ID_STD;
    tx_message.RTR = CAN_RTR_DATA;
    tx_message.DLC = 0x08;
    send_data[0] = 0;
    send_data[1] = 0;
    send_data[2] = 0;
    send_data[3] = 0;
    send_data[4] = (uint8_t)(trigger >> 8);
    send_data[5] = (uint8_t)trigger;
    send_data[6] = 0;
    send_data[7] = 0;
    CAN_safe_transmit(&TRIGGER_CAN, &tx_message, send_data);
}

//const can_send_referee_s* get_refree_point()
//{
//		return &gimbal_rx_referee;
//}

/**
  * @brief          返回yaw 6020电机数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
const motor_measure_t *get_yaw_gimbal_motor_measure_point(void)
{
    return &motor_chassis[4];
}
/**
  * @brief          返回pitch 6020电机数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
const motor_measure_t *get_pitch_gimbal_motor_measure_point(void)
{
    return &motor_chassis[5];
}

/**
  * @brief          返回拨弹电机 2006电机数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
const motor_measure_t *get_trigger_motor_measure_point(void)
{
    return &motor_chassis[6];
}

/**
  * @brief          返回底盘电机 3508电机数据指针
  * @param[in]      i: 电机编号,范围[0,3]
  * @retval         电机数据指针
  */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[(i & 0x03)];
}

/**
  * @brief          返回摩擦轮电机 3508电机数据指针
  * @param[in]      i: 电机编号,范围[0,1]
  * @retval         电机数据指针
  */
const motor_measure_t *get_shoot_motor_measure_point(uint8_t i)
{
    // motor_shoot 只有左右两路摩擦轮，越界编号回落到0号避免非法访存
    if (i >= 2U)
    {
        return &motor_shoot[0];
    }
    return &motor_shoot[i];
}
