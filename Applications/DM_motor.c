/**
*@file DM_motor.c
*@brief 达妙 DM-J8009P-2EC 电机驱动
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date 2026-6-4
**/
#include "DM_motor.h"
#include "8009_CtrlApplications.h"
#include "3508_CtrlApplications.h"
#include "FreeRTOS.h"
#include "task.h"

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
                case 0x11: // 左前电机（ID=1）
                    DM_UnpackFb(RxData, &DM8009_Ctrl[0].fb);
                    DM8009_Ctrl[0].online = 1;
                    DM8009_Ctrl[0].last_fb_tick = HAL_GetTick();
                    DM8009_Ctrl[0].rx_cnt++;
                    break;
                    
                case 0x12: // 左后电机（ID=2）
                    DM_UnpackFb(RxData, &DM8009_Ctrl[1].fb);
                    DM8009_Ctrl[1].online = 1;
                    DM8009_Ctrl[1].last_fb_tick = HAL_GetTick();
                    DM8009_Ctrl[1].rx_cnt++;
                    break;
                    
                case 0x13: // 右前电机（ID=3）
                    DM_UnpackFb(RxData, &DM8009_Ctrl[2].fb);
                    DM8009_Ctrl[2].online = 1;
                    DM8009_Ctrl[2].last_fb_tick = HAL_GetTick();
                    DM8009_Ctrl[2].rx_cnt++;
                    break;
                    
                case 0x14: // 右后电机（ID=4）
                    DM_UnpackFb(RxData, &DM8009_Ctrl[3].fb);
                    DM8009_Ctrl[3].online = 1;
                    DM8009_Ctrl[3].last_fb_tick = HAL_GetTick();
                    DM8009_Ctrl[3].rx_cnt++;
                    break;
                    
				case CAN_3508_ML_ID:// 0x201 左轮
					get_motor_measure(&motor_measure_L, RxData);
                    wheel_drive_diag.last_fb_tick[0] = HAL_GetTick();
                    wheel_drive_diag.rx_cnt[0]++;
                    break;
				
                case CAN_3508_MR_ID:// 0x202 右轮
                    get_motor_measure(&motor_measure_R, RxData);
                    wheel_drive_diag.last_fb_tick[1] = HAL_GetTick();
                    wheel_drive_diag.rx_cnt[1]++;
                    break;
				
                default:
                    break;
            }
        }
    }
}
/**
 * @brief  将 MIT 控制指令打包为 8 字节 CAN 控制帧
 * @param  cmd  已量化的 MIT 控制指令
 * @param  data  输出 8 字节 CAN 数据
 * @return 无
 */
void DM_PackMITCmd(const DM_Command *cmd, uint8_t data[8])
{
    uint16_t p  = cmd->p_des;
    uint16_t v  = cmd->v_des & 0x0FFF;
    uint16_t kp = cmd->kp    & 0x0FFF;
    uint16_t kd = cmd->kd    & 0x0FFF;
    uint16_t t  = cmd->t_ff  & 0x0FFF;

    // D0 = p_des[15:8]，高字节
    data[0] = (p >> 8) & 0xFF;
    // D1 = p_des[7:0]，低字节
    data[1] = p & 0xFF;

    // D2 = v_des[11:4]
    data[2] = (v >> 4) & 0xFF;
    // D3 = v_des[3:0] << 4 | Kp[11:8]
    data[3] = ((v & 0x0F) << 4) | ((kp >> 8) & 0x0F);

    // D4 = Kp[7:0]
    data[4] = kp & 0xFF;

    // D5 = Kd[11:4]
    data[5] = (kd >> 4) & 0xFF;
    // D6 = Kd[3:0] << 4 | t_ff[11:8]
    data[6] = ((kd & 0x0F) << 4) | ((t >> 8) & 0x0F);
    // D7 = t_ff[7:0]
    data[7] = t & 0xFF;
}
/**
 * @brief  解析 DM 电机 8 字节反馈帧
 * @param  data  收到的 8 字节 CAN 数据
 * @param  fb  输出的电机反馈状态
 * @return 无
 *
 * 将原始编码值换算为物理量，processed_pos 归算到非负角度。
 */
void DM_UnpackFb(const uint8_t data[8], DM_state *fb)
{
    fb->motor_id = data[0] & 0x0F;
    fb->err      = data[0] >> 4;
    fb->enabled    = (fb->err == 1) ? 1 : 0;
    fb->fault_code = (DM_FaultCode)fb->err;
    fb->fault      = (fb->err > 0x01) ? 1 : 0;

    fb->pos_raw = (uint16_t)((data[1] << 8) | data[2]);
    fb->vel_raw = (uint16_t)((data[3] << 4) | ((data[4] >> 4) & 0x0F));
    fb->tor_raw = (uint16_t)(((data[4] & 0x0F) << 8) | data[5]);

    fb->t_mos   = data[6];
    fb->t_rotor = data[7];

    fb->position = uint_to_float((int)fb->pos_raw, DM_POS_MIN, DM_POS_MAX, 16);
    fb->velocity = uint_to_float((int)fb->vel_raw, DM_VEL_MIN, DM_VEL_MAX, 12);
    fb->torque   = uint_to_float((int)fb->tor_raw, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
	
	if(fb->position < 0)
	{
		fb->processed_pos = fb->position + 2*3.1415926f;
	}
	else
	{
		fb->processed_pos = fb->position;
	}
}
/**
 * @brief  发送一台 DM 电机的 MIT 控制帧，并记录发送状态
 * @param  hfdcan  CAN 句柄
 * @param  m  目标电机对象
 * @return HAL 发送状态
 */
HAL_StatusTypeDef DM_SendCmd(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t data[8];
	DM_PackMITCmd(&m->cmd,data);
	tx_header.Identifier          = m->can_id;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0;
	HAL_StatusTypeDef st;
	taskENTER_CRITICAL();
	st = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan,&tx_header,data);
	taskEXIT_CRITICAL();
	if(st == HAL_OK)
	{
		m->tx_cnt++;
		m->last_cmd_tick = HAL_GetTick();
	}
	else
	{
		m->tx_fail_cnt++;
	}
	m->last_tx_status = st;
	return st;
}
/**
 * @brief  发送一台 DM 电机的系统命令帧
 * @param  hfdcan  CAN 句柄
 * @param  m  目标电机对象
 * @param  data  8 字节系统命令数据
 * @return HAL 发送状态
 */
static HAL_StatusTypeDef DM_SendSysCmd(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m,const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef tx_header = {0};
    tx_header.Identifier          = m->can_id;
    tx_header.IdType              = FDCAN_STANDARD_ID;
    tx_header.TxFrameType         = FDCAN_DATA_FRAME;
    tx_header.DataLength          = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = FDCAN_BRS_OFF;
    tx_header.FDFormat            = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0;
    HAL_StatusTypeDef st;
    taskENTER_CRITICAL();
    st = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, data);
    taskEXIT_CRITICAL();
    return st;
}
// 发送电机使能帧，并记录发送状态
HAL_StatusTypeDef DM_Enable(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    HAL_StatusTypeDef st = DM_SendSysCmd(hfdcan, m, data);
    if (st != HAL_OK) m->tx_fail_cnt++;
    m->last_tx_status = st;
    return st;
}
// 发送电机失能帧
void DM_Disable(FDCAN_HandleTypeDef *hfdcan, DM_Motor *m)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    DM_SendSysCmd(hfdcan, m, data);
}
/**
 * @brief  限幅并量化 MIT 位置、速度、增益与前馈力矩
 * @param  m  目标电机对象
 * @param  pos  目标位置 [rad]
 * @param  vel  目标速度 [rad/s]
 * @param  kp  位置增益 Kp
 * @param  kd  速度增益 Kd
 * @param  t_ff  前馈力矩 [N*m]
 * @return 无
 */
void DM_MITCtrl(DM_Motor *m, float pos, float vel, float kp, float kd, float t_ff)
{
    if (kp < DM_KP_MIN) kp = DM_KP_MIN;
    if (kp > DM_KP_MAX) kp = DM_KP_MAX;
    if (kd < DM_KD_MIN) kd = DM_KD_MIN;
    if (kd > DM_KD_MAX) kd = DM_KD_MAX;
    // 扭矩命令上限; 当前四台髋电机均使用 kp=kd=0 的力矩模式
    if (t_ff >  DM_T_LIMIT) t_ff =  DM_T_LIMIT;
    if (t_ff < -DM_T_LIMIT) t_ff = -DM_T_LIMIT;
	
    m->cmd.p_des = float_to_uint(pos, DM_POS_MIN, DM_POS_MAX, 16);
    m->cmd.v_des = float_to_uint(vel, DM_VEL_MIN, DM_VEL_MAX, 12);
    m->cmd.kp = float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12);
    m->cmd.kd = float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12);
    m->cmd.t_ff = float_to_uint(t_ff, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
}
// 停转：位置、速度、前馈力矩置零，增益清零
void DM_CtrlStop(DM_Motor *m)
{
    m->cmd.p_des = float_to_uint(0.0f, DM_POS_MIN, DM_POS_MAX, 16);
    m->cmd.v_des = float_to_uint(0.0f, DM_VEL_MIN, DM_VEL_MAX, 12);
    m->cmd.kp = 0;
    m->cmd.kd = 0;
    m->cmd.t_ff = float_to_uint(0.0f, DM_T_MAP_MIN, DM_T_MAP_MAX, 12);
}
