/**
*@file RobotState.c
*@brief 整车状态任务，目前更新遥控器在线状态
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#include "RobotState.h"
#include "Leg_Tasks.h"
#include "DM8009.h"
#include "3508_CtrlApplications.h"

#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>


static RobotState_t robot_state;
extern volatile uint8_t rc_online;
extern INS_t INS;

// 初始化整车状态机
void RobotState_Init(void)
{
    robot_state.power    = ROBOT_POWERLESS;
    robot_state.mode     = ROBOT_RECOVERY;
    robot_state.yaw_mode = YAW_DEPART;
	robot_state.tipping  = TIPPING_NONE;
}

// 第一层，整车工作状态
static void updatePower(const RC_ctrl_t *rc)
{
    // 遥控器掉线、电机异常、拨杆退出工作档
    if (!HardwareReady() || !switch_is_up(rc->rc.s[0]))
    {
        robot_state.power = ROBOT_POWERLESS;
        return;
    }

    // 从无力进入工作，统一经过恢复流程
    if (robot_state.power == ROBOT_POWERLESS)
    {
        robot_state.mode     = ROBOT_RECOVERY;
        robot_state.yaw_mode = YAW_DEPART;
        robot_state.power    = ROBOT_WORKING;
    }
}

// 第二层，底盘工作模式
static void updateMode(void)
{
	switch(robot_state.mode)
	{
        // 自救、归位、起身
		case ROBOT_RECOVERY:
		{
			// 车体回正且自救流程完成
			if (robot_state.tipping == TIPPING_NONE && INS.zn[2] >= TIP_EXIT_Z && Leg_RecoveryFinished())
			{
				robot_state.mode = ROBOT_BALANCE;
				robot_state.yaw_mode = YAW_DEPART;
			}

			break;
		}
		// 正常平衡
        case ROBOT_BALANCE:
        {
			// 确认翻倒，退出平衡
			if (robot_state.tipping != TIPPING_NONE || INS.zn[2] <= TIP_ENTER_Z)
			{
				robot_state.power = ROBOT_POWERLESS;
				return;
			}

            // TODO 主动跳跃判断

            // TODO 双腿离地判断

            // TODO 单腿离地判断

            break;
        }
        // 单腿支撑
        case ROBOT_SINGLE_SUPPORT:
        {
            // TODO 双腿重新接地后返回平衡
            break;
        }

        // 双腿离地
        case ROBOT_FLIGHT:
        {
            // TODO 落地后返回平衡
            break;
        }

        // 主动跳跃
        case ROBOT_JUMP:
        {
            // TODO 跳跃动作结束后返回平衡
            break;
        }
	}	
}

// 底盘与云台的朝向关系
static void updateYawMode(const RC_ctrl_t *rc)
{
    if (robot_state.mode != ROBOT_BALANCE)
    {
        robot_state.yaw_mode = YAW_DEPART;
        return;
    }

    // TODO 接入云台通信后完善
    (void)rc;

    robot_state.yaw_mode = YAW_DEPART;
}

void RobotTotalState_Task(void *argument)
{
    (void)argument;
	RobotState_Init();
	const RC_ctrl_t *rc = get_remote_control_point();

    while (1)
    {
        // 更新遥控器在线状态
        RC_OnlineCheck();
		
		// 更新车体翻倒姿态
        robot_state.tipping = Tipping_detection(&INS);

        // 更新整车工作状态
        RobotPower_e last_power = robot_state.power;
        updatePower(rc);

        // 工作状态下调度底盘模式
        if (robot_state.power == ROBOT_WORKING)
        {
            // 刚进入工作时，保留本拍 Recovery 入口
            if (last_power == ROBOT_WORKING)
            {
                updateMode();
            }

            // 更新底盘航向模式
            if (robot_state.power == ROBOT_WORKING)
            {
                updateYawMode(rc);
            }
        }

        osDelay(1U);
    }
}
// 检查遥控在线、电机反馈和双腿几何
bool HardwareReady(void)
{
    return rc_online && Leg_MotorsReady();
}
/**
 * @brief  根据机体姿态判断翻倒方向
 * @param  ins  IMU姿态数据
 * @return 翻倒姿态
 */
Tipping_e Tipping_detection(const INS_t *ins)
{
    float front = ins->yn[2];    // 机体前向轴的竖直分量
    float up    = ins->zn[2];    // 机体向上轴的竖直分量

    // 车体回正
    if (up >= TIP_EXIT_Z)
        return TIPPING_NONE;

    // 翻倒方向判断
    if (up <= TIP_ENTER_Z)
    {
        if (front < -TIP_DIR_Y)
            return TIPPING_FRONT;

        if (front > TIP_DIR_Y)
            return TIPPING_BACK;
    }

    // 滞回区间保持上一状态
    return robot_state.tipping;
}
// 整车状态机结构体指针
const RobotState_t* get_robotstate_point(void)
{
	return &robot_state;
}
