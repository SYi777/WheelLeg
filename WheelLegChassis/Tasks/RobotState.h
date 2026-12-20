/**
*@file RobotState.h
*@brief 整车状态任务入口
*@Author SYi777
*@Email jyh1621839418@163.com
*@Date
**/
#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#ifdef __cplusplus
extern "C" {
#endif
	
#include <stdint.h>
#include <stdbool.h>
#include "INS_task.h"
#include "Remote_control.h"
	
// 翻倒检测
#define TIP_ENTER_Z     0.3420f     // 倾斜达到70°，进入翻倒判定
#define TIP_EXIT_Z      0.8660f     // 倾斜小于30°，确认回正
#define TIP_DIR_Y       0.1736f     // 倒扣附近前后方向滞回约10°
	
typedef enum
{
    ROBOT_POWERLESS = 0,   	// 第一层：无力
    ROBOT_WORKING          	// 第一层：执行选中的模式
} RobotPower_e;
	
typedef enum
{
    ROBOT_RECOVERY = 0,     // 翻身、归位、起身
    ROBOT_BALANCE,          // 站立平衡
    ROBOT_SINGLE_SUPPORT,   // 单腿支撑
    ROBOT_FLIGHT,           // 被动离地
    ROBOT_JUMP              // 主动跳跃
} RobotMode_e;

typedef enum
{
    YAW_DEPART = 0,         // 独立转向
    YAW_FOLLOW,             // 跟随云台
    YAW_SPIN                // 小陀螺
} RobotYawMode_e;

// 车体翻倒姿态
typedef enum
{
    TIPPING_NONE = 0,       // 未确认翻倒
    TIPPING_FRONT,          // 前翻，车头着地
    TIPPING_BACK            // 后翻，车尾着地
} Tipping_e;

//-----------------状态机和腿部状态交换结构体-------------------------
// RobotState写入，leg读取
typedef struct
{
    volatile RobotPower_e 	power;
    volatile RobotMode_e 	mode;
    RobotYawMode_e 			yaw_mode;
	volatile Tipping_e      tipping;    // 翻倒姿态
} RobotState_t;


void RobotState_Init(void);
bool HardwareReady(void);

static void updatePower(const RC_ctrl_t *rc);
static void updateMode(void);
static void updateYawMode(const RC_ctrl_t *rc);

Tipping_e Tipping_detection(const INS_t *ins);
const RobotState_t* get_robotstate_point(void);
void RobotTotalState_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif
