/**
 * @file shoot_task.c
 * @brief 发射控制任务
 * @Auther Jing Yuhang   jyh16213839418@163.com
 * @version 0.2
 * @date 2025-12-21
 *
 *
 * 功能定义：云台摩擦轮和拨弹轮电机控制
 * 支持手动遥控器控制、自动视觉自瞄控制
 * 单次拨弹按41 ms脉冲执行；开火门控和掉速检测只使用本模块的状态
 */
#include "cmsis_os.h"
#include "pid.h"
#include "remote_control.h"
#include "NX_communicate.h"
#include "Robot_Information.h"
#include "robot_total_mode.h"
#include "CAN_recieve_send.h"
#include "INS_task.h"
#include "shoot_task.h"
#include "gimbal_task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

//任务时长常量
#define SHOOT_TASK_INIT_TIME 500
#define SHOOT_CTRL_TIME 5

static TickType_t shootOneStartTime = 0;
#define SHOOT_ONE_DURATION_TICKS pdMS_TO_TICKS(41)  // 单次拨弹持续41 ms
#define AUTO_FIRE_MIN_INTERVAL_TICKS pdMS_TO_TICKS(50) // 自瞄两次拨弹启动至少间隔50 ms
// 手瞄连发最小间隔：50 ms对应每秒最多启动20次拨弹；调慢可改为200 ms（每秒5次）或250 ms（每秒4次）。
#define MANUAL_BURST_INTERVAL_MS 50U
#define MANUAL_BURST_MIN_INTERVAL_TICKS pdMS_TO_TICKS(MANUAL_BURST_INTERVAL_MS)
static TickType_t autoFireLastStartTime;
static uint8_t autoFireHasStarted;
static TickType_t manualBurstLastStartTime;
static uint8_t manualBurstHasStarted;
static uint8_t manualBurstOn;


// 摩擦轮目标转速 (rpm)：直接按实测转速闭环，装裁判系统 17mm 测速模块后微调此值，使弹速稳在 23.2~23.8 m/s（规则上限 25 m/s）
#define FRIC_TARGET_RPM_DEFAULT 6700.0f
#define FRIC_TARGET_RPM_MAX     9000.0f
#define FRIC_STOP_DEADBAND_RPM  50.0f

// 电机速度环 PID（摩擦轮直接使用 rpm 单位，拨弹轮保持原标定单位）
#define M3508_MOTOR_SPEED_PID_KP 12.0f
#define M3508_MOTOR_SPEED_PID_KI 0.15f
#define M3508_MOTOR_SPEED_PID_KD 0.0f

#define M2006_MOTOR_SPEED_PID_KP 20000.0f
#define M2006_MOTOR_SPEED_PID_KI 0.0f   //不要这个积分项，否则连续发射停止后还会转
#define M2006_MOTOR_SPEED_PID_KD 1000.0f

// C620电调（M3508）协议电流上限为16384，C610电调（M2006）协议电流上限为10000
#define MAX_MOTOR_3508_CURRENT 16384.0f
#define MAX_MOTOR_2006_CURRENT 10000.0f

#define M3505_MOTOR_SHOOT_SPEED_PID_MAX_OUT    MAX_MOTOR_3508_CURRENT  // PID总输出最大值
#define M3505_MOTOR_SHOOT_SPEED_PID_MAX_IOUT   2500.0f                 // 足够消除不同电池电压下的稳态静差

#define M2006_MOTOR_SPEED_PID_MAX_OUT          MAX_MOTOR_2006_CURRENT  // PID总输出最大值
#define M2006_MOTOR_SPEED_PID_MAX_IOUT         2000.0f                 // PID积分项最大值

#define SHOOT_M2006_MOTOR_RPM_TO_VECTOR (0.000415809748903494517209f/5)

static const fp32 fric_motor_speed_pid[3] = {M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, M3508_MOTOR_SPEED_PID_KD};
static const fp32 trigger_motor_speed_pid[3] = {M2006_MOTOR_SPEED_PID_KP, M2006_MOTOR_SPEED_PID_KI, M2006_MOTOR_SPEED_PID_KD};

//拨弹轮电机模式枚举类型
enum TriggerMode_e{
    TriggerMode_e_Stop,         //停止发射
    TriggerMode_e_ShootOne,     // 单次41 ms拨弹脉冲，不按编码器圈数闭环
    TriggerMode_e_ShootMulti,   // 手瞄连发：按最小间隔重复单次拨弹，不持续转动
    TriggerMode_e_StuckSolve,
};

static const CAN_Send_to_MCU *nx_p;
static const RC_ctrl_t *rc_p;
static int16_t trigger_state=3;//拨杆状态
static int16_t wheel=0;		   //拨轮值

// 摩擦轮开启
bool_t fricOn=0;
// 在线可调摩擦轮目标转速 (rpm)，可在调试器 Live Watch 中直接修改标定弹速
volatile fp32 fric_target_rpm = FRIC_TARGET_RPM_DEFAULT;
//拨弹轮开启
uint8_t triggerOn=0;

extern volatile uint8_t  rc_online;
extern volatile uint8_t data_ready;

static enum TriggerMode_e triggerMode;

static int16_t giveShootCurrent[2];
static volatile int16_t giveTriggerCurrent;

static fp32 wantedVShootMotor[2],wantedVTriggerMotor;
static fp32 presentVShootMotor[2],presentVTriggerMotor;

static pid_type_def shootMotorPIDs[2],triggerMotorPID;

static void initShootPIDs(void);
static void getInstruction(void);
static void initShootModes(void);
static void triggerModeChange(void);
static void fricModeChange(void);
void setSpeed(void);
static void calcCurrent(void);
static void getShootMotorSpeed(void);
static void tryStartAutoShot(TickType_t now);
static uint8_t manualBurstRequested(void);
static void updateManualBurst(TickType_t now);

void shoot_task(void const *pvParameters)
{
    osDelay(SHOOT_TASK_INIT_TIME);

    initShootPIDs();    //初始化PID
    initShootModes();   //初始化发射状态

    rc_p = get_remote_control_point();    //获取遥控器数据和NNX数据指针
    nx_p = get_nx_control_point();

    const TickType_t shoot_period_ticks = pdMS_TO_TICKS(SHOOT_CTRL_TIME);
    TickType_t last_wake_tick = xTaskGetTickCount();

    while(1)
    {
        getInstruction();

        fricModeChange();           //摩擦轮状态改变

        triggerModeChange();        //拨弹轮状态转变

        setSpeed();

        getShootMotorSpeed();

        calcCurrent();                   //计算PID

        // 轮腿发射机构：摩擦轮(0x200->0x201/0x202)与拨弹2006(0x1FF->0x207)均挂载在云台CAN2，同拍200Hz下发
        CAN_cmd_shoot(giveShootCurrent[0], giveShootCurrent[1]);
        CAN_cmd_trigger(giveTriggerCurrent);

        // 按固定5 ms节拍调度；若被高优先级任务拖晚，则从当前时刻重新排期，不追赶积压周期。
        const TickType_t now_tick = xTaskGetTickCount();
        if ((TickType_t)(now_tick - last_wake_tick) >= shoot_period_ticks)
        {
            last_wake_tick = now_tick;
        }
        vTaskDelayUntil(&last_wake_tick, shoot_period_ticks);
    }
}

static void initShootPIDs(void)
{
    uint8_t i;
    for(i=0;i<2;i++)
        PID_init(&shootMotorPIDs[i],PID_POSITION,fric_motor_speed_pid,M3505_MOTOR_SHOOT_SPEED_PID_MAX_OUT,M3505_MOTOR_SHOOT_SPEED_PID_MAX_IOUT);

    PID_init(&triggerMotorPID,PID_POSITION,trigger_motor_speed_pid,M2006_MOTOR_SPEED_PID_MAX_OUT,M2006_MOTOR_SPEED_PID_MAX_IOUT);
}
uint8_t fire_t;
//添加NX控制发射
static void getInstruction(void)
{
    trigger_state=rc_p->rc.s[1];//拨杆，摩擦轮
    wheel		 =rc_p->rc.ch[4];
    //拨轮大于某值连发，小于某值单发
    //左拨杆 上：开摩擦轮 中：关 下：nx接管，并且改变总状态机以改变robotauto
    if(robotIsAuto())//自动模式
    {
        // 自瞄统一由拨弹状态机读取门控并限频，收帧路径不再直接启动单发。
        fire_t = 0;
    }
}

//摩擦轮状态机
static void fricModeChange(void)
{
    fricOn = 0;

    // 遥控器离线时强制关闭摩擦轮，避免断控后摩擦轮继续保持满速空转
    if (rc_online == 0)
    {
        return;
    }

    // 第一步：先按遥控器决定摩擦轮开不开（和原来的逻辑一样）
    if (trigger_state == 1)          // 左拨杆打上：手瞄发弹，开
    {
        fricOn = 1;
    }
    else if (trigger_state == 3)     // 左拨杆打中间：关
    {
        fricOn = 0;
    }
    else if (trigger_state == 2)     // 左拨杆打下：进自瞄，开
    {
        fricOn = 1;
    }

    if (rc_p->mouse.press_r == 1)    // 按住鼠标右键：开
    {
        fricOn = 1;
    }

    // 第二步：在自瞄模式下，如果只需要瞄准、不需要发射，就把摩擦轮关掉
    if (robotIsAuto() == 1)
    {
        // 情况一：正在用串口模拟视觉指令。串口模拟本来就不能开火，所以不开摩擦轮
        if (NX_GetSource() == NX_SOURCE_UART)
        {
            fricOn = 0;
        }

        // 情况二：视觉在 rev 的最低位填了 1，表示这次只瞄准、不发射
        if ((nx_p->rev & 0x0001) == 1)
        {
            fricOn = 0;
        }
    }
}

/* 自瞄单发的唯一入口：从实际启动时刻计间隔，首发无需等待。
 * 冷却期间不排队；开轮、模式切换和重复视觉帧都不重置上次启动时间。
 */
static void tryStartAutoShot(TickType_t now)
{
    if (triggerMode != TriggerMode_e_Stop || !fricOn || !robotIsAuto())
        return;
    if (shoot_fire_allowed() != 1)
        return;
    if (autoFireHasStarted &&
        (TickType_t)(now - autoFireLastStartTime) < AUTO_FIRE_MIN_INTERVAL_TICKS)
        return;

    triggerMode = TriggerMode_e_ShootOne;
    shootOneStartTime = now;
    autoFireLastStartTime = now;
    autoFireHasStarted = 1;
}

/* 鼠标左键和遥控拨轮都属于手瞄连发；反转操作优先退出连发。 */
static uint8_t manualBurstRequested(void)
{
    // 反转解堵不能被按住的鼠标左键覆盖。
    if (wheel < -50)
    {
        return 0;
    }
    // 遥控拨轮进入连发区间。
    if (wheel > 400)
    {
        return 1;
    }
    // 鼠标左键按住时也沿用相同的限速。
    if (rc_p->mouse.press_l == 1)
    {
        return 1;
    }
    return 0;
}

/* 从每次实际拨弹启动计MANUAL_BURST_INTERVAL_MS间隔，首发立即执行，松开再按也不重置冷却。 */
static void updateManualBurst(TickType_t now)
{
    TickType_t elapsed = now - manualBurstLastStartTime;
    // 本次拨弹尚未结束，保持原41 ms动作，不因为重复请求而延长。
    if (manualBurstOn)
    {
        // 还在本次拨弹持续时间内，保留当前脉冲。
        if (elapsed < SHOOT_ONE_DURATION_TICKS)
        {
            return;
        }
        manualBurstOn = 0;
    }
    // 已经启动过拨弹时，必须等满间隔；不能补发积压的请求。
    if (manualBurstHasStarted)
    {
        // 冷却未满时维持停止，快速松开重按也不能提前启动。
        if (elapsed < MANUAL_BURST_MIN_INTERVAL_TICKS)
        {
            return;
        }
    }
    manualBurstLastStartTime = now;
    manualBurstHasStarted = 1;
    manualBurstOn = 1;
}

//拨弹轮状态机
static void triggerModeChange(void)
{
    static uint8_t shootOneLatched = 0;
    static uint8_t lastmode = TriggerMode_e_Stop;
    static TickType_t currentTick = 0;
    if(!fricOn)
    {
        triggerMode = TriggerMode_e_Stop;
        manualBurstOn = 0;
        return;
    }

    currentTick = xTaskGetTickCount();

    // 手动连发切入自瞄时也必须经过自瞄的间隔检查。
    if (robotIsAuto() && triggerMode == TriggerMode_e_ShootMulti)
        triggerMode = TriggerMode_e_Stop;

    if(lastmode != triggerMode)
    {
        lastmode = triggerMode;
        // 手动单发沿用原计时；自瞄已在统一入口记录实际启动时间。
        if(triggerMode == TriggerMode_e_ShootOne && !robotIsAuto())
        {
            shootOneStartTime = currentTick;
        }
    }

    switch(triggerMode)
    {
        case TriggerMode_e_Stop:
            // 鼠标控制发射
            if (rc_p->mouse.press_l == 1 && !robotIsAuto())
            {
                triggerMode = TriggerMode_e_ShootMulti;
            }
            if((robotIsAuto() == 1))
            {
                tryStartAutoShot(currentTick);
            }
            else //手动模式手柄
            {
                if(wheel >= 50 && wheel <= 400)
                {
                    if(!shootOneLatched)
                    {
                        triggerMode = TriggerMode_e_ShootOne;
                        shootOneLatched = 1;
                    }
                }
                else if(wheel > 400)  // 摇杆在连发区间
                {
                    triggerMode = TriggerMode_e_ShootMulti;
                }
                else if(wheel < -50)
                {
                    triggerMode = TriggerMode_e_StuckSolve;
                }
                else
                {
                    shootOneLatched = 0; // 退回死区才允许下一次单发
                }
            }
            break;

        case TriggerMode_e_ShootOne:
            if((currentTick - shootOneStartTime) >= SHOOT_ONE_DURATION_TICKS)
            {
                triggerMode = TriggerMode_e_Stop;
            }
            break;

        case TriggerMode_e_ShootMulti:
            // 两种手瞄连发请求都已释放，立即停下；不在冷却后自动补发。
            if (!manualBurstRequested())
            {
                triggerMode = TriggerMode_e_Stop;
            }
            break;

        case TriggerMode_e_StuckSolve:
            // 卡弹解决状态
            if(wheel>=-50)
            {
                triggerMode = TriggerMode_e_Stop;
            }
            // 解决完成后回到停止状态
            break;

        default:
            triggerMode = TriggerMode_e_Stop;
            break;
    }

    // 连发模式只更新有限时长的拨弹脉冲；其他模式清掉脉冲但保留上次启动时间。
    if (triggerMode == TriggerMode_e_ShootMulti)
    {
        updateManualBurst(currentTick);
    }
    else
    {
        manualBurstOn = 0;
    }
}

static void initShootModes(void)
{
    //初始化指令
    fricOn=0;
    triggerOn=0;
    triggerMode=TriggerMode_e_Stop;
    autoFireLastStartTime = 0;
    autoFireHasStarted = 0;
    manualBurstLastStartTime = 0;
    manualBurstHasStarted = 0;
    manualBurstOn = 0;
}

//速度设置
void setSpeed(void)
{
    if (fricOn != 0)
    {
        // 读取并限幅目标转速，防止调试器误填负值或超高转速导致反转或严重超速
        fp32 target_rpm = fric_target_rpm;
        if (!isfinite(target_rpm))
        {
            target_rpm = FRIC_TARGET_RPM_DEFAULT;
        }
        if (target_rpm < 0.0f)
        {
            target_rpm = 0.0f;
        }
        if (target_rpm > FRIC_TARGET_RPM_MAX)
        {
            target_rpm = FRIC_TARGET_RPM_MAX;
        }
        wantedVShootMotor[0] = target_rpm;
        wantedVShootMotor[1] = -target_rpm;
    }
    else
    {
        wantedVShootMotor[0] = 0.0f;
        wantedVShootMotor[1] = 0.0f;
    }

    if(triggerMode==TriggerMode_e_ShootOne)
    {
        triggerOn=1;
    }
    // 手瞄连发在单个冷却周期内只执行一次41 ms拨弹，其余时间目标速度为0。
    else if(triggerMode==TriggerMode_e_ShootMulti)
    {
        triggerOn=manualBurstOn;
    }
    else if(triggerMode==TriggerMode_e_StuckSolve)
    {
        triggerOn=1;
    }
    else
    {
        triggerOn=0;
    }

    if(triggerOn)
    {
        if(triggerMode==TriggerMode_e_StuckSolve)
        {
            wantedVTriggerMotor = -0.525;
        }
        else
        {
            wantedVTriggerMotor = 0.525;
        }
    }
    else
    {
        wantedVTriggerMotor = 0;
    }
}

static void calcCurrent(void)
{
    // 遥控器离线时清零摩擦轮和拨弹电机电流，并清空PID内部状态，防止断控失控或恢复瞬间冲击
    if (!rc_online)
    {
        PID_clear(&shootMotorPIDs[0]);
        PID_clear(&shootMotorPIDs[1]);
        PID_clear(&triggerMotorPID);
        giveShootCurrent[0] = 0;
        giveShootCurrent[1] = 0;
        giveTriggerCurrent = 0;
        return;
    }

    for (int i = 0; i < 2; i++)
    {
        // 关摩擦轮且轮子已基本停稳时清空积分并断流，避免残余积分引起停转后反转或啸叫
        if (fricOn == 0)
        {
            if (fabsf(presentVShootMotor[i]) < FRIC_STOP_DEADBAND_RPM)
            {
                PID_clear(&shootMotorPIDs[i]);
                giveShootCurrent[i] = 0;
                continue;
            }
        }
        PID_calc(&shootMotorPIDs[i], presentVShootMotor[i], wantedVShootMotor[i]);
        giveShootCurrent[i] = (int16_t)shootMotorPIDs[i].out;
    }

    PID_calc(&triggerMotorPID,presentVTriggerMotor,wantedVTriggerMotor);
    giveTriggerCurrent=triggerMotorPID.out;
}

static void getShootMotorSpeed(void)
{
    for (int i = 0; i < 2; i++)
    {
        // 摩擦轮直接以电机实际转速 (rpm) 作为速度环反馈
        presentVShootMotor[i] = (fp32)get_shoot_motor_measure_point(i)->speed_rpm;
    }
    presentVTriggerMotor=get_trigger_motor_measure_point()->speed_rpm*SHOOT_M2006_MOTOR_RPM_TO_VECTOR;
}

bool_t get_fric(void)
{
    return fricOn;
}


/* 视觉自瞄开火门控，大致以目标距离作为自变量，角度误差拟合一个直线 */
#define FIRE_YAW_HALF_M_DEFAULT    0.0675f  // 装甲板横宽13.5cm的一半6.75cm
#define FIRE_PITCH_HALF_M_DEFAULT  0.0615f  // 装甲板竖向投影约12.3cm的一半6.15cm
#define FIRE_SPREAD_RAD_DEFAULT    0.006f    // 发射散布角
#define FIRE_MIN_RAD_DEFAULT       0.0052f // 约0.3°，算出来比它还小说明太远打不准，不开火
#define FIRE_MAX_RAD_DEFAULT       0.0224f // 约1.28°，近处允许误差封顶
#define FIRE_HOLD_MS_DEFAULT       10U     // 误差连续在范围内满这么久才开火，必须小于视觉帧间隔约42ms
#define FIRE_FRAME_TIMEOUT_MS      100U    // 视觉帧超过这么久没更新，视为视觉掉线，不开火
#define FIRE_DISTANCE_MIN_CM       30U     // 距离小于30cm视为无效（包括0，即视觉没给距离）
#define FIRE_DISTANCE_MAX_CM       1500U   // 距离超过15m视为数据错误
#define FIRE_DISTANCE_DEFAULT_M    3.0f    // 距离无效时按3m算允许误差，视觉还没下发距离时也能开火
#define FIRE_LOOSEN 1.5f // 实车门控放宽系数，先乘再执行封顶和禁发下限判断

// 开火门控参数，可在调试器里修改
volatile fp32 fire_yaw_half_m = FIRE_YAW_HALF_M_DEFAULT;
volatile fp32 fire_pitch_half_m = FIRE_PITCH_HALF_M_DEFAULT;
volatile fp32 fire_spread_rad = FIRE_SPREAD_RAD_DEFAULT;
volatile fp32 fire_min_rad = FIRE_MIN_RAD_DEFAULT;
volatile fp32 fire_max_rad = FIRE_MAX_RAD_DEFAULT;
volatile uint32_t fire_hold_ms = FIRE_HOLD_MS_DEFAULT;
volatile fire_gate_debug_t fire_gate_debug; // 每周期刷新，只供观察
// 最近一帧视觉数据中与开火有关的部分
static uint8_t fire_frame_valid;     // 0表示还没收到过视觉帧
static uint32_t fire_frame_time;     // 收到这一帧的时间，ms
static uint8_t fire_frame_source;    // 这一帧来自CAN还是串口模拟
static uint8_t fire_frame_fire;      // 视觉的fire字节，1表示视觉允许开火
static uint16_t fire_frame_rev;      // 视觉的rev字段：bit0只瞄准不发射，bit1~15距离（cm）
// 对准保持计时
static uint8_t fire_hold_valid;      // 0表示还没开始计时
static uint32_t fire_hold_start;     // 本次对准从什么时候开始，ms
static volatile uint8_t fire_allowed; // 本周期是否允许开火，发射任务读取

void shoot_record_fire_frame(const CAN_Send_to_MCU *frame, uint8_t source, uint32_t now_ms)
{
    fire_frame_time = now_ms;
    fire_frame_source = source;
    fire_frame_fire = frame->fire;
    fire_frame_rev = (uint16_t)frame->rev; // 按无符号数解析各位
    fire_frame_valid = 1;
}

static fp32 calcFireThreshold(fp32 halfSize, fp32 distance)
{
    // 距离较远时角度很小，直接用 半宽/距离 代替反正切，误差可以忽略
    const fp32 threshold = FIRE_LOOSEN * (halfSize / distance - fire_spread_rad);

    // 参数填错导致结果不是有效数字，返回0，后面会判定为不开火
    if (!isfinite(threshold))
    {
        return 0.0f;
    }

    // 近处允许误差封顶，避免阈值太宽乱打
    if (threshold > fire_max_rad)
    {
        return fire_max_rad;
    }

    return threshold;
}

static uint8_t checkFireWindow(const shoot_fire_input_t *input, fire_gate_debug_t *debug)
{
    // 不在自瞄、遥控掉线或无力时，不开火
    if (input->automatic == 0)
    {
        return 0;
    }
    if (input->remote_online == 0)
    {
        return 0;
    }
    if (input->pitch_powerless == 1)
    {
        return 0;
    }

    // 还没收到过视觉帧
    if (fire_frame_valid == 0)
    {
        return 0;
    }

    // 串口模拟只用于调云台，不允许开火
    if (fire_frame_source != NX_SOURCE_CAN)
    {
        return 0;
    }

    // 视觉帧太久没更新，可能视觉已掉线，不能沿用旧的开火请求
    const uint32_t frameAge = input->now_ms - fire_frame_time;
    debug->frame_age_ms = frameAge;
    if (frameAge > FIRE_FRAME_TIMEOUT_MS)
    {
        return 0;
    }
    debug->frame_fresh = 1;

    // 视觉没有允许开火（例如没识别到目标）
    if (fire_frame_fire != 1)
    {
        return 0;
    }
    debug->vision_fire = 1;

    // 视觉要求这次只瞄准不发射
    const uint16_t aimOnly = fire_frame_rev & 0x0001;
    if (aimOnly == 1)
    {
        return 0;
    }

    // 取出距离：rev的bit1~15，单位cm；0表示视觉没给距离
    const uint16_t distanceCm = fire_frame_rev >> 1;
    uint8_t distanceValid = 1;

    // 距离太小：包括0（视觉没给距离，例如视觉那边还没改协议），按无效处理
    if (distanceCm < FIRE_DISTANCE_MIN_CM)
    {
        distanceValid = 0;
    }
    // 距离大得不合理，按数据错误处理
    if (distanceCm > FIRE_DISTANCE_MAX_CM)
    {
        distanceValid = 0;
    }

    // 距离有效：用视觉给的距离；无效：按默认3m算允许误差，照常判断能不能开火
    fp32 distance = FIRE_DISTANCE_DEFAULT_M;
    if (distanceValid == 1)
    {
        distance = (fp32)distanceCm * 0.01f;
    }
    else
    {
        debug->distance_fallback = 1;
    }
    debug->distance_m = distance;
    debug->distance_valid = distanceValid;

    // 按距离算两个轴的允许误差
    const fp32 yawThreshold = calcFireThreshold(fire_yaw_half_m, distance);
    const fp32 pitchThreshold = calcFireThreshold(fire_pitch_half_m, distance);
    debug->yaw_threshold_rad = yawThreshold;
    debug->pitch_threshold_rad = pitchThreshold;

    // 下限或上限填错（不是有效数字），不开火
    if (!isfinite(fire_min_rad))
    {
        return 0;
    }
    if (!isfinite(fire_max_rad))
    {
        return 0;
    }
    // 允许误差比下限还小，说明太远打不准，不开火
    if (yawThreshold < fire_min_rad)
    {
        return 0;
    }
    if (pitchThreshold < fire_min_rad)
    {
        return 0;
    }
    debug->threshold_ok = 1;

    // 两个轴离目标角各差多少，Pitch目标已经过限幅
    const fp32 yawError = fabsf(radFormat(input->yaw_target_rad - input->yaw_actual_rad));
    const fp32 pitchError = fabsf(radFormat(input->pitch_target_rad - input->pitch_actual_rad));
    debug->yaw_error_rad = yawError;
    debug->pitch_error_rad = pitchError;

    // Yaw还没对准
    if (yawError > yawThreshold)
    {
        return 0;
    }
    // Pitch还没对准
    if (pitchError > pitchThreshold)
    {
        return 0;
    }
    debug->aimed = 1;

    return 1;
}

void shoot_update_fire_gate(const shoot_fire_input_t *input)
{
    fire_gate_debug_t debug = {0};
    const uint8_t inWindow = checkFireWindow(input, &debug);

    // 本周期条件不满足：计时清零，不允许开火
    if (inWindow == 0)
    {
        fire_hold_valid = 0;
        fire_allowed = 0;
        fire_gate_debug = debug;
        return;
    }

    // 刚满足条件：从现在开始计时
    if (fire_hold_valid == 0)
    {
        fire_hold_start = input->now_ms;
        fire_hold_valid = 1;
    }

    // 保持时间还不够，继续等
    const uint32_t holdTime = input->now_ms - fire_hold_start;
    debug.hold_ms = holdTime;
    if (holdTime < fire_hold_ms)
    {
        fire_allowed = 0;
        fire_gate_debug = debug;
        return;
    }

    fire_allowed = 1;
    debug.allowed = 1;
    fire_gate_debug = debug;
}

uint8_t shoot_fire_allowed(void)
{
    return fire_allowed;
}
