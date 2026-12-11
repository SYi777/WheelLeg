# BubinGimbal 步兵云台电控

STM32F407IGHx + FreeRTOS，包含云台双环、视觉目标跟踪、发射控制和VOFA串口调试。

2026-11-07已迁入验证过的Yaw底盘小陀螺补偿，默认开启；当前工作分支与迁移范围见[当前工程交接](docs/handoff-current.md)。

2026-10-29重构以已推送的 **5cac6ab** 为行为基线。模块边界、当前参数和验证范围见[重构说明](docs/refactor-2026-10-29.md)。原README完整保存在[历史调参记录](docs/checkpoints/2026-10-29-before-refactor-readme.md)，里面的旧默认值不代表当前固件。

## 代码入口

| 文件 | 职责 |
| --- | --- |
| `Task/gimbal_task.c` | 云台2 ms主循环、遥控/视觉目标、控制顺序、CAN输出 |
| `Control/gimbal_config.h` | 双环PID、输出限制、周期、机械限位和遥控灵敏度 |
| `Control/gimbal_pitch.c` | Pitch重力补偿、积分分离、抗饱和与合成输出 |
| `Control/gimbal_yaw.c` | Yaw帧差分估速、速度前馈、跳变轨迹、积分与输出 |
| `Control/gimbal_friction.c` | 两轴共用的静止判断和静摩擦启动补足 |
| `Control/gimbal_math.c` | 角度归一化、编码器换算和角度环PID |
| `Task/shoot_task.c` | 摩擦轮/拨弹、开火门控、限频、掉速事件和延迟观测 |
| `Task/vofa_task.c` | VOFA命令、参数写入、通道快照、USART6接收、DMA上传和测试波形 |
| `Task/vofa_protocol.c` | 无硬件依赖的文本解析及JustFloat编码 |
| `Task/vofa_config.h` | VOFA总上传开关和附加诊断开关 |

控制顺序保持为：读取反馈 → 更新目标 → Pitch限位 → Yaw控制 → Pitch控制 → 发射门控 → CAN输出。

门控实现属于发射模块，但仍由云台任务在Pitch限幅后每2 ms提交快照并调用；拨弹任务每5 ms读取允许结果。不能直接把门控检查搬进5 ms拨弹循环，否则会改变10 ms保持时间的判定节奏。

## 当前主要参数

- 双环参数、Pitch/Yaw输出上限24000/30000：`Control/gimbal_config.h`。
- Pitch重力gain=2500、offset=1.16 rad、两个方向摩擦门槛750：`Control/gimbal_pitch.c`。
- Yaw位置环Kp=0.017；速度前馈0.76、估速上限1.5 rad/s；跳变加速度87 rad/s²、速度8 rad/s、惯量系数140：`Control/gimbal_yaw.c`及双环配置。
- Yaw底盘补偿默认开启，低通50 ms、门限0.5～1.0 rad/s；视觉帧差分估速最短间隔15 ms：`Control/gimbal_yaw.c`。
- 单次拨弹41 ms，自瞄/手瞄连发最小启动间隔250/200 ms：`Task/shoot_task.c`。
- 实测散布0.006 rad、阈值放宽1.5、误差封顶0.0224 rad、低于0.0052 rad禁发：同上。

运行中调参只改RAM，重启恢复源码值。原有调试变量名保留，例如`pitch_gravity_config`、`pitch_control_debug`、`yaw_ff_speed_gain`、`yaw_friction_state`和`yaw_traj_debug`。

## VOFA

VOFA+直接连接DAP串口：460800、8N1、无流控、JustFloat。默认16通道、2 ms目标上传周期；开启诊断后27通道、4 ms。最后两个通道是板端时间戳（ms）和帧序号。烧录新版后，电脑端也必须改为460800。通道表与命令见[VOFA_TUNING.md](VOFA_TUNING.md)。

文本命令和通道编号不变。普通上传每帧68字节，2 ms约34 KB/s，占460800、8N1容量约73.8%；诊断帧112字节一帧要2.43 ms，最小周期为4 ms，约28 KB/s，占约60.8%。曾用921600，实车上DAP虚拟串口在烧录、调试或串口重连后接收会卡死（下行正常、上行无数据，拔插DAP才恢复），因此降到460800，是否足够稳定仍待实车确认。帧长不能是64字节的整数倍（预防USB虚拟串口满包不收尾），`vofa_protocol.h`里有编译期检查。VOFA任务以1 ms节拍轮询，周期上传不再因命令额外插帧；实际频率仍受调度和串口转接器影响，不能把VOFA的Δt当作板端时间戳；实际帧间隔请看时间戳通道I14（诊断开启时I25）。

I7仍为正向拨弹执行标志；默认I12/I13为掉速发射标志和延迟ms，诊断开启时分别在I23/I24。延迟-1表示等待或无配对，-2表示无法可靠对应，关轮、反转或遥控掉线后重新测量；这是已有观测限制。掉速事件不等同于独立出膛传感器反馈。

## 构建与测试

日常使用VS Code、CMake、Ninja和ARM GCC；工具链在PATH中，或设置`ARM_GCC_PATH`。

```powershell
rtk proxy cmake --preset Debug
rtk proxy cmake --build --preset Debug
rtk proxy cmake --build --preset Release
rtk proxy python -X utf8 tests/host/test_pitch_integral.py
rtk proxy python -X utf8 tests/host/test_tuning.py
rtk proxy python -X utf8 tests/host/test_tuning_uart.py
rtk proxy python -X utf8 tests/host/test_auto_fire_interval.py
rtk proxy python -X utf8 tests/host/test_shot_detection.py
rtk proxy python -X utf8 tests/host/test_ins_gyro_stats.py
rtk proxy python -X utf8 tests/host/test_refactor_structure.py
```

产物位于`build/Debug`和`build/Release`。普通Build只构建；烧录需明确执行现有`Flash-Debug`/`Flash-Release`目标或`tools/flash.ps1`，不自动连接、复位或使能车辆。

CMake源清单`cmake/sources.cmake`与Keil源清单`MDK-ARM/standard_robot.uvprojx`已同步。Keil仍需原ARMCC5工具链与器件包，本次以GCC构建验证。

控制回归比较14,607个控制周期和376次门控检查的浮点位模式及电机输出。宿主测试和构建不代替实车时序、通信与稳定性验证。

## 总线

| 总线 | 内容 | CAN ID |
| --- | --- | --- |
| CAN1 | Yaw/Pitch/拨弹控制与反馈 | 0x1FF；0x205/0x206/0x207 |
| CAN1 | 发给底盘的遥控与模式 | 0x003 |
| CAN2 | 摩擦轮控制与反馈 | 0x200；0x201/0x202 |
| CAN2 | 视觉下发目标和允许开火 | 0x005 |
| CAN2 | 电控上传四元数 | 0x006 |

重构未修改四元数打包、CAN ID、通信任务或CAN初始化。
