# VOFA 平衡调试通道

USART1：PA9 为 TX，PA10 为 RX；当前只发送。串口参数 **115200、8N1**。无线串口模块的接收端接 PA9，双方共地。VOFA+ 选择对应串口与 **JustFloat** 协议。帧尾为 `00 00 80 7F`。

## 当前模式：起身、右腿、轮电机与控制总闸诊断（约 56 Hz，40 通道）

`Applications/VOFA_Telemetry.c` 中 `VOFA_RIGHT_LEG_DIAG=1`。每帧 40 个小端 float32 和帧尾，共 164 字节；发送间隔 18 ms，在 115200 8N1 下占用约 79% 的串口带宽。前 33 个通道保持与 `vofa+.csv` 一致，新增 33～39 用于分析起身时 LQR 的姿态和位置状态。VOFA 需按 40 通道重新建通道组并另存 CSV。时间 `time` 的相邻差值若经常大于 0.018 s，说明丢帧或无线链路跟不上；缺样本不等于机器人掉电。

| 通道 | 名称 | 来源及单位 |
| ---: | --- | --- |
| 0 | time | `HAL_GetTick()/1000`，s |
| 1 | ctrl_ok | 控制总闸，1 = 平衡控制输出有效 |
| 2 | LtL | 左腿轮心到髋轴长度，mm |
| 3 | LtR | 右腿轮心到髋轴长度，mm |
| 4 | dLtL | 左腿伸缩速度，mm/s |
| 5 | dLtR | 右腿伸缩速度，mm/s |
| 6 | FspringL | 左腿长度 PD 项，N |
| 7 | FspringR | 右腿长度 PD 项，N |
| 8 | FoutL | 左腿 VMC 分配后的轴向力，N |
| 9 | FoutR | 右腿 VMC 分配后的轴向力，N |
| 10 | qR0 | 右前关节进入 FK 的角度 `-processed_pos`，rad |
| 11 | qR1 | 右后关节进入 FK 的角度 `-processed_pos`，rad |
| 12 | dqR0 | 右前关节进入雅可比的角速度 `-fb.velocity`，rad/s |
| 13 | dqR1 | 右后关节进入雅可比的角速度 `-fb.velocity`，rad/s |
| 14 | cmdR0 | 右前电机 MIT 前馈力矩，电机符号，N·m |
| 15 | cmdR1 | 右后电机 MIT 前馈力矩，电机符号，N·m |
| 16 | fbR0 | 右前电机反馈力矩，电机符号，N·m |
| 17 | fbR1 | 右后电机反馈力矩，电机符号，N·m |
| 18 | gyroZ | IMU 机体系 Z 轴角速度，rad/s |
| 19 | yaw | 累计偏航角，rad |
| 20 | vL | 左轮推算前向速度，m/s |
| 21 | vR | 右轮推算前向速度，m/s |
| 22 | wheelCmdL | 左轮 C620 电流指令原始值 |
| 23 | wheelCmdR | 右轮 C620 电流指令原始值 |
| 24 | wheelFbL | 左轮 C620 电流反馈原始值 |
| 25 | wheelFbR | 右轮 C620 电流反馈原始值 |
| 26 | gateMask | 当前总闸条件位图；正常时为 `1023`，位定义见下表 |
| 27 | gateDropMask | 最近一次 `ctrl_ok` 从 1 变 0 时的条件位图；保持到下次掉闸，短暂掉闸也能回看 |
| 28 | hipStateMask | 髋电机在线、使能、故障位图；位定义见下文 |
| 29 | hipAgeMax | 四个髋电机中最长的反馈间隔，ms；大于 200 ms 时总闸会因髋反馈超时关闭 |
| 30 | wheelAgeMax | 左右轮中最长的反馈间隔，ms；轮反馈超时目前不直接关总闸，但可判断轮与髋反馈是否同时中断 |
| 31 | canErrorMask | FDCAN 协议状态位图：位 0/1 是髋/轮总线 BusOff，位 2/3 是 ErrorPassive，位 4/5 是 Warning；0 表示两条总线均无这些标志 |
| 32 | fkStatus | `左腿 FKStatus + 4 × 右腿 FKStatus`；各状态 0 = OK，1 = 无解，2 = 超出夹角范围，3 = 奇异 |
| 33 | phi | 机身模型俯仰角 `bal_left.phi`，rad |
| 34 | dphi | 机身模型俯仰角速度 `bal_left.dphi`，rad/s |
| 35 | theta | 双腿平均世界系腿角 `bal_sh.theta`，rad |
| 36 | dtheta | 双腿平均世界系腿角速度 `bal_sh.dtheta`，rad/s |
| 37 | x | 控制器的轮心位置积分 `bal_sh.x`，m；不等于实测车身位移 |
| 38 | wheelLQR | `bal_left.T`，轮 LQR 输出，N·m；已含电机极性换算 |
| 39 | hipLQR | `bal_left.Tp/1000`，公共髋 LQR 输出，N·m；轴向力及左右分配前 |

`gateMask` 与 `gateDropMask` 的位为 1 表示条件通过；总闸正常时 10 位全为 1，即十进制 `1023`。`gateDropMask` 为 0 表示上电以来尚未发生过从 1 到 0 的掉闸。

| 位 | 值 | 为 1 的条件 |
| ---: | ---: | --- |
| 0～3 | 1、2、4、8 | 对应 0～3 号髋电机在线、已使能、无故障且反馈未超时；任一位为 0 即该电机未满足全部条件 |
| 4～5 | 16、32 | 左、右腿正运动学状态为 `FK_OK` |
| 6～7 | 64、128 | 左、右腿雅可比有效 |
| 8 | 256 | 遥控器在线 `rc_online=1` |
| 9 | 512 | 当前模式为 `CommonCar` |

`hipStateMask` 的位 0～3 分别表示四个髋电机 `fb.enabled`，位 4～7 分别表示 `fb.fault`，位 8～11 分别表示 `online`。例如无故障且四台在线、使能时为 `3840 + 15 = 3855`。它与 `hipAgeMax` 一起用于细分 `gateMask` 的电机条件：使能位掉、故障位升、在线位掉或反馈间隔越过 200 ms。`gateMask` 和 `hipStateMask` 是整数编码成 float32，VOFA 中按十进制整数查看，再按位判断即可。

`vofa+3.csv` 只有 26 通道。旧记录能确认 504.686 s 时 `ctrl_ok` 从 1 变 0，轮电流指令和髋 MIT 指令随即归零，505.522 s 又自动恢复；但它没有记录掉闸是哪一个条件造成。508.6 s 左右髋、轮反馈同时停止更新，而 IMU 和串口仍继续记录。用户已找到并更换接触不良的线；`vofa+.csv` 的控制有效期间 `gateMask=1023`、反馈间隔最长 1 ms，没有再出现总闸掉线。

`vofa+2.csv` 使用的是修正前的诊断固件：其 I14/I15 是达妙 MIT 的 12 位编码值（约 0～4095），并非 N·m；离线换算为 `力矩_Nm = 编码值 × 108 / 4095 − 54`。当前源码已在发送前完成此换算，重新烧录后的 I14/I15 才直接是 N·m。

起身后冲重点同图看 `ctrl_ok`、右腿关节角 10/11、轮速 20/21、轮电流指令 22/23、`phi` 33、`theta` 35、`x` 37 与 `wheelLQR` 38。I38 是轮 LQR 输出，I22/23 是实际下发的 C620 原始电流；当前固件已撤回额外起身轮速阻尼。在差速系数为零、未限幅时，I22/3000 应接近 I38，I23/3000 应接近 -I38。右腿字段来自右腿任务，采样位于左腿任务控制输出之后，因此相互之间最多错开约 1 ms。不要把旧日志的 I0～I46 名称直接套在这次 I0～I39 上。

## 完整模式：原 47 通道平衡日志（50 Hz）

将 `VOFA_RIGHT_LEG_DIAG` 改为 `0` 后启用。每 20 ms 一帧，47 个小端 float32，通道定义如下。

所有通道编号从 **0** 开始。`theta`、`phi` 是动力学世界坐标，`theta_b` 是 VMC 机体系角；不要将两者混用。腿长单位 mm，位移和速度单位 m / m/s，髋力矩在此统一换为 N·m。

| 通道 | 名称 | 来源及单位 |
| ---: | --- | --- |
| 0 | time | `HAL_GetTick()/1000`，s |
| 1 | ctrl_ok | `bal_sh.ctrl_ok`，1 = 控制总闸打开 |
| 2 | rc_online | 遥控在线标志 |
| 3 | hip_enabled_mask | 位 0～3 对应 `DM8009_Ctrl[0..3].fb.enabled` |
| 4 | fk_ok_mask | 位 0 左腿、位 1 右腿，1 = `FK_OK` |
| 5 | jac_ok_mask | 位 0 左腿、位 1 右腿，1 = 雅可比有效 |
| 6 | theta | `bal_sh.theta`，双腿平均世界系腿角，rad |
| 7 | dtheta | `bal_sh.dtheta`，rad/s |
| 8 | phi | `bal_left.phi`，机身俯仰，rad |
| 9 | dphi | `bal_left.dphi`，rad/s |
| 10 | x | `bal_sh.x`，m |
| 11 | v | `bal_sh.v`，m/s |
| 12 | vL | `bal_sh.vL`，m/s |
| 13 | vR | `bal_sh.vR`，m/s |
| 14 | LtL | `vmc_left_s.Lt`，mm |
| 15 | LtR | `vmc_right_s.Lt`，mm |
| 16 | Lt_set_L | 左腿目标长度，mm |
| 17 | Lt_set_R | 右腿目标长度，mm |
| 18 | dLtL | 左腿伸缩速度，mm/s |
| 19 | dLtR | 右腿伸缩速度，mm/s |
| 20 | theta_b_L | 左腿机体系角，rad |
| 21 | theta_b_R | 右腿机体系角，rad |
| 22 | T_common | `bal_left.T`，LQR 公共轮力矩，N·m；尚未叠加差速项 |
| 23 | Tp_common | `bal_left.Tp/1000`，LQR 公共髋力矩，N·m |
| 24 | F_out_L | 左腿 VMC 实际分配轴向力，N |
| 25 | F_out_R | 右腿 VMC 实际分配轴向力，N |
| 26 | Tp_out_L | 左腿 VMC 实际分配髋力矩，N·m |
| 27 | Tp_out_R | 右腿 VMC 实际分配髋力矩，N·m |
| 28 | F_spring_L | 左腿弹簧阻尼项，N |
| 29 | F_spring_R | 右腿弹簧阻尼项，N |
| 30 | F_roll | 横滚力差，N |
| 31 | Tp_anti | 防劈叉力矩，N·m |
| 32 | wheel_cmd_L | 左轮 C620 电流指令原始值 |
| 33 | wheel_cmd_R | 右轮 C620 电流指令原始值 |
| 34 | wheel_fb_L | 左轮 C620 电流反馈原始值 |
| 35 | wheel_fb_R | 右轮 C620 电流反馈原始值 |
| 36 | hip_fb_0 | 左腿第一个髋电机反馈力矩，N·m，电机原始符号 |
| 37 | hip_fb_1 | 左腿第二个髋电机反馈力矩，N·m，电机原始符号 |
| 38 | hip_fb_2 | 右腿第一个髋电机反馈力矩，N·m，电机原始符号 |
| 39 | hip_fb_3 | 右腿第二个髋电机反馈力矩，N·m，电机原始符号 |
| 40 | limit_mask | 位 0/1：左/右轴向力限幅；位 2/3：左/右髋力矩限幅 |
| 41 | dropped | USART1 忙或启动 DMA 失败而丢弃的采样累计数 |
| 42 | roll | 本控制周期 `INS.Roll`，rad |
| 43 | yaw_total | 本控制周期 `INS.YawTotalAngle`，连续累计偏航角，rad |
| 44 | gyro_x | 本控制周期 `INS.Gyro[0]`，机体系 X 轴角速度，rad/s；也是俯仰控制读取的轴 |
| 45 | gyro_y | 本控制周期 `INS.Gyro[1]`，机体系 Y 轴角速度，rad/s；横滚环读取的轴 |
| 46 | gyro_z | 本控制周期 `INS.Gyro[2]`，机体系 Z 轴角速度，rad/s；观察自转优先看此项 |

### 推荐先看

- 起身后退：同图显示 6、8、10、11、22、23、32～35。看腿角/俯仰与轮指令、电流反馈的先后关系。
- 腿长控制：同图显示 14～19、24、25、28、29、40。看起身时目标与实际长度、轴向力是否被限幅。
- 左右差异：同图显示 12、13、14、15、20、21、26、27、36～39。注意左右电机的原始力矩符号不同。
- 起身自转：同图显示 12、13、20、21、30、31、32、33、42、43、45、46。看偏航角速度先出现，还是轮速差/左右腿差异先出现。`gyro_z` 是机体系角速度，车身倾斜时不应把它直接当成世界系 `yaw_total` 的导数。

二进制帧没有通道名，按上表在 VOFA 通道列表手工重命名。采样位于左腿任务一次控制输出之后；右腿任务独立运行，因此右腿字段可能相差最多一个任务周期。`dropped` 持续增加时，说明传输跟不上采样，需增大 `VOFA_PERIOD_MS`（降低发送频率）或减少通道数。

遥控器 RX DMA 双缓冲固定在 `0x24000000`，长度 72 字节；VOFA TX DMA 帧固定在 `0x24000100`，诊断模式 164 字节、完整模式 192 字节，均为 DMA1 可访问的 AXI SRAM。默认静态变量所在的 DTCM（`0x20000000`）对 DMA1 不可达。当前工程没有开启 D-Cache；将来若启用，需在每次启动 TX DMA 前清理该缓冲区对应的缓存行。

内存放置参考：[王草凡《STM32H7 系列教程 2：使用 DMA 双缓冲区接收 DT7 遥控器数据》](https://bbs.robomaster.com/article/49254)。本工程的实际地址以 `Remote_control.c`、`VOFA_Telemetry.c` 和 Keil 链接映射为准。
