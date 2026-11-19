# VOFA 平衡调试通道

USART1：PA9 为 TX，PA10 为 RX；当前只发送。串口参数 **115200、8N1**。VOFA+ 选择对应串口与 **JustFloat** 协议。帧尾为 `00 00 80 7F`。

## 当前模式：起身与失力诊断（约 45 Hz，52 通道）

`Applications/VOFA_Telemetry.c` 中 `VOFA_MOTOR_DIAG=1`。每帧 52 个小端 float32 和帧尾，共 212 字节；发送间隔 22 ms。原通道 0～47 的顺序不变，新数据在 48～51；旧 CSV 的列数与本模式不同。时间 `time` 有间断表示串口或无线链路丢帧，不表示机器人一定掉电。

| 通道 | 名称 | 来源及单位 |
| ---: | --- | --- |
| 0 | time | `HAL_GetTick()/1000`，s |
| 1 | ctrl_ok | 控制总闸，1 = 输出有效 |
| 2 | gateMask | 当前总闸条件位图，正常为 1023 |
| 3 | gateDropMask | 最近一次从 1 掉到 0 时的条件位图 |
| 4 | hipStateMask | 四台髋电机的使能、故障、在线位图 |
| 5 | hipErrPacked | 四台髋电机原始 `fb.err`，每台占 4 位 |
| 6 | hipTxFailMask | 位 0～3 对应四台髋电机上一次 CAN 发送返回非 `HAL_OK` |
| 7 | hipAgeMax | 四台髋电机最长的反馈间隔，ms |
| 8 | wheelAgeMax | 两只轮最长的反馈间隔，ms |
| 9 | canErrorMask | 两条 CAN 的 BusOff、ErrorPassive、Warning 位图 |
| 10 | fkStatus | 左腿 FK 状态 + 4 × 右腿 FK 状态 |
| 11 | jacMask | 位 0 左腿、位 1 右腿，1 = 雅可比有效 |
| 12 | LtL | 左腿长度，mm |
| 13 | LtR | 右腿长度，mm |
| 14 | dLtL | 左腿伸缩速度，mm/s |
| 15 | dLtR | 右腿伸缩速度，mm/s |
| 16 | FoutL | 左腿 VMC 分配后的轴向力，N |
| 17 | FoutR | 右腿 VMC 分配后的轴向力，N |
| 18～21 | hipCmd0～3 | 0 左前、1 左后、2 右前、3 右后；MIT 前馈力矩，电机符号，N·m |
| 22～25 | hipFb0～3 | 对应髋电机反馈力矩，电机符号，N·m |
| 26 | wheelCmdL | 左轮 C620 电流指令原始值 |
| 27 | wheelCmdR | 右轮 C620 电流指令原始值 |
| 28 | wheelFbL | 左轮 C620 电流反馈原始值 |
| 29 | wheelFbR | 右轮 C620 电流反馈原始值 |
| 30 | rpmL | 左轮原始反馈转速，rpm |
| 31 | rpmR | 右轮原始反馈转速，rpm |
| 32 | phi | 机身模型俯仰角，rad |
| 33 | dphi | 机身模型俯仰角速度，rad/s |
| 34 | thetaL | 左腿模型世界系角，rad |
| 35 | thetaR | 右腿模型世界系角，rad |
| 36 | hipOutL | 左腿 VMC 分配后的实际髋力矩 `vmc_left_s.Tp_out/1000`，N·m |
| 37 | hipLQR | 公共髋 LQR 输出，N·m；未含轴向力与左右分配 |
| 38 | antiSplit | 双腿角差修正量 `bal_sh.Tp_anti/1000`，N·m；当前最大幅值 0.5 N·m |
| 39 | hipOutR | 右腿 VMC 分配后的实际髋力矩 `vmc_right_s.Tp_out/1000`，N·m |
| 40 | xWheel | `slip_detect_diag.wheel_x_m`，轮速直接积分的位移，KF 前，m |
| 41 | xKF | `slip_detect_diag.est_x_m`，KF 融合速度积分的位移，KF 后，m |
| 42 | xCtrl | `bal_sh.x`，平衡 LQR 实际使用的轮速积分位移，m |
| 43 | hipAgeRF | 右前髋距上次反馈的时间，ms |
| 44 | hipAgeRR | 右后髋距上次反馈的时间，ms |
| 45 | hipTxFailRF | 右前髋 CAN 入队失败累计次数，上电初始化后计数 |
| 46 | hipTxFailRR | 右后髋 CAN 入队失败累计次数，上电初始化后计数 |
| 47 | vmcLimitMask | 位 0/1 左/右轴向力限幅；位 2/3 左/右髋力矩限幅 |
| 48 | LtSetL | 左腿起身轨迹目标，mm；完成后为 220 |
| 49 | LtSetR | 右腿起身轨迹目标，mm；完成后为 220 |
| 50 | FgravityL | 左腿机体重力前馈，N；使用世界系腿角 |
| 51 | FgravityR | 右腿机体重力前馈，N；使用世界系腿角 |

`xWheel` 和 `xKF` 由打滑任务从开机后独立积分；`xCtrl` 在进入平衡控制时会归零。比较前后滤波的变化看 `xWheel` 与 `xKF`，分析 LQR 的位置反馈看 `xCtrl`。当前 KF 结果仅作诊断，没有送入 LQR；`xKF` 是速度积分，不能视作外部绝对位置测量。

`gateMask` 与 `gateDropMask` 位为 1 表示条件通过：位 0～3 是四台髋电机在线、使能、无故障且反馈未超时；位 4/5 是左/右 FK 有效；位 6/7 是左/右雅可比有效；位 8 是遥控器在线；位 9 是 CommonCar 模式。`gateDropMask=0` 表示尚未捕获一次总闸从 1 到 0 的变化。

`hipStateMask` 位 0～3 是四台髋电机使能、位 4～7 是故障、位 8～11 是在线；正常在线、使能且无故障为 3855。`hipErrPacked` 可按 `(值 >> (4 × 电机编号)) & 15` 解码，1 表示使能，0 表示未使能，8～14 是故障码。故障码定义在 `Applications/DM_motor.h`。位图和编码均以 float32 传送，以上数值在浮点精确整数范围内。`fkStatus` 的单腿状态 0 正常、1 无解、2 超范围、3 奇异；`canErrorMask` 位 0/1 为髋/轮 BusOff、2/3 为 ErrorPassive、4/5 为 Warning。

**判断顺序：**先看 `ctrl_ok/gateMask/gateDropMask` 是否先变；再看 `hipCmd0～3` 与 `hipFb0～3`、`wheelCmd/Fb` 哪一组先失配；最后对照 `thetaR/thetaL`、`antiSplit/hipOutL/hipOutR`、`LtR/LtL` 和 `rpmR/rpmL` 的变化。若髋指令仍非零但反馈力矩下降或反馈停止更新，重点查对应髋电机与供电/通信；若四髋指令同时归零，先看总闸条件；若双腿角度分离，检查修正量是否已经限幅以及实际分配到左右腿的髋力矩。电机反馈力矩是驱动器报告值，单凭它不能证明车轮或腿实际输出力；一帧中左右腿字段最多相差约一个任务周期，故先后顺序只可按连续多帧判断。

52 通道 22 ms 的串口占用约 84%。`hipTxFailMask` 只反映上一次发送的返回值，采样间已恢复的瞬时失败可能漏掉；`hipTxFailRF/RR` 累计 MIT 力矩帧与使能帧的 HAL 入队失败，观察其增量即可发现短暂失败。HAL 入队成功只表示进入发送队列，不能证明电机已收到。`gateDropMask` 保留最近一次掉闸原因。`LtSetL/R` 可用于核对起身目标是否按轨迹推进；`FgravityL/R` 是当前保留的 50 N 有效前馈按世界系腿角换算后的值。

## 完整模式：原 47 通道平衡日志（50 Hz）

将 `VOFA_MOTOR_DIAG` 改为 `0` 后启用。每 20 ms 一帧，47 个小端 float32，通道定义如下。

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

遥控器 RX DMA 双缓冲固定在 `0x24000000`，长度 72 字节；VOFA TX DMA 帧固定在 `0x24000100`，当前起身诊断模式 212 字节、完整模式 192 字节，均为 DMA1 可访问的 AXI SRAM。默认静态变量所在的 DTCM（`0x20000000`）对 DMA1 不可达。当前工程没有开启 D-Cache；将来若启用，需在每次启动 TX DMA 前清理该缓冲区对应的缓存行。

内存放置参考：[王草凡《STM32H7 系列教程 2：使用 DMA 双缓冲区接收 DT7 遥控器数据》](https://bbs.robomaster.com/article/49254)。本工程的实际地址以 `Remote_control.c`、`VOFA_Telemetry.c` 和 Keil 链接映射为准。
