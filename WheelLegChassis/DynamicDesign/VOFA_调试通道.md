# VOFA 平衡调试通道

USART1：PA9 为 TX，PA10 为 RX；当前只发送。串口参数 **115200、8N1**。VOFA+ 选择对应串口与 **JustFloat** 协议。帧尾为 `00 00 80 7F`。

## 当前模式 · 升降、横滚与平衡（52 通道，约 45 Hz）

`VOFA_SLIP_DIAG=0`、`VOFA_MOTOR_DIAG=3`。每 22 ms 一帧，212 字节。保留原始 I0～I51，记录拨杆动作前、起身、回中、升降和停止的完整过程。先看 I1、I4，再解释控制输出。无力时姿态与遥控仍更新，几何失效时腿长、腿速和腿角可能保持上次有效值。

| 通道 | 变量 | 含义 |
| ---: | --- | --- |
| 0 | time | 板上时间 [s]，相邻样本通常相隔 0.022 s |
| 1、2 | working、rcOnline | 腿任务本拍走工作分支、遥控在线，1 为是 |
| 3 | chMove | 前进摇杆 ch[3]，死区前 |
| 4 | mode | 0 自救，1 平衡。无力时以 I1 为准 |
| 5 | recovery | 0 初始化，1 翻身，2 云台归位，3 摆腿，4 收腿和撑起，5 交接。进入平衡后可保留 5 |
| 6 | rising | 本拍结束时的撑起标志。进入平衡后约 0.55 s 内逐步解除起身限力，期间摇杆已参与控制 |
| 7 | axisLimit | 本拍伸腿比例力受起身限力影响，左 1、右 2、双侧 3。限力权重逐渐减小，I6 清零后下一拍 I7 应为 0 |
| 8、9 | target.Lt、target.dLt | 整车目标长度 [mm]、平衡升降速度目标 [mm/s]。自救期间单腿目标见 I48、I49 |
| 10、11 | roll、droll | 控制使用的横滚角 [rad]、横滚角速度 [rad/s] |
| 12～13 | Lt L/R | 左右正解腿长 [mm] |
| 14～15 | dLt L/R | 左右伸缩速度 [mm/s] |
| 16～17 | F_axis L/R | 左右腿轴力请求 [N]，含前馈，不能当成地面支持力 |
| 18～21 | tauCmd | 四髋 MIT 力矩命令缓存 [N·m]，按 CAN ID 1～4，电机原始方向 |
| 22～25 | tauFb | 对应四髋反馈力矩 [N·m]，与 I18～I21 逐个比较 |
| 26 | F_roll | 横滚轴力修正 [N]，左加右减，单侧上限 5 N |
| 27 | Tp_split | 防劈叉力矩 [N·m]，左减右加，上限 5 N·m |
| 28～29 | theta L/R | 左右世界系腿角 [rad]，I28−I29 为防劈叉角差 |
| 30～31 | dtheta L/R | 左右世界系腿角速度 [rad/s] |
| 32、33 | phi、dphi | 控制使用的俯仰角 [rad]、俯仰角速度 [rad/s] |
| 34、35 | x、v | LQR 使用的位移 [m]、速度 [m/s] |
| 36、37 | x_set、v_set | 目标位移 [m]、速度 [m/s] |
| 38～39 | vL、vR | 双轮换算速度 [m/s]，向前为正，发送时读取 |
| 40～41 | Tp L/R | 左右 LQR 髋力矩 [N·m]，叠加防劈叉前 |
| 42～43 | wheelCmd L/R | 轮电机原始电流命令，右轮已镜像 |
| 44～45 | peak_dLt L/R | 上次成功提交 DMA 以来左右有效伸缩速度绝对值峰值 [mm/s] |
| 46 | dropped | 串口忙或 DMA 提交失败累计次数，无线丢帧另看 I0 |
| 47 | chLt | 升降摇杆 ch[1]，死区前，绝对值不超过 3 时按回中处理 |
| 48～49 | Lt_set L/R | 左右 VMC 实际收到的目标腿长 [mm]，无力时显示 0 |
| 50 | powerDrops | 从工作退出到无力的累计次数，含主动退出 |
| 51 | limitMask | 帧间限幅按位累积，1、2、4、8 对应四髋请求超过驱动限幅，16、32 对应左右起身比例力截断 |

升降先比较 I47 → I9 → I8 → I48/49 → I12/13。I7 是当前截断，I51 包括两帧之间出现过的截断。I44/45 可提示瞬时振动，无法据此还原高频波形。I26、I27、I40/41 仅在平衡时有效。I18～I25 和正解都来自电机侧，单靠这些量无法量出链条输出端间隙。

## 可选模式 · 电机反馈诊断（52 通道，约 45 Hz）

`Applications/VOFA_Telemetry.c` 中 `VOFA_SLIP_DIAG=0`、`VOFA_MOTOR_DIAG=2`。每 22 ms 发送 212 字节，串口占用约 84%。腿任务启动后，无力和工作两条路径均在下发指令后采样。保存 CSV 时保留从拨杆上档前到回中后的全部通道和原始顺序。

| 通道 | 名称 | 读法 |
| ---: | --- | --- |
| 0 | time | 板上时间，s |
| 1 | working | 腿任务本拍实际分支，0 无力，1 工作 |
| 2 | rcOnline | 遥控在线为 1 |
| 3 | switch | 左拨杆 s[0]，1 上、3 中、2 下 |
| 4 | mode | 工作时 0 Recovery，1 Balance，2 单腿支撑，3 离地，4 跳跃 |
| 5 | recovery | 0 Init，1 TurnOver，2 YawFront，3 Swing，4 DrawBack，5 Return |
| 6 | wheelReady | 两个轮电机都收到过反馈且各自未超过 20 ms 为 1 |
| 7 | hipReady | 位 0～3 对应 CAN ID 1～4，各髋在线、已使能、无故障且未超时，全部通过为 15 |
| 8～9 | wheelAgeL/R | 左右轮距最近反馈的时间，ms，-1 表示未收过 |
| 10～11 | fkL/R | 各腿正解状态，0 正常、1 无解、2 超范围、3 奇异 |
| 12～13 | LtL/R | 实测腿长，mm，正解无效时可能保留旧值 |
| 14～15 | dLtL/R | 实测伸缩速度，mm/s，几何有效时使用 |
| 16～17 | FL/R | 控制请求的轴力 F_axis，N，无力或本侧几何无效时记 0 |
| 18～21 | hipCmd0～3 | 四髋 MIT 指令缓存 t_ff 解码值，电机方向，N·m，量化零点约为 -0.013 |
| 22～25 | hipFb0～3 | 四髋反馈力矩，电机方向，N·m |
| 26～29 | tauLa/Lb/Ra/Rb | 雅可比输出的关节力矩，右腿镜像取反前，N·m |
| 30～33 | hipErr0～3 | 各髋 fb.err，1 已使能，0 未使能，故障码见 DM8009.h |
| 34～37 | hipAge0～3 | 各髋反馈年龄，ms，-1 表示未收过，超过 200 ms 判超时 |
| 38～41 | hipTxFail0～3 | 各髋 CAN 入队失败累计次数，含使能帧 |
| 42～43 | wheelRxL/R | 左右轮反馈累计帧数 |
| 44 | jacMask | 位 0 左腿、位 1 右腿，双腿雅可比均有效为 3 |
| 45 | canErrorMask | 位 0/1 为髋/轮 BusOff，2/3 为 ErrorPassive，4/5 为 Warning |
| 46 | dropped | USART1 忙或 DMA 启动失败的累计丢帧数 |
| 47 | lengthStick | 遥控 ch[1]，发送时读取 |
| 48～49 | LtSetL/R | 左右目标腿长，mm，无力时可能保留上次目标 |
| 50 | powerDrops | 腿任务观测到的工作转无力累计次数，含主动回中，每个控制周期检查 |
| 51 | hipStateMask | 四髋使能位 0～3、故障位 4～7、在线位 8～11，正常为 3855。反馈超时看通道 7 和 34～37 |

先看 1～7、10～11 和 44，再比较 48～49 与 12～13。若目标已更新而腿不动，依次核对 16～17、26～29、18～21 和 22～25。四髋均按 CAN ID 1、2、3、4 排列。命令缓存只能说明准备发送的值，入队失败看 38～41。总闸条件在发数时读取，可能与状态任务判定相差一拍。50 增加可以发现两帧之间的退出，不能单凭计数确定瞬时原因。

自救路径直接写 `F_axis` 和 `fk_s.tau_a/b`，未更新旧诊断的 `F_axis_out`。

## 可选模式 · 起身与失力诊断（约 45 Hz，52 通道）

`VOFA_MOTOR_DIAG=1` 时使用下表。帧长和发送间隔与架空伸腿诊断相同，通道含义不同。时间 `time` 有间断可能来自串口或无线链路丢帧。

| 通道 | 名称 | 来源及单位 |
| ---: | --- | --- |
| 0 | time | `HAL_GetTick()/1000`，s |
| 1 | ctrl_ok | 控制总闸，1 = 输出有效 |
| 2 | wheelLqrL | 左腿 LQR 的轮力矩 `bal_left.T_drive`，N·m；差速阻尼和转向力矩叠加前 |
| 3 | wheelLqrR | 右腿 LQR 的轮力矩 `bal_right.T_drive`，N·m；差速阻尼和转向力矩叠加前 |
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
| 16 | FoutL | `vmc_left_s.F_axis_out`，映射用轴力 [N] |
| 17 | FoutR | `vmc_right_s.F_axis_out`，映射用轴力 [N] |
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
| 36 | hipOutL | 左腿映射用虚拟髋力矩 `vmc_left_s.Tp_out`，N·m；非单电机反馈 |
| 37 | hipLqrL | 左腿 LQR 虚拟髋力矩 `bal_left.Tp`，N·m；防劈叉与 VMC 分配前 |
| 38 | hipLqrR | 右腿 LQR 虚拟髋力矩 `bal_right.Tp`，N·m；防劈叉与 VMC 分配前 |
| 39 | hipOutR | 右腿映射用虚拟髋力矩 `vmc_right_s.Tp_out`，N·m；非单电机反馈 |
| 40 | xWheel | `slip_detect_diag.wheel_x_m`，轮速直接积分的位移，KF 前，m |
| 41 | xKF | `slip_detect_diag.est_x_m`，KF 融合速度积分的位移，KF 后，m |
| 42 | xCtrl | `slip_motion.x`，左右 LQR 共用的相对位移测量，m；默认来自双轮均速积分，控制时还需减目标位置 |
| 43 | hipAgeRF | 右前髋距上次反馈的时间，ms |
| 44 | hipAgeRR | 右后髋距上次反馈的时间，ms |
| 45 | hipTxFailRF | 右前髋 CAN 入队失败累计次数，上电初始化后计数 |
| 46 | hipTxFailRR | 右后髋 CAN 入队失败累计次数，上电初始化后计数 |
| 47 | vmcLimitMask | 位 0/1 左/右轴向力限幅；位 2/3 左/右髋力矩限幅 |
| 48 | LtSetL | 左腿目标腿长 `vmc_left_s.Lt_set`，mm |
| 49 | LtSetR | 右腿目标腿长 `vmc_right_s.Lt_set`，mm |
| 50 | FgravityL | 左腿机体重力前馈，N；使用世界系腿角 |
| 51 | FgravityR | 右腿机体重力前馈，N；使用世界系腿角 |

`xWheel` 和 `xKF` 是打滑任务的累计积分；失能时 `xCtrl` 的原点持续对齐当前位置，移动目标 `motion_ctrl.x/v` 同时清零。使能后不再按腿长到位重设原点，左右 LQR 使用 `xCtrl-motion_ctrl.x`、`v-motion_ctrl.v`。`SLIP_USE_KF=0` 时，`xCtrl` 为双轮平均速度积分；设为 `1` 才用尚未标定的 KF 估计。`xKF` 是融合速度积分，不是外部绝对位置测量。当前通道不发送移动和转向目标。

`ctrl_ok` 记录腿任务是否执行工作分支，Recovery 和 Balance 均为 1。工作许可由 RobotState 结合遥控器、四髋、双轮和双腿几何判定。

`hipStateMask` 位 0～3 是四台髋电机使能、位 4～7 是故障、位 8～11 是在线；正常在线、使能且无故障为 3855。`hipErrPacked` 可按 `(值 >> (4 × 电机编号)) & 15` 解码，1 表示使能，0 表示未使能，8～14 是故障码。故障码定义在 `Applications/DM8009.h`。位图和编码均以 float32 传送，以上数值在浮点精确整数范围内。`fkStatus` 的单腿状态 0 正常、1 无解、2 超范围、3 奇异；`canErrorMask` 位 0/1 为髋/轮 BusOff、2/3 为 ErrorPassive、4/5 为 Warning。

**判断顺序：**先看 `ctrl_ok` 是否变为 0；再看 `hipCmd0～3` 与 `hipFb0～3`、`wheelCmd/Fb` 哪一组先失配；最后对照 `wheelLqrL/R`、`thetaL/R`、`hipLqrL/R`、`hipOutL/R`、`LtL/R` 和 `rpmL/R`。若髋指令仍非零但反馈力矩下降或反馈停止更新，重点查对应髋电机与供电/通信；若四髋指令同时归零，先看总闸条件。电机反馈力矩是驱动器报告值，单凭它不能证明车轮或腿实际输出力；一帧中左右腿字段最多相差约一个任务周期，故先后顺序只可按连续多帧判断。

52 通道 22 ms 的串口占用约 84%。`hipTxFailMask` 只反映上一次发送的返回值，采样间已恢复的瞬时失败可能漏掉。`hipTxFailRF/RR` 累计 MIT 力矩帧与使能帧的 HAL 入队失败，观察其增量即可发现短暂失败。HAL 入队成功只表示进入发送队列，不能证明电机已收到。

## 完整模式：原 47 通道平衡日志（50 Hz）

将 `VOFA_MOTOR_DIAG` 改为 `0` 后启用。每 20 ms 一帧，47 个小端 float32，通道定义如下。

所有通道编号从 **0** 开始。`theta`、`phi` 是动力学世界坐标，`alpha` 是 VMC 机体系角；不要将两者混用。腿长单位 mm，位移和速度单位 m / m/s，控制链的髋力矩直接使用 N·m。

| 通道 | 名称 | 来源及单位 |
| ---: | --- | --- |
| 0 | time | `HAL_GetTick()/1000`，s |
| 1 | ctrl_ok | 双腿任务本拍工作分支为 1，无力为 0 |
| 2 | rc_online | 遥控在线标志 |
| 3 | hip_enabled_mask | 位 0～3 对应 `DM8009_Ctrl[0..3].fb.enabled` |
| 4 | fk_ok_mask | 位 0 左腿、位 1 右腿，1 = `FK_OK` |
| 5 | jac_ok_mask | 位 0 左腿、位 1 右腿，1 = 雅可比有效 |
| 6 | thetaDiagMean | `(bal_left.theta+bal_right.theta)/2`，仅用于绘图的平均世界系腿角，rad；LQR 不使用平均角 |
| 7 | dthetaDiagMean | 左右腿世界系腿角速度的绘图平均值，rad/s；LQR 各用本腿角速度 |
| 8 | phi | 同周期 INS 俯仰按 `LQR_PITCH_SIGN` 换算，rad |
| 9 | dphi | 同周期 INS 俯仰轴角速度按 `LQR_PITCH_SIGN` 换算，rad/s |
| 10 | x | `slip_motion.x`，左右 LQR 共用的位移测量，m；控制时减去移动目标 |
| 11 | v | `slip_motion.v`，左右 LQR 共用的速度测量，m/s；控制时减去速度目标 |
| 12 | vL | `slip_motion.vL`，左轮速度，m/s |
| 13 | vR | `slip_motion.vR`，右轮速度，m/s |
| 14 | LtL | `vmc_left_s.Lt`，mm |
| 15 | LtR | `vmc_right_s.Lt`，mm |
| 16 | Lt_set_L | 左腿目标长度，mm |
| 17 | Lt_set_R | 右腿目标长度，mm |
| 18 | dLtL | 左腿伸缩速度，mm/s |
| 19 | dLtR | 右腿伸缩速度，mm/s |
| 20 | theta_b_L | `vmc_left_s.alpha`，机体系腿角 [rad] |
| 21 | theta_b_R | `vmc_right_s.alpha`，机体系腿角 [rad] |
| 22 | T_L | `bal_left.T_drive`，左腿 LQR 轮力矩，N·m；差速阻尼和转向力矩叠加前 |
| 23 | T_R | `bal_right.T_drive`，右腿 LQR 轮力矩，N·m；差速阻尼和转向力矩叠加前 |
| 24 | F_out_L | `vmc_left_s.F_axis_out`，映射用轴力 [N] |
| 25 | F_out_R | `vmc_right_s.F_axis_out`，映射用轴力 [N] |
| 26 | Tp_out_L | 左腿映射用虚拟髋力矩，N·m；非单电机反馈 |
| 27 | Tp_out_R | 右腿映射用虚拟髋力矩，N·m；非单电机反馈 |
| 28 | F_spring_L | 左腿弹簧阻尼项，N |
| 29 | F_spring_R | 右腿弹簧阻尼项，N |
| 30 | F_roll | `vmc_left_s.F_roll`，左腿横滚轴向力修正，N；右腿自行计算并反向使用 |
| 31 | Tp_anti | `bal_left.Tp-vmc_left_s.Tp`，左腿防劈叉修正，N·m |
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

- 起身后退：同图显示 6、8、10、11、22、23、32～35。看腿角/俯仰与左右轮 LQR 输出、电流反馈的先后关系。
- 腿长控制：同图显示 14～19、24、25、28、29、40。看起身时目标与实际长度、轴向力是否被限幅。
- 左右差异：同图显示 12、13、14、15、20、21、26、27、36～39。注意左右电机的原始力矩符号不同。
- 起身自转：同图显示 12、13、20、21、30、31、32、33、42、43、45、46。看偏航角速度先出现，还是轮速差/左右腿差异先出现。`gyro_z` 是机体系角速度，车身倾斜时不应把它直接当成世界系 `yaw_total` 的导数。

二进制帧没有通道名，按上表在 VOFA 通道列表手工重命名。采样位于本拍双腿指令下发之后。`dropped` 持续增加时，需增大 `VOFA_PERIOD_MS` 或减少通道数。

轮电流通道保留 C620 协议原始值：±16384 对应转矩电流 ±20 A。腿任务按标称 0.3 N·m/A 估算轮矩到电流，实际轮轴扭矩尚未标定；`wheelLqr` 是转向和差速叠加前的 LQR 请求，不代表最终下发力矩。髋部 `Tp`、关节前馈和反馈力矩通道均以 N·m 记录。

遥控器 RX DMA 双缓冲固定在 `0x24000000`，长度 72 字节；VOFA TX DMA 帧固定在 `0x24000100`，当前起身诊断模式 212 字节、完整模式 192 字节，均为 DMA1 可访问的 AXI SRAM。默认静态变量所在的 DTCM（`0x20000000`）对 DMA1 不可达。当前工程没有开启 D-Cache；将来若启用，需在每次启动 TX DMA 前清理该缓冲区对应的缓存行。

内存放置参考：[王草凡《STM32H7 系列教程 2：使用 DMA 双缓冲区接收 DT7 遥控器数据》](https://bbs.robomaster.com/article/49254)。本工程的实际地址以 `Remote_control.c`、`VOFA_Telemetry.c` 和 Keil 链接映射为准。
