# 当前工作分支交接

更新时间：2026-11-20。当前源码与用户新指令优先于本文。

2026-11-20 Gemini底层安全与实时性修复：按用户要求，由Gemini对底层遗留隐患做一轮不改动现有PID/前馈/补偿参数的保守加固，并已完成ARM GCC 14.3.1 Debug与Release双构建验证（修改文件0新增告警），尚未烧录上车实测：
- 遥控失控保护：`Task/shoot_task.c`在`rc_online==0`时强制关摩擦轮并清零全部发射电机电流与PID状态；`Applications/remote_control.c`改为先解到临时结构体并校验帧长18字节与通道/拨杆合法性后再提交`rc_ctrl`和`rc_online=1`，`RC_data_is_error()`异常复位拨杆改为`RC_SW_MID`避免误进自瞄/小陀螺。
- CAN并发与越界防护：`Applications/CAN_recieve_send.c`新增`CAN_safe_transmit()`（`taskENTER_CRITICAL`短临界区+栈局部缓冲+`can1_tx_errors`/`can2_tx_errors`错误计数），`CAN_cmd_gimbal`/`CAN_cmd_yaw`/`CAN1_send_channel`/`CAN_cmd_shoot`与`Task/NX_communicate.c`的`Send_Gimbal_Information`统一改走安全发送；去除CAN接收回调中的`static uint8_t i`并增加数组边界检查；修正`get_shoot_motor_measure_point`对2元素数组使用`i & 0x03`的越界问题。
- 四元数一致性与RTOS节拍：`Task/INS_task.c`新增无锁序列锁发布`INS.q`并提供`INS_GetQuaternion()`，`Task/NX_communicate.c`的`Q_reflection()`改用该接口防撕裂；`start_INS_task`/`gimbal_task`/`shoot_task`均改为带防追赶保护的`vTaskDelayUntil`固定节拍；`initGimbalCtrl()`与`refreshAngleStates()`统一使用`xTaskGetTickCount()`；手动Yaw角度统一使用`radFormat()`。
- 细节与协议对齐：`Task/shoot_task.c`电流上限修正为C620/C610实际量程（16384/10000）并同步过时注释；`Task/vofa_task.c`将`vofa_get_state()`内Yaw浮点换算移出关中断区；`Control/pid.c`改用单精度`fabsf`（保持0.00001f死区不变）；修复`Control/gimbal_math.c`中`PID_DELTA`异常的`< 100`死代码。
- 刻意保留未改：云台速度内环由“欧拉角毫秒差分”切换至`INS.Gyro`（rad/s）及移除`0.00001f`死区会影响全部现车PID/前馈量级，需上台架限幅重调，本轮未改动。

2026-11-09追加：按用户最终要求新增`yaw_time`控件，一键自动测±3/6/10/20/40°正反各3次；不手输角度、不分装弹状态、不改发射逻辑。原始角度与DWT微秒时间戳逐控制周期（约2ms）写入板端64KB CCM，每轮冻结后由`tools/vofa/start_yaw_time_recording.cmd`复用现有OpenOCD导出到`artifacts/experiments/`，保存成功才允许下一轮。VOFA只下发角度、接收进度回执，不保存采样数据。说明见`tools/vofa/yaw_time/README.md`。本轮修改留在当前分支，保留用户的`Src/main.c`修改。

2026-11-10实测：用户已烧录并完成空/满弹仓各30轮，共22240条板端样本；两组记录参数及ELF哈希一致。原始目录为`artifacts/experiments/yaw-time-20261110-130430-071/`和`yaw-time-20261110-131345-065/`。分类交接包`artifacts/experiments/yaw-time-empty-vs-full-20261110.zip`含原始数据、对照索引、计时口径、源码/ELF及给fable5.2的分析说明；尚未据此拟合或修改控制参数。

2026-11-10修正自瞄切入：用户确认视觉仅在目标可见时发帧。`getControlAngles()`现在在每次重新进入自瞄时丢弃未消费的旧帧，把Yaw/Pitch目标设为实际当前位置，并清除Yaw旧估速/轨迹、同步参考；切入后收到的新帧才接管。手动、遥控掉线、无力都会重置切入状态。未改PID或跳变参数。按用户要求，修改后不运行离线测试或固件编译，未烧录，待用户直接上车验证。

2026-11-10提交范围补充：保留用户将`YAW_JUMP_RAD_DEFAULT`改为`0.033 rad`（约1.89°）及BMI088初始化后SPI1改为/16的修改；前文“未改跳变参数”仅指自瞄切入修复本身。视觉无目标时交还摇杆/鼠标控制尚处于协议讨论阶段，当前未实现。

2026-11-10串口提速：按用户要求将USART6及`.ioc`同步为921600、8N1，VOFA默认/最小上传周期2ms，Normal任务以1ms固定节拍轮询，迟到时不补跑旧轮询。周期上传期间不再因命令额外插帧，命令更新并入下一周期；`stream:0`仍可通过命令单次回帧。DMA区和待发区继续隔离，未发出的快照允许被新周期更新，并记录`vofa_uart_tx_replaced`，`vofa_uart_tx_started`计DMA启动帧数。16/27通道及原有通道编号不变。现用安装目录回放控件仅将3处上传请求改为`stream:2`，所有JS轨迹数据不变；原文件和哈希在`artifacts/local-archive/2026-11-10-vofa-921600/`。未操作VOFA界面、串口、OpenOCD或烧录；按用户要求未运行测试/固件编译。烧录后VOFA也须切换921600，并手动重启加载控件；500Hz为目标发送频率，实际接收稳定性尚待上车验证。此前实验数据及交接包保持原样。

2026-11-10时间戳通道：按用户要求，原I14/I15（Yaw转向用时、结果编号）默认不再上传，I14改为板端时间戳（`vofa_get_state()`取数时刻的系统毫秒数，对16777216回绕），默认15通道64字节、诊断26通道108字节。转向测试回执改由`VOFA_YAW_TIME_ENABLED`控制，默认0；为0时`yaw_time`命令返回未启用，做转向用时台架测试前需改为1重新烧录，回执在I15/I16（诊断开启时I26/I27）。

2026-11-10修复上行无数据：上一条把默认帧改成15通道64字节后，实车VOFA收不到任何上行数据（板端`vofa_uart_tx_started`持续上涨、下行命令正常）。64字节正好是USB全速虚拟串口的单包上限，判断为转接器每次发满包、没有短包收尾所致，未在其他转接器上验证。现在I15追加帧序号（板端已发出帧数，对16777216回绕），默认帧回到16通道68字节、诊断27通道112字节；转向测试回执顺延到I16/I17（诊断开启时I27/I28）。`vofa_protocol.h`增加编译期检查，帧长为64整数倍时报错。上一条里的通道数和回执通道号以本条为准。

2026-11-10降波特率：实车排查确认上行中断与固件帧长无关（回退到`59ea7c6`同样复现，上一条关于64字节的判断不成立，帧序号和编译期检查保留无害）。现象是DAP断电重插后上行正常（时间戳/帧序号显示2 ms无丢帧），烧录、保持调试会话并在VOFA里重连几次后上行消失、下行仍正常，只有拔插DAP能恢复；判断为这款DAP的虚拟串口接收在921600下出错后卡死，未在其他转接器上验证。按用户要求把USART6及`.ioc`改为460800试用：默认16通道68字节一帧约1.48 ms，仍可2 ms上传；诊断27通道一帧约2.43 ms，最小周期改为4 ms。460800下是否不再卡死尚未实车确认；若仍出现，改用独立USB转串口模块接USART6。

2026-11-10清理：保留当前`build/Debug`、`build/Release`及登记在Git中的`build/recovered-no-vofa-vision-fix`工作树。旧独立构建、原始历史记录、Flash备份和一次性脚本收在`build/history/history-before-yaw-time-20261110.zip`（按原`build/...`路径组织）；可再生对象/测试依赖/缓存删除。正式实验ZIP和本轮两组原始数据不变，已核对一致的解压副本删除。旧回放安装器及废弃样本收进`artifacts/local-archive/2026-11-10/retired-vofa-tools.zip`，已从常用工具入口撤下。详见`artifacts/README.md`及清理目录中的校验清单；未连接硬件或操作现有会话。

## 分支与迁移范围

- 日常工作分支：`claude/keen-bell-ajj67i`，本轮在原`769e47c`基础上迁入Yaw底盘小陀螺补偿。
- MPC/辨识继续只使用`measure/sysid-yaw-20261106`。迁移前已将全部本地源码、同步附加观测、交接文档和已安装VOFA控件快照提交并推送，保存点为`8cfa576`。
- 本分支只迁入补偿计算、公共观测声明，以及用户最新的视觉估速最短间隔15 ms；PID参数、输出上限、发射逻辑、SPI配置、录数和资源测量代码均沿用本分支原状。

## 补偿与开关

`Control/gimbal_yaw.c`中的`updateYawChassisSpeed()`使用`INS.Gyro[Z] - motor_rpm * 2π/60`，按实际周期进行50 ms一阶低通。

`calcYawChassisCompensation()`计算`864*(-v) + 2280*tanh(-v/0.3)`，再乘转速门限权重：`|v|≤0.5 rad/s`不补，`|v|≥1.0 rad/s`补满，中间线性过渡。输出叠加在速度环之后、最终总限幅之前，不写入PID积分。

- `yaw_chassis_comp_enable`默认1；调试器写0关闭输出，仍更新转速观测。
- `yaw_chassis_speed_rad_s`为低通后的底盘转速，单位rad/s。
- `yaw_chassis_comp_out`为总限幅前的附加协议输出，不是实测电压或SI力矩。
- 无力、遥控掉线或观测无效时清零。验证数据采于接近水平姿态，原始gyro Z不是任意Pitch下的严格Euler Yaw角速度。

## 实验、VOFA与构建边界

- 补偿参数测试已完成，不恢复旧的“正在锁定目标”窗口，不自动补录。
- 本机数据位于`artifacts/experiments/`，旧原始会话、Flash备份和历史固件已归入`build/history/`压缩包。两类目录均忽略，不随Git push上传；准确范围以包内README为准。
- 补偿包有15轮有效记录：1估计器、7稳态、1成功启停、6串口目标回放。稳态缺第8轮已豁免；6轮回放不是真实视觉CAN，真实视觉CAN为0/6。
- 安装目录的新版快转/慢转回放控件未改。其仓库快照保存在辨识分支`tools/vofa/snapshots/2026-11-07-installed-direct-yaw/`，不要用工作分支的旧安装脚本覆盖。
- `build/Debug`原缓存`SYSID_LOG_ENABLED=1`仍保留。切分支不等于改变缓存，更不等于板上固件已更换；本工作分支没有迁入SYSID录数代码。
- 本次迁移不连接串口、不启动OpenOCD、不暂停CPU、不复位、不烧录，也不操作VOFA/VSCode界面。离线构建验证不代表本分支已上车验证。

## 本次离线验证

- 迁移时在独立目录`build/work-chassis-comp-20261107/`完成一次ARM GCC 13.3.1 Debug构建，成功生成ELF/HEX/BIN；其固件和核对材料现位于`build/history/history-before-yaw-time-20261110.zip`内的同名原路径。
- 去除注释和空白后，底盘转速估计、补偿计算及完整`gimbal_yaw_step()`与辨识保存点`8cfa576`逐项一致，相关常量及默认开启值一致。
- 核对本分支原有PID配置、发射模块、main、VOFA任务、CMake和源清单保持不变；确认本机实验包仍在、原Debug缓存SYSID仍为1。
- 核对报告与BIN哈希在上述归档中的`build/work-chassis-comp-20261107/migration-verification.json`。构建仍有未改文件`Control/controller.c`和`Bsp/bsp_i2c.c`的编译告警，本轮未扩展处理。
