# WheelLeg — 双轮腿机器人固件

RoboMaster 轮腿机器人(双 DM8009 腿电机 ×2 + 3508/C620 轮毂 ×2),STM32H723 + Keil MDK。
设计架构：等效传动 FK/J + VMC 极坐标力 + 左右单腿 LQR 平衡 + 可调差速阻尼 + 横滚/防劈叉环。

## 目录结构

```
WheelLeg/
├── README.md             本文件
├── WheelLeg.ioc          CubeMX 工程配置
├── MDK-ARM/              Keil 工程与编译产物
├── Core/                 CubeMX 生成代码(时钟/外设/FreeRTOS)
├── Drivers/ Middlewares/ HAL 库与中间件
├── Algorithm/            核心控制算法
│   ├── balance.c/h       平衡环:每腿角度分别计算，共用轮速与位移状态
│   ├── VMC.c/h           虚拟模型控制:正解/极坐标力/Jᵀ力映射
│   ├── controller.c/h    PID 工具
│   ├── QuaternionEKF.*   IMU 四元数 EKF 姿态估计
│   └── kalman_filter.*   卡尔曼滤波
├── Kinematics/           五连杆运动学(正逆解/雅可比/力映射,已三重验证)
├── Tasks/                FreeRTOS 任务(左右腿控制/INS 姿态)
├── Applications/         设备驱动(DM8009 MIT/DM3508+C620/遥控 DBUS)
├── Bsp/ Devices/ Timer/  板级支持
├── DynamicDesign/        动力学设计与验证(离线,见下)
└── tmp/                  临时调试产物(可随时清理)
```

## 关键约定(改代码前必读)

- **单位**:FK/J 的长度用 mm，力用 N；LQR、VMC 虚拟髋力矩、FK 关节力矩及髋电机接口均用 N·m，C620 接口用转矩电流 A。`fivebar_force` 内以 `0.001·JᵀF` 将几何计算的 N·mm 换算为 N·m
- **电机边界**: 髋部 VMC 控制上限 `VMC_T_LIMIT=20 N·m`，发送上限 `DM_T_LIMIT=40 N·m`；`DM_T_MAP_MIN/MAX=±54 N·m` 只用于协议编解码。轮矩请求在腿任务中限于 ±3 N·m，再按标称 0.3 N·m/A 估算 C620 转矩电流；驱动限制在 ±20 A。实际轮轴力矩尚未标定，不能把 CAN 电流或厂家表格中的电调输入电流直接当作实测扭矩。

额定值来源：[M3508 官方手册](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20M3508%20P19%20Brushless%20DC%20Gear%20Motor.pdf#page=12)、[C620 官方手册](https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20C620%20Brushless%20DC%20Motor%20Speed%20Controller%20V1.01.pdf#page=14)、[达妙 DM8009 产品资料](https://www.mdmbot.com/index.php?c=show&id=105)。
- **坐标系**:从车辆左侧看，车头在画面左边。FK/VMC 的局部坐标以髋部等效基座 O 为原点，`+x` 朝车头（画面左）、`+y` 朝下，B 是轮心；腿轴沿局部 `+y` 时 `B=(0,+L_t)`，实际平衡角可以非零。动力学另用世界坐标 `+X` 朝车头、`+Z` 朝上，世界 `Z` 与 FK 的局部 `y` 不能直接混用。模型 θ 正=髋前移、φ 正=抬头、T 正=轮前滚、Tp 正=给机体抬头力矩
- **编码**:当前自写控制源码与 .md 文件为 UTF-8
- **符号链**曾做过实机检查；当前工作区与先前站稳时的源码版本不一致，不能直接沿用那次结论。改动任何 SIGN 宏前，应先核对当前烧录版本和反馈方向

## 设计文档(DynamicDesign/)

| 文件 | 内容 |
|---|---|
| [DynamicDesign/README.md](DynamicDesign/README.md) | 文档、建模脚本与离线测试索引 |
| 串联腿偏心质心动力学与LQR状态空间.md | 动力学建模:A/B 矩阵、平衡点、线性化(固件 K 的来源) |
| 串联腿动力学完整推导附录.md | 推导附录 |
| 方案.md | 控制架构、通道分工、调试里程碑 |
| continuous_lqr_cli.py | LQR 增益计算 CLI(参数更新后重跑生成新 K) |
| serial_leg_dynamics.py / _state_space.m | 模型生成、验证与状态空间导出 |
| fivebar_*.m / verify_jacobian.* | 五连杆运动学与雅可比验证套件 |
| fit_leg_length_k.py | 固定其余质量属性的腿长增益拟合 |
| tests/ | 当前 LQR 重构离线回归 |

## 控制流与当前源码状态

```
编码器 → 等效五连杆正解/J → 每腿 LQR(各自 θ，共用 x/v)输出 T/Tp
       → 腿长力 + 髋力矩的极坐标力分解 → τ = 0.001·JᵀF [N·m] → DM8009
       → 转向/差速叠加并限幅 → 电流换算 → 3508/C620
       → 横滚 ±ΔF、防劈叉 ±Tp 叠加
```

当前 `Core/Src/freertos.c` 创建了 `LLeg_task`、`RLeg_task` 和 `SlipDetect_task`。两腿分别计算 LQR；左腿任务读取 `bal_right.T` 并统一发送两轮命令。
