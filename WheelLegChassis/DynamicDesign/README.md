# DynamicDesign 目录索引

本目录保存串联腿的构型、动力学推导、控制设计和离线验证。控制设计的当前入口是整车状态机与云台协同设计，固件实际行为以 `Algorithm/`、`Kinematics/`、`Tasks/` 中的源码为准。

## 整车控制与云台

| 文件 | 用途 |
| --- | --- |
| [整车状态机与云台协同设计](整车状态机与云台协同设计.md) | 两层状态机、控制分派、云台接口和固件接入进度 |
| [整车状态机设计](整车状态机设计.png) · [底盘与云台控制框图](底盘与云台控制框图.png) | 状态转移与底盘云台数据流，PNG 可直接保存 |
| [串联腿机器人建模与控制开源文档](<串联腿机器人建模与控制开源文档(1).pdf>) | 整车架构、观测与检测的外部参考 |

## 构型与动力学

| 文件 | 用途 |
| --- | --- |
| [方案.md](方案.md) | 优先查第 2 节的实物与传动等效图、坐标约定。其余章节含早期控制构想 |
| [构型图](v2-c507b92b851466081608a3803b590eba_1440w.png) | 轮心、转轴和偏心腿质心示意 |
| [动力学计算入口](dynamics/README.md) | 单个腿长求 A/B、K，按腿长拟合 K 与配平角 |
| [动力学公式](dynamics/动力学公式.md) | 质心坐标、配平、线性化与控制律 |
| [有云台](dynamics/有云台.md) · [无云台](dynamics/无云台.md) | 两种机体参数及计算说明 |
| [CAD 质量属性](dynamics/cad_mass_properties/README.md) | 左侧视标注图、9 个腿长点的数据及来源 |

## 运动学验证

| 文件 | 用途 |
| --- | --- |
| [verify_jacobian.py](kinematics/verify_jacobian.py) | Python 版正解、雅可比和虚功数值检查 |
| [verify_jacobian.m](kinematics/verify_jacobian.m) | MATLAB 版同类检查，调用 `fivebar_fk.m`、`fivebar_jac.m` |
| [derive_jacobian.m](kinematics/derive_jacobian.m) | 雅可比推导记录 |

## 控制与调试记录

| 文件 | 用途 |
| --- | --- |
| [打滑检测与遥控运动控制.md](打滑检测与遥控运动控制.md) | 位移估计、打滑诊断和遥控量设计 |
| [VOFA_调试通道.md](VOFA_调试通道.md) | 串口遥测通道及单位 |

## 历史归档

| 文件 | 保留内容 |
| --- | --- |
| [串联腿动力学完整推导附录](archive/串联腿动力学完整推导附录.md) | 手写方程消元、历史质量参数与历史计算记录 |
| [串联腿偏心质心动力学与 LQR 状态空间](archive/串联腿偏心质心动力学与LQR状态空间.md) | 早期符号表达式、驱动符号核对 |
| [控制代码命名与分层](archive/控制代码命名与分层.md) | 双腿任务重构时的字段和数据流记录，含旧增益范围、遥控限值和力矩分配 |
| [起身过渡与重力补偿](archive/起身过渡与重力补偿.md) | 早期起身试验、质量口径和已移除的腿长轨迹 |

## 离线回归

`tests/build_refactor_test.ps1` 使用 Keil ARM 编译器和 `tests/run_arm_control_test.py` 运行当前 LQR 重构回归。`balance_refactor_reference.c` 是冻结的旧实现，仅作为数值对照；`control_test_startup.s` 和 `control_test.sct` 是该测试的启动与链接文件。过期的旧控制接口测试已移除。

常用计算命令（从 `WheelLegChassis` 目录执行）：

```powershell
python DynamicDesign/dynamics/lqr.py single --lt-mm 220
python DynamicDesign/dynamics/lqr.py fit
python DynamicDesign/kinematics/verify_jacobian.py
```
