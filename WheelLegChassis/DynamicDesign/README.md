# DynamicDesign 目录索引

本目录保存串联腿的构型、动力学推导、控制设计和离线验证。控制设计的当前入口是整车状态机与云台协同设计，固件实际行为以 `Algorithm/`、`Kinematics/`、`Tasks/` 中的源码为准。

## 整车控制与云台

| 文件 | 用途 |
| --- | --- |
| [整车状态机与云台协同设计](整车状态机与云台协同设计.md) | 待实施的整车状态、动作优先级、板间接口和接入验收 |
| [整车状态机设计](整车状态机设计.png) · [底盘与云台控制框图](底盘与云台控制框图.png) | 设计稿配图 |
| [串联腿机器人建模与控制开源文档](<串联腿机器人建模与控制开源文档(1).pdf>) | 整车架构、观测与检测的外部参考 |

## 构型与动力学

| 文件 | 用途 |
| --- | --- |
| [方案.md](方案.md) | 优先查第 2 节的实物与传动等效图、坐标约定。其余章节含早期控制构想 |
| [构型图](v2-c507b92b851466081608a3803b590eba_1440w.png) | 轮心、转轴和偏心腿质心示意 |
| [串联腿偏心质心动力学与LQR状态空间.md](串联腿偏心质心动力学与LQR状态空间.md) | 平衡点、连续 A/B、LQR 状态顺序 |
| [串联腿动力学完整推导附录.md](串联腿动力学完整推导附录.md) | 方程消元、参数来源与验证记录 |
| [serial_leg_dynamics.py](serial_leg_dynamics.py) | 非线性动力学、配平与线性化计算 |
| [serial_leg_dynamics_result.json](serial_leg_dynamics_result.json) | 上述脚本输出的参数和矩阵快照 |
| [continuous_lqr_cli.py](continuous_lqr_cli.py) | 输入参数并计算连续 LQR 增益 |
| [fit_leg_length_k.py](fit_leg_length_k.py) | 按当前冻结 `L/y/Ip` 假设拟合腿长增益曲线 |
| [serial_leg_state_space.m](serial_leg_state_space.m) | MATLAB 版连续/离散状态空间计算 |

## 运动学验证

| 文件 | 用途 |
| --- | --- |
| [verify_jacobian.py](verify_jacobian.py) | Python 版正解、雅可比和虚功数值检查 |
| [verify_jacobian.m](verify_jacobian.m) | MATLAB 版同类检查，调用 `fivebar_fk.m`、`fivebar_jac.m` |
| [derive_jacobian.m](derive_jacobian.m) | 雅可比推导记录 |

## 控制与调试记录

| 文件 | 用途 |
| --- | --- |
| [打滑检测与遥控运动控制.md](打滑检测与遥控运动控制.md) | 位移估计、打滑诊断和遥控量设计 |
| [VOFA_调试通道.md](VOFA_调试通道.md) | 串口遥测通道及单位 |

## 历史归档

| 文件 | 保留内容 |
| --- | --- |
| [控制代码命名与分层](archive/控制代码命名与分层.md) | 双腿任务重构时的字段和数据流记录，含旧增益范围、遥控限值和力矩分配 |
| [起身过渡与重力补偿](archive/起身过渡与重力补偿.md) | 早期起身试验、质量口径和已移除的腿长轨迹 |
| [轮腿状态机与出力条件](archive/轮腿状态机与出力条件.png) | 旧版 `leg_ctrl_ok` 放行流程 |

## 离线回归

`tests/build_refactor_test.ps1` 使用 Keil ARM 编译器和 `tests/run_arm_control_test.py` 运行当前 LQR 重构回归。`balance_refactor_reference.c` 是冻结的旧实现，仅作为数值对照；`control_test_startup.s` 和 `control_test.sct` 是该测试的启动与链接文件。过期的旧控制接口测试已移除。

常用计算命令（从 `WheelLegChassis` 目录执行）：

```powershell
python DynamicDesign/serial_leg_dynamics.py
python DynamicDesign/continuous_lqr_cli.py
python DynamicDesign/fit_leg_length_k.py
python DynamicDesign/verify_jacobian.py
```
