# DynamicDesign 目录索引

本目录保存串联腿的构型、动力学推导、控制设计和离线验证。固件实现仍以 `Algorithm/`、`Kinematics/`、`Tasks/` 中的源码为准；历史方案文档已在正文标明适用版本。

## 构型与动力学

| 文件 | 用途 |
| --- | --- |
| [方案.md](方案.md) | 实物与等效传动图、坐标系、控制通道；含历史方案记录 |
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
| [控制代码命名与分层.md](控制代码命名与分层.md) | 当前左右单腿 LQR、共享 `x/v` 和数据归属 |
| [起身过渡与重力补偿.md](起身过渡与重力补偿.md) | 起身数据及历史轨迹方案；正文标明未接入的部分 |
| [打滑检测与遥控运动控制.md](打滑检测与遥控运动控制.md) | 位移估计、打滑诊断和遥控量设计 |
| [VOFA_调试通道.md](VOFA_调试通道.md) | 串口遥测通道及单位 |

## 离线回归

`tests/build_refactor_test.ps1` 使用 Keil ARM 编译器和 `tests/run_arm_control_test.py` 运行当前 LQR 重构回归。`balance_refactor_reference.c` 是冻结的旧实现，仅作为数值对照；`control_test_startup.s` 和 `control_test.sct` 是该测试的启动与链接文件。过期的旧控制接口测试已移除。

常用计算命令（从仓库根目录执行）：

```powershell
python DynamicDesign/serial_leg_dynamics.py
python DynamicDesign/continuous_lqr_cli.py
python DynamicDesign/fit_leg_length_k.py
python DynamicDesign/verify_jacobian.py
```
