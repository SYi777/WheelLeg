# 动力学与 LQR 计算

| 内容 | 文件 |
| --- | --- |
| 世界系符号、牛顿欧拉方程、配平、连续 A/B、调度 | [动力学公式](动力学公式.md) |
| 有云台的机体参数与复算结果 | [有云台](有云台.md) |
| 无云台的原始参数与复算结果 | [无云台](无云台.md) |
| 两种构型的输入配置 | [profiles.json](profiles.json) |
| CAD 左侧视图、轮腿质量和腿长样本 | [cad_mass_properties](cad_mass_properties/README.md) |
| 单点与拟合入口 | [lqr.py](lqr.py) |
| 非线性模型与线性化 | [serial_leg_dynamics.py](serial_leg_dynamics.py) |

从 `WheelLegChassis` 目录执行，Python 需安装 NumPy。

```powershell
# 有云台。样本之间按 CAD 表分段线性插值 L、y、Ip。
python DynamicDesign/dynamics/lqr.py single --body with-gimbal --lt-mm 220
python DynamicDesign/dynamics/lqr.py fit --body with-gimbal --save lqr_with_gimbal.json

# 无云台。改变 Lt，沿用 212.48 mm 处的 L、y、Ip。
python DynamicDesign/dynamics/lqr.py single --body without-gimbal --lt-mm 212.48
python DynamicDesign/dynamics/lqr.py fit --body without-gimbal --save lqr_without_gimbal.json

# 独立录入一组物理参数。
python DynamicDesign/dynamics/lqr.py manual --q 10 1 50 10 800 1 --r 20 1
```

三个命令都可指定 `--q`、`--r`、`--phi-e`（弧度）。默认状态权重按 `theta, theta_dot, x, x_dot, phi, phi_dot` 排列为 `10 1 50 10 800 1`，输入权重按 `T, Tp` 排列为 `20 1`。默认机体配平角为 0，有云台双表默认七次，无云台和单表默认五次。省略 `--body` 时使用有云台构型。已有新数据时，`single` 和 `fit` 可用 `--profiles` 指定配置 JSON，也可用 `--leg-data` 覆盖所选构型的腿长 CSV。

脚本在每个采样腿长先算该点配平状态和连续 A/B，再算 K。拟合输出按升幂排列，`LQR_K_C[n][row][col]` 为 s 的 n 次项，`LQR_THETA_E_C[n]` 同理。输出同时给出归一化公式及每侧 `LQR_TP_E_NM`。使用 Horner 法评价时从最高次开始。默认有云台使用两侧同腿长质量属性的平均值，计算范围为 107.349–445.165 mm，无云台为 150–325 mm。使用自带腿长 CSV 时采用该表的腿长范围。

固件按有云台模型同时求 K 与配平腿角，先叠加配平髋力矩再换算驱动符号。各腿用各自的实测腿长。更换质量表时，同时更新系数、归一化参数、配平输入和多项式求值范围。遥控目标和正解限位分别在 Leg_Tasks.cpp 和 forward_solution.h 中设置。
