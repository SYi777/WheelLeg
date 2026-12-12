# 动力学与 LQR 计算

| 内容 | 文件 |
| --- | --- |
| 世界系符号、牛顿欧拉方程、配平、连续 A/B、调度 | [动力学公式](动力学公式.md) |
| 有云台的机体参数与复算结果 | [有云台](有云台.md) |
| 无云台的机体参数采集与复算 | [无云台](无云台.md) |
| CAD 左侧视图、轮腿质量和腿长样本 | [cad_mass_properties](cad_mass_properties/README.md) |
| 单点与拟合入口 | [lqr.py](lqr.py) |
| 非线性模型与线性化 | [serial_leg_dynamics.py](serial_leg_dynamics.py) |

从 `WheelLegChassis` 目录执行，Python 需安装 NumPy。

```powershell
# 按 CAD 表独立算一个腿长。样本之间分段线性插值 L、y、Ip。
python DynamicDesign/dynamics/lqr.py single --body with-gimbal --lt-mm 220

# 按所有 CAD 点拟合 K 和 theta_e，终端输出 C 系数，可选保存 JSON。
python DynamicDesign/dynamics/lqr.py fit --body with-gimbal --degree 5 --save lqr_fit.json

# 独立录入一组物理参数。
python DynamicDesign/dynamics/lqr.py manual --q 10 1 50 10 800 1 --r 20 1
```

三个命令都可指定 `--q`、`--r`、`--phi-e`（弧度）。默认状态权重按 `theta, theta_dot, x, x_dot, phi, phi_dot` 排列为 `10 1 50 10 800 1`，输入权重按 `T, Tp` 排列为 `20 1`。默认机体配平角为 0。已有新数据时，`single` 和 `fit` 可以用 `--profiles` 指定机体、轮和腿质量的 JSON，用 `--leg-data` 指定新腿长 CSV。

脚本在每个采样腿长先算该点配平状态和连续 A/B，再算 K。拟合输出按升幂排列，`LQR_K_C[n][row][col]` 为 s 的 n 次项，`LQR_THETA_E_C[n]` 同理。输出同时给出归一化公式及每侧 `LQR_TP_E_NM`。使用 Horner 法评价时从最高次开始。当前数据覆盖 155–320 mm，计算限定在这个区间内。

现有固件的系数以 153 mm 为基准，标称区间是 150–325 mm。这里的 CAD 曲线采用新归一化、变化的腿质心和惯量及新的配平。接入时需一并更新求值式、范围、配平腿角与配平输入。
