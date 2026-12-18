# 串联轮腿建模与控制

实物采用串联腿，正逆解使用共轴并联连杆等效模型。从车辆左侧看，以髋轴 O 为原点，+x 朝车头，+y 向下，B 为轮心。

## 资料导航

| 要查的内容 | 入口 |
| --- | --- |
| 构型、跨 180° 选解与雅可比 | [方案第 2 节](方案.md#2-机构与已完成的验证) · [Python 验证](kinematics/verify_jacobian.py) · [MATLAB 验证](kinematics/verify_jacobian.m) |
| 机体参数、单腿质心与惯量 | [CAD 采样说明及数据表](dynamics/cad_mass_properties/README.md) · [模型配置](dynamics/profiles.json) |
| 动力学、配平与 LQR | [公式推导](dynamics/动力学公式.md) · [有云台](dynamics/有云台.md) · [无云台](dynamics/无云台.md) · [计算说明](dynamics/README.md) |
| 整车控制 | [状态机设计稿](整车状态机与云台协同设计.md) · [状态转移图](整车状态机设计.png) · [底盘与云台控制框图](底盘与云台控制框图.png) |
| 调试与验证 | [打滑检测与遥控](打滑检测与遥控运动控制.md) · [VOFA 通道](VOFA_调试通道.md) · [控制回归测试](tests/) |
| 历史与参考 | [早期推导和试验记录](archive/) · [开源参考文档](<串联腿机器人建模与控制开源文档(1).pdf>) |

## 常用命令

在 `WheelLegChassis` 目录执行。LQR 计算依赖 NumPy，运动学验证还需 SymPy。

```powershell
# 验证正逆解、雅可比与虚功
python DynamicDesign/kinematics/verify_jacobian.py

# 计算有云台构型在 220 mm 腿长下的配平点、A、B 和 K
python DynamicDesign/dynamics/lqr.py single --body with-gimbal --lt-mm 220

# 拟合随腿长变化的 K 和配平角，输出 C 数组
python DynamicDesign/dynamics/lqr.py fit --body with-gimbal
```

[平衡控制](../Algorithm/balance.c)按左右腿各自的实测腿长求值。[正解张角限位](../Kinematics/forward_solution.h)和[遥控腿长范围](../Tasks/Leg_Tasks.cpp)分别设置，CAD 采样端点仅用于拟合。
