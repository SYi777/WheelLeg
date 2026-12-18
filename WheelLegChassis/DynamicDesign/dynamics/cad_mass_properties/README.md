# 串联腿 CAD 采样

本批数据由 `branch_audit.zip` 提供，按 `总装.SLDASM` 的保存姿态连续变换零件。机械限位已从计算中移除。原总装 SHA-256 为 `0592F519A81B2E688C81FDA7C6010956B13B93C7CE519FDCCF532C6F2E352198`。

| 文件 | 内容 |
| --- | --- |
| [reference.csv](reference.csv) | 机体、单腿及车轮的质量属性。选用缓存包含隐藏件的 `body_if_hidden_counted` 行。 |
| [mass_left_conditional.csv](mass_left_conditional.csv) · [mass_right_conditional.csv](mass_right_conditional.csv) | 左右各 45 个腿长点的轮心、腿质心和绕质心的俯仰惯量。 |
| [geometry_conditional.csv](geometry_conditional.csv) | 两侧各点等效 A、C、B 坐标、驱动角和连续张角。 |

## 坐标与装配分支

以髋轴 O 为原点，从车辆左侧观察，+x 朝车头，+y 向下，右腿已统一坐标。qa 对应短款主动链轮和小腿传动，qb 对应长款主动链轮和大腿。实体膝为 C，虚拟 A 由小腿主动杆端 E 按 `A = E / 0.54` 换算。几何表的 qa、qb 是等效杆极角，线束与编码器零点待实物核对。

155 mm 竖直腿位时，左右均为 `A.x = +209.215 mm`、`C.x = −209.215 mm`、`qa = 4.957°`、`qb = 175.043°`。全表 `AC × AB < 0`，对应 `ASSEMBLY_MODE = 0`。主动杆反向共线时腿长约 135.6466 mm。[运动学说明](../../方案.md)

## 行程与干涉

原总装左侧小腿板与膝关节二级长连杆在 155 mm 时网格交叠约 253.86 mm³。用右板沿轴向镜像对照，原报告在 347 个检查点均未检出这对零件交叠。需核对实物左侧 H 附近的避让槽和垫片。

主连杆条件接触点约 107.35 和 445.16 mm。水平姿态驱动轮贴地时，辅助轮在约 115.03 mm 接地。这些边界用于解释采样区间，实机行程由新限位件和实际装配决定。

## 质量口径

每侧计入 36 个随动实例，包括轮端减速电机。包胶轮单列，固定髋驱动电机归机体。Ip 为单腿绕质心且平行于髋轴的转动惯量。使用 CAD 缓存质量和刚体平行轴换算。车轮和机体各自的惯量见 [有云台参数](../有云台.md)。

以 `B = (Bx, By)`、`Gp = (Gpx, Gpy)` 计算 `L = ((Bx−Gpx)Bx + (By−Gpy)By)/Lt` 和 `y = (By·Gpx−Bx·Gpy)/Lt`。竖直腿时 `L = Lt − Gpy`、`y = Gpx`。两侧对应点的质心分量差小于 0.024 mm，Ip 差小于 0.000014 kg·m²。

[早期九点表](leg_length_sweep.csv)与[旧标注图](left_side_annotated.png)使用早期质量分配，供追溯。
