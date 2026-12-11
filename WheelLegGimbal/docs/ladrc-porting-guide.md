# 通用 LADRC 移植与调参指南

本分支（`feat/ladrc-gimbal`）回归原步兵工程的扁平目录结构：
- `Control/` 只保留纯算法库：`ladrc.c/.h`、`pid.c/.h`、`controller.c/.h`。
- `Task/` 只保留实际 RTOS 任务：云台全部收拢在 [Task/gimbal_task.c](../Task/gimbal_task.c)，VOFA 仅留 [Task/vofa_task.c](../Task/vofa_task.c)。
- `Debug/` 统一收纳所有 VOFA 协议、配置、转向测时和掉速出弹检测文件。

---

## 1. 移植到其他车型（只拷 2 个文件、3 个函数）

[Control/ladrc.h](../Control/ladrc.h) 和 [Control/ladrc.c](../Control/ladrc.c) 与 `pid.c/.h` 风格一致，零硬件依赖：

```c
// 1. 上电初始化一次
LADRC_init(&YawCtrl.ladrc, b0, wc, wo, max_out, max_speed, 1U);

// 2. 无力 / 掉线时清零复位
LADRC_clear(&YawCtrl.ladrc, gyro_rad_s);

// 3. 控制周期内调用（全 SI 单位：rad, rad/s, s）
fp32 out = LADRC_calc(&YawCtrl.ladrc, ref, ref_dot, angle, gyro_rad_s, dt_s);
```

---

## 2. 调参顺序（直接改 `YawCtrl.ladrc` / `PitchCtrl.ladrc`）

运行中可在调试器（Live Watch / Ozone）直接修改 `YawCtrl.ladrc.b0 / wc / wo` 或 `PitchCtrl.ladrc.b0 / wc / wo`，同时观察 `z2`、`dist_out`、`out`：

1. **确认方向**：正的 `out` 必须让 `angle` 和 `gyro` 朝正方向加速；若电机反向（如本车 Pitch），在输出边界取反即可，不要把 `b0` 填成负数。
2. **定 `b0`（先偏大更保守）**：$b_0 \approx 1 / (\text{产生 } 1\text{ rad/s}^2 \text{ 所需的电机指令})$。没测过惯量时宁大勿小。
3. **拉 `wc` 和 `wo`**：固定 $w_o \approx (3 \sim 5) w_c$，从 `wc = 15~20` 往上拉直到响应够快且无高频抖动；若切靶过冲，调小 `max_speed` 或略微调大 `b0`。
