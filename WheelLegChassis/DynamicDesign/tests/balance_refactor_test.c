#include "balance.h"
#include "balance_refactor_legacy.h"
#include "VMC.h"
#include "INS_task.h"
#include <math.h>
#include <stdio.h>

void Old_Update(old_balance_t *, const legacy_shared_t *, const vmc_t *, const INS_t *);

static int closeEnough(float a, float b, float tolerance)
{
    return fabsf(a - b) <= tolerance;
}

int main(void)
{
    balance_t left = {0}, right = {0};
    old_balance_t old = {0};
    legacy_shared_t legacy = {0};
    vmc_t vmc = {0};
    INS_t ins = {0};

    // 逐点求解 CARE 的参考值。覆盖 180 度两侧、平衡接管与长腿。
    const float reference[][3] = {
        // Lt [mm], T_drive [N*m], Tp [N*m]
        {120.0f,     0.14150656f, 1.48935389f},
        {135.6466f,  0.11822570f, 1.36816134f},
        {155.0f,     0.08818539f, 1.23014113f},
        {220.0f,    -0.01130705f, 0.87981801f},
        {320.0f,    -0.15222437f, 0.57891619f}
    };
    left.theta = 0.04f;
    left.dtheta = -0.10f;
    for (unsigned i = 0; i < sizeof(reference) / sizeof(reference[0]); ++i) {
        Balance_LQRCalc(&left, reference[i][0], 0.07f, -0.11f, -0.02f, 0.13f);
        if (!closeEnough(left.T_drive, reference[i][1], 0.001f) ||
            !closeEnough(left.Tp, reference[i][2], 0.002f)) {
            printf("FAIL: scheduled LQR sample %u\n", i);
            return 1;
        }
    }

    // 155 mm 水平配平时，轮力矩接近零，髋力矩维持静态配平。
    left.theta = 0.037099668f;
    left.dtheta = 0.0f;
    Balance_LQRCalc(&left, 155.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (!closeEnough(left.T_drive, 0.0f, 0.001f) ||
        !closeEnough(left.Tp, 0.56891739f, 0.002f)) {
        printf("FAIL: equilibrium torque\n");
        return 1;
    }

    // 与历史版本对照腿角和角速度。等长、等角时两腿输出一致。
    for (int i = 0; i < 1000; ++i) {
        float alpha = (i % 37 - 18) * 0.013f;
        float dalpha = (i % 41 - 20) * 0.017f;
        float x = (i % 23 - 11) * 0.3f;
        float v = (i % 29 - 14) * 0.12f;
        float phi, dphi;

        vmc.alpha = alpha;
        vmc.dalpha = dalpha;
        ins.Pitch = (i % 17 - 8) * 0.02f;
        ins.Gyro[PITCH_GYRO_AXIS] = (i % 19 - 9) * 0.11f;
        phi = LQR_PITCH_SIGN * ins.Pitch;
        dphi = LQR_PITCH_SIGN * ins.Gyro[PITCH_GYRO_AXIS];

        Balance_StateUpdate(&left, alpha, dalpha, phi, dphi);
        Balance_StateUpdate(&right, alpha, dalpha, phi, dphi);
        Balance_LQRCalc(&left, 212.48f, x, v, phi, dphi);
        Balance_LQRCalc(&right, 212.48f, x, v, phi, dphi);

        legacy.theta = left.theta;
        legacy.dtheta = left.dtheta;
        legacy.x = x;
        legacy.v = v;
        Old_Update(&old, &legacy, &vmc, &ins);

        if (!closeEnough(old.theta, left.theta, 1e-6f) ||
            !closeEnough(old.dtheta, left.dtheta, 1e-6f) ||
            !closeEnough(left.T_drive, right.T_drive, 1e-6f) ||
            !closeEnough(left.Tp, right.Tp, 1e-3f)) {
            printf("FAIL: equal legs, sample %d\n", i);
            return 1;
        }
    }

    // 同一份 x/v 和机身姿态；不同腿角与腿长应各自产生输出。
    {
        const float x = 0.008f, v = -0.012f;
        const float phi = 0.005f, dphi = -0.003f;
        float left_T, left_Tp, right_T, right_Tp;
        Balance_StateUpdate(&left, 0.02f, 0.01f, phi, dphi);
        Balance_StateUpdate(&right, -0.015f, -0.02f, phi, dphi);
        Balance_LQRCalc(&left, 170.0f, x, v, phi, dphi);
        Balance_LQRCalc(&right, 210.0f, x, v, phi, dphi);
        left_T = left.T_drive; left_Tp = left.Tp;
        right_T = right.T_drive; right_Tp = right.Tp;
        if (closeEnough(left_T, right_T, 1e-3f) ||
            closeEnough(left_Tp, right_Tp, 1e-3f)) {
            printf("FAIL: distinct legs produced the same output\n");
            return 1;
        }

        // 互换左右输入后，输出也应互换；不能隐含使用平均腿角或平均腿长。
        Balance_StateUpdate(&left, -0.015f, -0.02f, phi, dphi);
        Balance_StateUpdate(&right, 0.02f, 0.01f, phi, dphi);
        Balance_LQRCalc(&left, 210.0f, x, v, phi, dphi);
        Balance_LQRCalc(&right, 170.0f, x, v, phi, dphi);
        if (!closeEnough(left.T_drive, right_T, 1e-6f) ||
            !closeEnough(left.Tp, right_Tp, 1e-3f) ||
            !closeEnough(right.T_drive, left_T, 1e-6f) ||
            !closeEnough(right.Tp, left_Tp, 1e-3f)) {
            printf("FAIL: swapping legs changed the outputs\n");
            return 1;
        }
    }

    printf("PASS: scheduled LQR, equilibrium, 1000 equal-leg samples and separate-leg symmetry\n");
    return 0;
}
