/**
 * @file slip_kf.c
 * @brief Diagnostic wheel-slip innovation filter; never changes motor output.
 * @Date
 *
 * State: [forward velocity, forward accelerometer bias]. The acceleration is
 * a process input, and the kinematically corrected wheel velocity is a
 * measurement. A sustained rejected innovation indicates suspected slip,
 * not a proof of tire-ground slip.
 */
#include "slip_kf.h"
#include <math.h>
#include <string.h>

/* Initial diagnostic values, to be checked against a no-slip VOFA recording. */
#define SLIP_KF_WHEEL_STD_M_S       0.04f
#define SLIP_KF_ACCEL_STD_M_S2      1.50f
#define SLIP_KF_BIAS_RW_STD_M_S2    0.20f
#define SLIP_KF_MIN_RESIDUAL_M_S    0.15f
#define SLIP_KF_NIS_LIMIT          9.0f
#define SLIP_KF_BAD_TIME_S         0.030f
#define SLIP_KF_RECOVER_TIME_S     0.100f
#define SLIP_KF_MAX_UNAVAILABLE_S  0.100f

void SlipKF_Reset(slip_kf_t *kf)
{
    if (kf == 0) return;
    memset(kf, 0, sizeof(*kf));
    kf->status = SLIP_KF_UNKNOWN;
}

void SlipKF_Update(slip_kf_t *kf, float v_wheel, float a_forward,
                   float dt_s, uint8_t valid)
{
    if (kf == 0) return;
    if (!(dt_s > 0.0f && dt_s <= 0.010f) ||
        !(fabsf(v_wheel) < 1000000.0f) ||
        !(fabsf(a_forward) < 1000000.0f)) {
        kf->status = SLIP_KF_UNKNOWN;
        return;
    }

    if (!valid) {
        kf->unavailable_s += dt_s;
        kf->bad_time_s = 0.0f;
        kf->good_time_s = 0.0f;
        kf->status = SLIP_KF_UNKNOWN;
        if (kf->unavailable_s > SLIP_KF_MAX_UNAVAILABLE_S)
            kf->initialized = 0U;
        return;
    }
    kf->unavailable_s = 0.0f;

    if (!kf->initialized) {
        kf->v = v_wheel;
        kf->accel_bias = 0.0f;
        kf->p00 = 0.0016f;
        kf->p01 = 0.0f;
        kf->p11 = 0.04f;
        kf->innovation = 0.0f;
        kf->innovation_var = kf->p00 +
                             SLIP_KF_WHEEL_STD_M_S * SLIP_KF_WHEEL_STD_M_S;
        kf->nis = 0.0f;
        kf->bad_time_s = 0.0f;
        kf->good_time_s = 0.0f;
        kf->initialized = 1U;
        kf->status = SLIP_KF_NORMAL;
        return;
    }

    /* Prediction: v+ = v + (a - bias) dt; bias+ = bias. */
    kf->v += (a_forward - kf->accel_bias) * dt_s;
    float p00 = kf->p00 - 2.0f * dt_s * kf->p01
              + dt_s * dt_s * kf->p11
              + (SLIP_KF_ACCEL_STD_M_S2 * dt_s)
              * (SLIP_KF_ACCEL_STD_M_S2 * dt_s);
    float p01 = kf->p01 - dt_s * kf->p11;
    float p11 = kf->p11 + SLIP_KF_BIAS_RW_STD_M_S2
              * SLIP_KF_BIAS_RW_STD_M_S2 * dt_s;

    /* Innovation is computed before wheel correction. A bad wheel sample is
     * rejected immediately, while the status needs a sustained discrepancy. */
    float s = p00 + SLIP_KF_WHEEL_STD_M_S * SLIP_KF_WHEEL_STD_M_S;
    float residual = v_wheel - kf->v;
    float nis = residual * residual / s;
    uint8_t bad = (fabsf(residual) > SLIP_KF_MIN_RESIDUAL_M_S)
               && (nis > SLIP_KF_NIS_LIMIT);
    kf->innovation = residual;
    kf->innovation_var = s;
    kf->nis = nis;

    if (bad) {
        kf->bad_time_s += dt_s;
        kf->good_time_s = 0.0f;
        if (kf->bad_time_s >= SLIP_KF_BAD_TIME_S)
            kf->status = SLIP_KF_SUSPECT;
    } else {
        kf->bad_time_s = 0.0f;
        kf->good_time_s += dt_s;
        if (kf->good_time_s >= SLIP_KF_RECOVER_TIME_S)
            kf->status = SLIP_KF_NORMAL;
        float k0 = p00 / s;
        float k1 = p01 / s;
        kf->v += k0 * residual;
        kf->accel_bias += k1 * residual;
        p11 -= k1 * p01;
        p01 *= (1.0f - k0);
        p00 *= (1.0f - k0);
    }
    kf->p00 = p00;
    kf->p01 = p01;
    kf->p11 = p11;
}
