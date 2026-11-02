#ifndef SLIP_KF_H
#define SLIP_KF_H

#include <stdint.h>

/* Diagnostic only. v_wheel and a_forward must refer to the same physical
 * point and the same forward-positive axis before valid is set to 1. */
typedef enum {
    SLIP_KF_UNKNOWN = 0,
    SLIP_KF_NORMAL = 1,
    SLIP_KF_SUSPECT = 2
} slip_kf_status_t;

typedef struct {
    float v;                 /* Inertial/wheel fused forward velocity [m/s] */
    float accel_bias;        /* Forward accelerometer bias [m/s^2] */
    float p00, p01, p11;     /* Covariance of [v, accel_bias] */
    float innovation;        /* Wheel velocity minus predicted velocity [m/s] */
    float innovation_var;    /* S [m^2/s^2] */
    float nis;               /* Innovation^2 / S */
    float bad_time_s;
    float good_time_s;
    float unavailable_s;
    uint8_t initialized;
    slip_kf_status_t status;
} slip_kf_t;

void SlipKF_Reset(slip_kf_t *kf);
void SlipKF_Update(slip_kf_t *kf, float v_wheel, float a_forward,
                   float dt_s, uint8_t valid);

#endif
