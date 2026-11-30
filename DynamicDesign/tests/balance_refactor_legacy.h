#ifndef BALANCE_REFACTOR_LEGACY_H
#define BALANCE_REFACTOR_LEGACY_H

/* Frozen pre-refactor state layout, used only by the numerical comparison. */
typedef struct
{
    float theta, dtheta;
    float x, v;
    float phi, dphi;
    float T, Tp;
} old_balance_t;

/* Historical shared input; kept inside this test, not exposed by balance.h. */
typedef struct
{
    float theta, dtheta;
    float x, v;
    float vL, vR;
} legacy_shared_t;

#endif
