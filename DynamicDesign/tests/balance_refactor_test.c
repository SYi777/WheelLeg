#include "balance.h"
#include "VMC.h"
#include "INS_task.h"
#include <math.h>
#include <stdio.h>
void Old_Update(balance_t *, const balance_shared_t *, const vmc_t *, const INS_t *);
int main(void) {
 balance_t l={0},r={0},old={0}; balance_shared_t sh={0},ref={0}; vmc_t vmc={0}; INS_t ins={0};
 for(int i=0;i<1000;i++) {
  float a=(i%37-18)*0.013f,b=(i%41-20)*0.017f;
  vmc.theta_b=a; vmc.dtheta_b=b; ins.Pitch=(i%17-8)*.02f; ins.Gyro[PITCH_GYRO_AXIS]=(i%19-9)*.11f;
  sh.x=(i%23-11)*.3f; sh.v=(i%29-14)*.12f;
  Balance_StateUpdate(&l,&sh,a,b,LQR_PITCH_SIGN*ins.Pitch,LQR_PITCH_SIGN*ins.Gyro[PITCH_GYRO_AXIS]);
  Balance_StateUpdate(&r,&sh,b,a,LQR_PITCH_SIGN*ins.Pitch,LQR_PITCH_SIGN*ins.Gyro[PITCH_GYRO_AXIS]);
  Balance_MeanUpdate(&sh,&l,&r);
  ref=sh; ref.theta=.5f*(LQR_LEG_SIGN*a+LQR_LEG_SIGN*b)-LQR_PITCH_SIGN*ins.Pitch;
  ref.dtheta=.5f*(LQR_LEG_SIGN*b+LQR_LEG_SIGN*a)-LQR_PITCH_SIGN*ins.Gyro[PITCH_GYRO_AXIS];
  Old_Update(&old,&ref,&vmc,&ins); Balance_LQRCalc(&l,&sh,212.48f);
  // The frozen reference K is rounded to four decimals; the fit is anchored at 153 mm.
  if(fabsf(old.T-l.T)>5e-4f || fabsf(old.Tp-l.Tp)>.5f || fabsf(old.theta-l.theta)>1e-6f) {printf("FAIL: %d\n",i);return 1;}
 }
 printf("PASS: 1000 original/refactored state and LQR comparisons\n");return 0;
}
