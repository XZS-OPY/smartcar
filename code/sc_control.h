#ifndef SC_CONTROL_H
#define SC_CONTROL_H
#include "sc_route.h"
typedef struct { float kp,ki,kd,integral,last; int initialized; } ScPid;
typedef struct { unsigned target; float error; ScPid speed; } ScFollower;
void sc_pid_reset(ScPid *p);
float sc_pid_step(ScPid *p,float error,float dt,float limit);
void sc_follow_begin(ScFollower *f);
int sc_follow_step(ScFollower *f,const ScRoute *r,const ScPose *p,float dt,float maxspeed,float steer_kp,float *steer,float *throttle);
#endif
