/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_control.h"
#include <math.h>
#include <string.h>
void sc_pid_reset(ScPid *p){ p->integral=0; p->last=0; p->initialized=0; }
/* 带积分限幅的速度PID，输出归一化为[-limit,+limit]。 */
float sc_pid_step(ScPid *p,float error,float dt,float limit){
    float candidate,d=0,out;
    if(dt<=0||dt>0.1f) return 0;
    if(p->initialized) d=(error-p->last)/dt;
    candidate=sc_clamp(p->integral+error*dt,-2.0f,2.0f);
    out=p->kp*error+p->ki*candidate+p->kd*d;
    if(fabsf(out)<limit || out*error<0) p->integral=candidate;
    p->initialized=1; p->last=error; return sc_clamp(out,-limit,limit);
}
void sc_follow_begin(ScFollower *f){ memset(f,0,sizeof(*f)); f->target=1; f->speed.kp=1.2f; f->speed.ki=0.3f; }
/* 顺序跟踪相邻路线点，慢速绕行教学框架。禁止越过未确认障碍。 */
int sc_follow_step(ScFollower *f,const ScRoute *r,const ScPose *p,float dt,float maxspeed,float steer_kp,float *steer,float *throttle){
    float dx,dy,d,angle,wanted,ax,ay,len,t,cx,cy;
    *steer=0; *throttle=0;
    if(!sc_route_usable(r)||f->target>=r->count) return 0;
    while(f->target<r->count){
        dx=r->p[f->target].x-p->x; dy=r->p[f->target].y-p->y; d=sqrtf(dx*dx+dy*dy);
        if(d>0.11f) break;
        f->target++;
    }
    if(f->target>=r->count) return 0;
    ax=r->p[f->target].x-r->p[f->target-1].x;
    ay=r->p[f->target].y-r->p[f->target-1].y; len=ax*ax+ay*ay;
    if(len<0.00001f) return -1;
    cx=p->x-r->p[f->target-1].x; cy=p->y-r->p[f->target-1].y;
    t=sc_clamp((cx*ax+cy*ay)/len,0,1);
    f->error=sqrtf((cx-t*ax)*(cx-t*ax)+(cy-t*ay)*(cy-t*ay));
    if(f->error>0.65f) return -1;
    angle=sc_wrap(atan2f(dy,dx)-p->yaw);
    if(fabsf(angle)>1.8f) return -1;
    *steer=sc_clamp(angle*steer_kp,-1,1);
    wanted=maxspeed*sc_clamp(1.0f-fabsf(angle)*0.55f,0.25f,1.0f);
    if(f->target==r->count-1) wanted=sc_clamp(d*0.8f,0,wanted);
    *throttle=sc_clamp(sc_pid_step(&f->speed,wanted-p->speed,dt,1),0,1);
    return 1;
}
