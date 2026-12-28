/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_route.h"
#include <math.h>
#include <string.h>
#include <stddef.h>
#define MAGIC 0x53435254u
float sc_clamp(float x,float lo,float hi){ return x<lo?lo:(x>hi?hi:x); }
float sc_wrap(float r){ while(r>SC_PI) r-=2*SC_PI; while(r<-SC_PI) r+=2*SC_PI; return r; }
void sc_pose_reset(ScPose *p){ memset(p,0,sizeof(*p)); }
/* 用编码器里程及陀螺仪角速度做中点积分，不对加速度二次积分。 */
void sc_pose_step(ScPose *p,float gyro_dps,float ds,float dt){
    float dyaw=gyro_dps*SC_PI/180.0f*dt;
    float mid=p->yaw+dyaw*0.5f;
    if(dt<=0.0f || dt>0.1f) return;
    p->x+=ds*cosf(mid); p->y+=ds*sinf(mid);
    p->yaw=sc_wrap(p->yaw+dyaw); p->speed=ds/dt; p->distance+=fabsf(ds);
}
static int coord(float x){ return x>=-2000.0f && x<=2000.0f; }
void sc_route_reset(ScRoute *r){ memset(r,0,sizeof(*r)); r->magic=MAGIC; r->version=1; }
/* 仅达到采点间距时记录，避免停车时大量重复点；满容量返回-1。 */
int sc_route_point(ScRoute *r,float x,float y,float spacing){
    float dx,dy;
    if(!coord(x)||!coord(y)||spacing<0) return -1;
    if(r->count){ dx=x-r->p[r->count-1].x; dy=y-r->p[r->count-1].y;
        if(dx*dx+dy*dy<spacing*spacing) return 0; }
    if(r->count>=SC_ROUTE_MAX) return -1;
    r->p[r->count].x=x; r->p[r->count++].y=y; return 1;
}
int sc_route_move(ScRoute *r,unsigned i,float dx,float dy){
    if(i>=r->count || !coord(r->p[i].x+dx)||!coord(r->p[i].y+dy)) return 0;
    r->p[i].x+=dx; r->p[i].y+=dy; return 1;
}
int sc_route_insert(ScRoute *r,unsigned i){
    ScPoint mid;
    if(i+1>=r->count || r->count>=SC_ROUTE_MAX) return 0;
    mid.x=(r->p[i].x+r->p[i+1].x)*0.5f; mid.y=(r->p[i].y+r->p[i+1].y)*0.5f;
    memmove(&r->p[i+2],&r->p[i+1],(r->count-i-1)*sizeof(ScPoint));
    r->p[i+1]=mid; r->count++; return 1;
}
int sc_route_delete(ScRoute *r,unsigned i){
    if(i>=r->count) return 0;
    memmove(&r->p[i],&r->p[i+1],(r->count-i-1)*sizeof(ScPoint));
    r->count--; memset(&r->p[r->count],0,sizeof(ScPoint)); return 1;
}
uint32_t sc_route_crc(const ScRoute *r){
    const unsigned char *b=(const unsigned char*)r;
    uint32_t c=0xffffffffu; unsigned i,j;
    for(i=0;i<offsetof(ScRoute,crc);i++){
        c^=b[i]; for(j=0;j<8;j++) c=(c>>1)^((c&1)?0xedb88320u:0u);
    }
    return ~c;
}
void sc_route_seal(ScRoute *r,uint32_t sequence){ r->sequence=sequence; r->crc=sc_route_crc(r); }
int sc_route_usable(const ScRoute *r){
    unsigned i; if(r->count<2 || r->count>SC_ROUTE_MAX) return 0;
    for(i=0;i<r->count;i++) if(!coord(r->p[i].x)||!coord(r->p[i].y)) return 0;
    return sc_route_length(r)>0.1f;
}
int sc_route_valid(const ScRoute *r){
    return r->magic==MAGIC && r->version==1 && r->count<=SC_ROUTE_MAX &&
        r->crc==sc_route_crc(r) && (!r->count || sc_route_usable(r));
}
float sc_route_length(const ScRoute *r){
    float len=0,dx,dy; unsigned i;
    for(i=1;i<r->count && i<SC_ROUTE_MAX;i++){ dx=r->p[i].x-r->p[i-1].x; dy=r->p[i].y-r->p[i-1].y; len+=sqrtf(dx*dx+dy*dy); }
    return len;
}
