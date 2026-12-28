#ifndef SC_ROUTE_H
#define SC_ROUTE_H
#include "sc_config.h"
#include <stdint.h>
/* 坐标以起跑点为原点，X向前、Y向左，单位米；航向逆时针为正。 */
typedef struct { float x,y; } ScPoint;
typedef struct { uint32_t magic,version,sequence,count; ScPoint p[SC_ROUTE_MAX]; uint32_t crc; } ScRoute;
typedef struct { float x,y,yaw,speed,distance; } ScPose;
float sc_clamp(float x,float lo,float hi);
float sc_wrap(float rad);
void sc_pose_reset(ScPose *p);
void sc_pose_step(ScPose *p,float gyro_dps,float ds,float dt);
void sc_route_reset(ScRoute *r);
int sc_route_point(ScRoute *r,float x,float y,float spacing);
int sc_route_move(ScRoute *r,unsigned i,float dx,float dy);
int sc_route_insert(ScRoute *r,unsigned i);
int sc_route_delete(ScRoute *r,unsigned i);
uint32_t sc_route_crc(const ScRoute *r);
void sc_route_seal(ScRoute *r,uint32_t sequence);
int sc_route_valid(const ScRoute *r);
int sc_route_usable(const ScRoute *r);
float sc_route_length(const ScRoute *r);
#endif
