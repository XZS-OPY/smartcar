/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef SC_ROUTE_H
#define SC_ROUTE_H
#include "sc_config.h"
#include <stdint.h>

/* 每点仍为 6 字节。航向单位 0.01 度，转向单位 1%。 */
typedef struct {
    uint16_t ms;
    int16_t yaw_cd;
    int8_t steer;
    uint8_t power;                 /* v3: 标记、倒车、6 位油门幅度。v2: 标记、7 位前进百分比。 */
} ScPoint;
#define SC_MARK_BIT 0x80u
#define SC_REVERSE_BIT 0x40u
#define SC_MAG_MASK 0x3fu

typedef struct {
    uint32_t magic, version, sequence;
    uint16_t count, marks;
    ScPoint p[SC_ROUTE_MAX];
    uint32_t crc;
} ScRoute;

float sc_clamp(float x, float lo, float hi);
float sc_wrap_deg(float degrees);
void sc_route_reset(ScRoute *route);
float sc_point_throttle(const ScRoute *route, const ScPoint *point);
int sc_route_add(ScRoute *route, uint32_t ms, float yaw, float steer, float throttle, int mark);
int sc_route_unmark(ScRoute *route);
int sc_route_usable(const ScRoute *route);
int sc_route_valid(const ScRoute *route);
void sc_route_seal(ScRoute *route, uint32_t sequence);
#endif
