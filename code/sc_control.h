/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef SC_CONTROL_H
#define SC_CONTROL_H
#include "sc_route.h"
#include "sc_serial.h"

typedef struct {
    float steer, throttle;
} ScDrive;

/* 独立于录制/回放模式保存换向计时，接管和停机都不能绕过它。 */
typedef struct {
    float steer, throttle;
    int direction;
    uint32_t stopped_at;
} ScOutput;

typedef struct {
    unsigned index, marks;
    float error_deg;
} ScFollower;

ScDrive sc_rc_input(const ScRc *rc);
void sc_drive_stop(ScOutput *out, uint32_t now);
void sc_drive_step(ScOutput *out, ScDrive demand, uint32_t now, uint32_t dt_ms);
void sc_follow_begin(ScFollower *f);
int sc_follow_step(ScFollower *f, const ScRoute *r, uint32_t ms, float yaw, ScDrive *out);
#endif
