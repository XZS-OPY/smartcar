/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_control.h"
#include <math.h>
#include <string.h>

static float stick(uint16_t value, int center)
{
    float x = ((float)value - center) / SC_RC_SPAN;
    return fabsf(x) < 0.06f ? 0 : sc_clamp(x, -1, 1);
}

ScDrive sc_rc_input(const ScRc *rc)
{
    ScDrive d;
    d.steer = SC_RC_STEER_SIGN * stick(rc->ch[0], SC_RC_STEER_CENTER);
    /* 正油门前进，负油门倒车，中位死区内立即撤掉动力。 */
    d.throttle = SC_RC_THROTTLE_SIGN * stick(rc->ch[1], SC_RC_THROTTLE_CENTER);
    return d;
}

void sc_drive_stop(ScOutput *out, uint32_t now)
{
    if (out->throttle != 0) out->stopped_at = now;
    out->throttle = out->steer = 0;
}

void sc_drive_step(ScOutput *out, ScDrive demand, uint32_t now, uint32_t dt_ms)
{
    float dt = sc_clamp((float)dt_ms, 0, 20);
    float magnitude = sc_clamp(fabsf(demand.throttle), 0, 1);
    int requested = (demand.throttle > 0) - (demand.throttle < 0);
    out->steer += sc_clamp(demand.steer - out->steer, -0.012f * dt, 0.012f * dt);
    if (out->throttle != 0 && requested != out->direction) {
        out->throttle = 0;
        out->stopped_at = now;
    }
    if (out->throttle == 0 && now - out->stopped_at >= SC_DIRECTION_PAUSE_MS)
        out->direction = 0;
    /* 等待期间仍响应转向，始终看当前扳机，不缓存之前的倒车请求。 */
    if (!requested || (out->direction && requested != out->direction)) return;
    out->direction = requested;
    out->throttle = requested * sc_clamp(magnitude, 0, fabsf(out->throttle) + 0.003f * dt);
}

void sc_follow_begin(ScFollower *f)
{
    memset(f, 0, sizeof(*f));
}

/* 路线进入回放前做一次完整检查。按单调时间推进，跨越 ±180 度时取短弧。 */
int sc_follow_step(ScFollower *f, const ScRoute *r, uint32_t ms, float yaw, ScDrive *out)
{
    const ScPoint *a, *b;
    float t, target, correction, from, to;
    out->steer = out->throttle = 0;
    if (r->count < 2 || r->count > SC_ROUTE_MAX || f->index >= r->count) return -1;
    while (f->index + 1 < r->count && ms >= r->p[f->index + 1].ms) {
        f->index++;
        if (r->p[f->index].power & SC_MARK_BIT) f->marks++;
    }
    if (f->index + 1 >= r->count) return 0;
    a = &r->p[f->index];
    b = a + 1;
    if (ms < a->ms || b->ms <= a->ms) return -1;
    t = (float)(ms - a->ms) / (b->ms - a->ms);
    target = a->yaw_cd * 0.01f + t * sc_wrap_deg((b->yaw_cd - a->yaw_cd) * 0.01f);
    f->error_deg = sc_wrap_deg(target - yaw);
    if (fabsf(f->error_deg) > SC_YAW_ABORT_DEG) return -1;
    correction = sc_clamp(SC_YAW_KP * f->error_deg, -SC_YAW_TRIM_MAX, SC_YAW_TRIM_MAX);
    from = sc_point_throttle(r, a);
    to = sc_point_throttle(r, b);
    /* 只在同向有动力时插值。保持停车区间，保留原始转向，只反转倒车纠偏项。 */
    out->throttle = from * to > 0 ? from + t * (to - from) : from;
    if (from < 0) correction = -correction;
    if (from == 0) correction = 0;
    out->steer = sc_clamp((a->steer + t * (b->steer - a->steer)) * 0.01f + correction, -1, 1);
    return 1;
}
