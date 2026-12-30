/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_route.h"
#include <stddef.h>
#include <string.h>

#define ROUTE_MAGIC 0x5343494du
#define FORWARD_VERSION 2u
#define ROUTE_VERSION 3u

float sc_clamp(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

float sc_wrap_deg(float degrees)
{
    while (degrees > 180.0f) degrees -= 360.0f;
    while (degrees < -180.0f) degrees += 360.0f;
    return degrees;
}

void sc_route_reset(ScRoute *r)
{
    memset(r, 0, sizeof(*r));
    r->magic = ROUTE_MAGIC;
    r->version = ROUTE_VERSION;
}

static int rounded(float x)
{
    return (int)(x + (x < 0 ? -0.5f : 0.5f));
}

float sc_point_throttle(const ScRoute *r, const ScPoint *p)
{
    /* v2 中的 64..100 仍是前进，不能把第 6 位当作倒车标志。 */
    if (r->version == FORWARD_VERSION) return (p->power & 0x7fu) * 0.01f;
    return (p->power & SC_MAG_MASK) * ((p->power & SC_REVERSE_BIT) ? -1.0f : 1.0f) / SC_MAG_MASK;
}

int sc_route_add(ScRoute *r, uint32_t ms, float yaw, float steer, float throttle, int mark)
{
    ScPoint *p;
    int power;
    if (r->version != ROUTE_VERSION || r->count >= SC_ROUTE_MAX || ms > 65535u ||
        (r->count && ms <= r->p[r->count - 1].ms)) return 0;
    p = &r->p[r->count++];
    p->ms = (uint16_t)ms;
    p->yaw_cd = (int16_t)rounded(sc_wrap_deg(yaw) * 100.0f);
    p->steer = (int8_t)rounded(sc_clamp(steer, -1, 1) * 100.0f);
    power = rounded(sc_clamp(throttle, -1, 1) * SC_MAG_MASK);
    p->power = (uint8_t)(power < 0 ? -power : power);
    if (power < 0) p->power |= SC_REVERSE_BIT;
    if (mark) {
        p->power |= SC_MARK_BIT;
        r->marks++;
    }
    return 1;
}

int sc_route_unmark(ScRoute *r)
{
    unsigned i;
    for (i = r->count; i; i--) {
        ScPoint *p = &r->p[i - 1];
        if (p->power & SC_MARK_BIT) {
            p->power &= ~SC_MARK_BIT;
            r->marks--;
            return 1;
        }
    }
    return 0;
}

int sc_route_usable(const ScRoute *r)
{
    unsigned i, marks = 0;
    int moved = 0;
    float previous = 0;
    if ((r->version != ROUTE_VERSION && r->version != FORWARD_VERSION) ||
        r->count < 3 || r->count > SC_ROUTE_MAX ||
        r->p[0].ms || r->p[0].yaw_cd || sc_point_throttle(r, &r->p[0]) ||
        r->p[r->count - 1].ms < 200 || sc_point_throttle(r, &r->p[r->count - 1])) return 0;
    for (i = 0; i < r->count; i++) {
        const ScPoint *p = &r->p[i];
        float throttle = sc_point_throttle(r, p);
        if ((i && p->ms <= r->p[i - 1].ms) ||
            p->yaw_cd < -18000 || p->yaw_cd > 18000 ||
            p->steer < -100 || p->steer > 100 || throttle > 1 ||
            (r->version == ROUTE_VERSION && (p->power & 0x7fu) == SC_REVERSE_BIT) ||
            previous * throttle < 0) return 0;
        if (p->power & SC_MARK_BIT) marks++;
        if (throttle) moved = 1;
        previous = throttle;
    }
    return moved && marks == r->marks;
}

static uint32_t route_crc(const ScRoute *r)
{
    const unsigned char *bytes = (const unsigned char *)r;
    uint32_t crc = 0xffffffffu;
    unsigned i, j;
    for (i = 0; i < offsetof(ScRoute, crc); i++) {
        crc ^= bytes[i];
        for (j = 0; j < 8; j++) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
    }
    return ~crc;
}

void sc_route_seal(ScRoute *r, uint32_t sequence)
{
    r->sequence = sequence;
    r->crc = route_crc(r);
}

int sc_route_valid(const ScRoute *r)
{
    return r->magic == ROUTE_MAGIC &&
           r->crc == route_crc(r) && sc_route_usable(r);
}
