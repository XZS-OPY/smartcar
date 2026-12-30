/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef SC_SERIAL_H
#define SC_SERIAL_H
#include <stdint.h>
typedef struct {
    uint16_t ch[6];
    uint32_t tick, faults;
    uint8_t valid;
} ScRc;
void sc_sbus_byte(uint8_t b, uint32_t now_us, uint32_t now_ms);
ScRc sc_rc_snapshot(void);
#endif
