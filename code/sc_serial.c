/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_serial.h"
#include "sc_config.h"

/* 逐飞接收机：100000 8E2，25 字节。主循环在关中断的短临界区内取快照。 */
static volatile ScRc rc;
static uint8_t frame[25], used;
static uint32_t previous_us;

void sc_sbus_byte(uint8_t b, uint32_t us, uint32_t ms)
{
    unsigned i, j, bit;
    if (us - previous_us > 3000u) used = 0;
    previous_us = us;
    if (!used && b != 0x0f) return;
    frame[used++] = b;
    if (used != sizeof(frame)) return;
    used = 0;
    if (frame[24] != 0) return;
    /* 即使下一帧在主循环前到达，也不能掩盖失控标志或超时。 */
    if ((frame[23] & 0x0c) || (rc.valid && ms - rc.tick >= SC_RC_TIMEOUT_MS))
        rc.faults++;
    for (i = 0; i < 6; i++) {
        uint16_t value = 0;
        for (j = 0; j < 11; j++) {
            bit = i * 11 + j;
            value |= ((frame[1 + bit / 8] >> (bit % 8)) & 1u) << j;
        }
        rc.ch[i] = value;
    }
    rc.tick = ms;
    rc.valid = (frame[23] & 0x0c) == 0;
}

ScRc sc_rc_snapshot(void)
{
    return rc;
}
