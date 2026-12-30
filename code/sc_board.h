/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef SC_BOARD_H
#define SC_BOARD_H
#include "sc_route.h"
#include "sc_serial.h"
void sc_board_init(void);
uint32_t sc_ms(void);
void sc_tick_isr(void);
void sc_rc_isr(void);
int sc_board_gyro(float *gyro_dps);
ScRc sc_board_rc(void);
void sc_board_drive(float steer, float throttle, int arm);
unsigned sc_board_buttons(void);
void sc_display_line(unsigned row, const char *text);
int sc_store_load(ScRoute *r);
int sc_store_save(ScRoute *r);
#endif
