#ifndef SC_BOARD_H
#define SC_BOARD_H
#include "sc_route.h"
#include "sc_serial.h"
void sc_board_init(void);
uint32_t sc_ms(void);
void sc_tick_isr(void);
void sc_rc_isr(void);
void sc_gps_isr(void);
int sc_board_sensor(float *gyro,float *ds);
ScRc sc_board_rc(void);
int sc_board_ready(void);
void sc_board_drive(float steer,float throttle,int arm,int center);
unsigned sc_board_buttons(void);
void sc_display_clear(void);
void sc_display_text(unsigned x,unsigned y,const char *str);
void sc_display_point(unsigned x,unsigned y,int selected);
unsigned sc_display_width(void);
unsigned sc_display_height(void);
int sc_store_load(ScRoute *r);
int sc_store_save(ScRoute *r);
#endif
