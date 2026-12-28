#ifndef SC_SERIAL_H
#define SC_SERIAL_H
#include <stdint.h>
typedef struct { uint16_t ch[6]; uint32_t tick; uint8_t valid; } ScRc;
typedef struct { double lat,lon; float speed,course; uint32_t tick; uint8_t valid; } ScGps;
void sc_sbus_byte(uint8_t b,uint32_t now_us,uint32_t now_ms);
ScRc sc_rc_snapshot(void);
void sc_gps_byte(uint8_t b);
void sc_gps_process(uint32_t now);
ScGps sc_gps_snapshot(void);
#endif
