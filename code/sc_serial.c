/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_serial.h"
#include <string.h>
#include <stdlib.h>
#include <math.h>
/* 接收器SBUS: 100000,8E2; 25字节。通道为11位，bit2丢帧、bit3失控。
 * 帧间隔用于同步；长度检查防止坏帧写越界。ISR仅接收，主循环取快照。 */
static volatile ScRc rc;
static uint8_t sb[25],sb_n;
static uint32_t prev_us;
void sc_sbus_byte(uint8_t b,uint32_t us,uint32_t ms){
    unsigned i,j,pos; uint32_t val;
    if(us-prev_us>3000u) sb_n=0;
    prev_us=us;
    if(sb_n==0 && b!=0x0f) return;
    sb[sb_n++]=b;
    if(sb_n==25){
        sb_n=0;
        if(sb[24]!=0) return;
        for(i=0;i<6;i++){
            pos=i*11; val=0;
            for(j=0;j<11;j++) val|=((uint32_t)((sb[1+(pos+j)/8]>>((pos+j)%8))&1u))<<j;
            rc.ch[i]=(uint16_t)val;
        }
        rc.tick=ms; rc.valid=(sb[23]&0x0c)==0;
    }
}
ScRc sc_rc_snapshot(void){ ScRc a; unsigned i; for(i=0;i<6;i++) a.ch[i]=rc.ch[i]; a.valid=rc.valid; a.tick=rc.tick; return a; }
/* UART3接收NMEA，只接受校验正确的RMC。ISR把字节放入环形队列，
 * 主循环做浮点解析；不向未知GPS型号发送厂商专用配置命令。 */
static volatile uint8_t rx[512];
static volatile uint16_t head,tail;
static ScGps gps;
static char sentence[128]; static unsigned n;
void sc_gps_byte(uint8_t b){ uint16_t h=(head+1u)%512u; if(h!=tail){ rx[head]=b; head=h; } }
static int hex(char c){ if(c>='0'&&c<='9')return c-'0'; if(c>='A'&&c<='F')return c-'A'+10; if(c>='a'&&c<='f')return c-'a'+10; return -1; }
static double degrees(const char *s){ double x=atof(s); int d=(int)(x/100); return d+(x-100*d)/60; }
static void rmc(char *s,uint32_t now){
    char *a[14],*p,*star; unsigned count=1; uint8_t check=0; int h,l; double lat,lon;
    star=strchr(s,'*'); if(!star||strlen(star)!=3||star-s<6) return;
    h=hex(star[1]); l=hex(star[2]); if(h<0||l<0)return;
    for(p=s+1;p<star;p++) check^=(uint8_t)*p;
    if(check!=(h*16+l)||strncmp(s+3,"RMC,",4)!=0)return;
    *star=0; a[0]=s;
    for(p=s;*p&&count<14;p++) if(*p==','){ *p=0; a[count++]=p+1; }
    if(count<9)return;
    gps.valid=0; gps.tick=now;
    if(strcmp(a[2],"A")||!a[3][0]||!a[5][0])return;
    if(strcmp(a[4],"N")&&strcmp(a[4],"S"))return;
    if(strcmp(a[6],"E")&&strcmp(a[6],"W"))return;
    lat=degrees(a[3]); lon=degrees(a[5]); if(lat<0||lat>90||lon<0||lon>180)return;
    if(a[4][0]=='S')lat=-lat;
    if(a[6][0]=='W')lon=-lon;
    gps.lat=lat;gps.lon=lon;gps.speed=(float)(atof(a[7])*0.514444);gps.course=(float)atof(a[8]);gps.valid=1;
}
void sc_gps_process(uint32_t now){
    unsigned limit=512; uint8_t b;
    while(head!=tail&&limit--){
        b=rx[tail];tail=(tail+1u)%512u;
        if(b=='$'){n=0;sentence[n++]=(char)b;}
        else if(n&&(b=='\r'||b=='\n')){sentence[n]=0;rmc(sentence,now);n=0;}
        else if(n&&n<sizeof(sentence)-1)sentence[n++]=(char)b;
        else n=0;
    }
}
ScGps sc_gps_snapshot(void){return gps;}
