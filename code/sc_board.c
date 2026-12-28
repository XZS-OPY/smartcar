/* SPDX-License-Identifier: GPL-3.0-or-later */
/* 本文件集中处理TC264 V2.6板级引脚和逐飞库接口。 */
#include "zf_common_headfile.h"
#include "sc_board.h"
#include <math.h>
#include <string.h>
static volatile uint32_t milliseconds;
static float bias;
static int imu_ok;
static uint32_t rc_stm_hz;
static ScRoute slot;
static int active_slot=-1;
static uint32_t sequence;
void sc_tick_isr(void){ milliseconds++; }
uint32_t sc_ms(void){ return milliseconds; }
void sc_rc_isr(void){
    uint8 b=uart_read_byte(UART_2);
    uint32_t ticks=IfxStm_getLower(IfxStm_getAddress((IfxStm_Index)0));
    uint32_t hz=rc_stm_hz;
    static uint32_t last,us,rem; uint32_t delta=ticks-last; last=ticks;
    if(hz>=1000000u){ uint32_t div=hz/1000000u; us+=delta/div; rem+=delta%div; us+=rem/div; rem%=div; }
    sc_sbus_byte(b,us,sc_ms());
}
void sc_gps_isr(void){ sc_gps_byte(uart_read_byte(UART_3)); }
ScRc sc_board_rc(void){
    boolean state=disableInterrupts(); ScRc r=sc_rc_snapshot(); restoreInterrupts(state); return r;
}
void sc_board_init(void){
    unsigned i;
    /* P11编码器和P5驱动接口的具体线序尚未确认。默认仅监测，不初始化电机。 */
    gpio_init(P20_6,GPI,1,GPI_PULL_UP); gpio_init(P20_7,GPI,1,GPI_PULL_UP);
    gpio_init(P11_2,GPI,1,GPI_PULL_UP); gpio_init(P11_3,GPI,1,GPI_PULL_UP);
#if SC_MOTOR_ENABLE
    gpio_init(P21_2,GPO,0,GPO_PUSH_PULL);
    pwm_init(ATOM0_CH2_P21_4,20000,0);
    pwm_init(ATOM1_CH1_P33_9,50,SC_SERVO_CENTER_US/2);
#endif
#if SC_ENCODER_ENABLE
    encoder_quad_init(TIM2_ENCODER,TIM2_ENCODER_CH1_P33_7,TIM2_ENCODER_CH2_P33_6);
    encoder_clear_count(TIM2_ENCODER);
#endif
    imu_ok=imu660ra_init()==0;
    if(imu_ok){
        /* 静止校准陀螺仪Z轴零偏，约1秒。车体必须保持静止。 */
        for(i=0;i<200;i++){ imu660ra_get_gyro(); bias+=imu660ra_gyro_transition(imu660ra_gyro_z); system_delay_ms(5); }
        bias/=200.0f;
    }
#if SC_SCREEN_114
    ips114_init();
#else
    ips200_init(IPS200_TYPE_SPI);
#endif
    uart_init(UART_3,SC_GPS_BAUD,UART3_TX_P15_6,UART3_RX_P15_7);
#if !SC_COMPETITION
    /* 逐飞原库明确SBUS接收：接收机TX→UART2 RX P10.6。P10.5无需外接。 */
    rc_stm_hz=IfxStm_getFrequency(IfxStm_getAddress((IfxStm_Index)0));
    uart_sbus_init(UART_2,100000,UART2_TX_P10_5,UART2_RX_P10_6);
#endif
    pit_ms_init(CCU60_CH0,1);
}
int sc_board_ready(void){ return imu_ok && SC_ENCODER_ENABLE && SC_ENCODER_M_PER_COUNT>0; }
int sc_board_sensor(float *gyro,float *ds){
    *gyro=0;*ds=0;
    if(!imu_ok)return 0;
    imu660ra_get_gyro();
    *gyro=SC_GYRO_SIGN*(imu660ra_gyro_transition(imu660ra_gyro_z)-bias);
#if SC_ENCODER_ENABLE
    *ds=SC_ENCODER_SIGN*SC_ENCODER_M_PER_COUNT*encoder_get_count(TIM2_ENCODER);
    encoder_clear_count(TIM2_ENCODER);
#endif
    return 1;
}
void sc_board_drive(float steer,float throttle,int arm,int center){
#if SC_MOTOR_ENABLE
    uint32_t duty; int us;
    /* 单有刷电机默认仅前进（禁止未校准倒车），掉线不保留旧油门值。 */
    duty=arm?(uint32_t)(sc_clamp(throttle,0,1)*SC_MAX_DUTY):0;
    us=center+(int)(SC_STEER_SIGN*sc_clamp(arm?steer:0,-1,1)*SC_SERVO_RANGE_US);
    us=(int)sc_clamp((float)us,1100,1900);
    pwm_set_duty(ATOM0_CH2_P21_4,duty);
    pwm_set_duty(ATOM1_CH1_P33_9,(uint32_t)(us/2));
#else
    (void)steer;(void)throttle;(void)arm;(void)center;
#endif
}
unsigned sc_board_buttons(void){
    return (!gpio_get_level(P20_6)?1:0)|(!gpio_get_level(P20_7)?2:0)|
           (!gpio_get_level(P11_2)?4:0)|(!gpio_get_level(P11_3)?8:0);
}
#if SC_SCREEN_114
#define LCD_CLEAR ips114_clear
#define LCD_TEXT ips114_show_string
#define LCD_POINT ips114_draw_point
#define LCD_W ips114_width_max
#define LCD_H ips114_height_max
#else
#define LCD_CLEAR ips200_clear
#define LCD_TEXT ips200_show_string
#define LCD_POINT ips200_draw_point
#define LCD_W ips200_width_max
#define LCD_H ips200_height_max
#endif
void sc_display_clear(void){ LCD_CLEAR(); }
void sc_display_text(unsigned x,unsigned y,const char *str){ if(y+16<=LCD_H&&x<LCD_W)LCD_TEXT((uint16)x,(uint16)y,str); }
void sc_display_point(unsigned x,unsigned y,int selected){
    if(x>1&&x+1<LCD_W&&y>1&&y+1<LCD_H){ LCD_POINT(x,y,selected?RGB565_RED:RGB565_BLUE); LCD_POINT(x+1,y,selected?RGB565_RED:RGB565_BLUE); }
}
unsigned sc_display_width(void){return LCD_W;}
unsigned sc_display_height(void){return LCD_H;}
#define WORDS ((sizeof(ScRoute)+3u)/4u)
typedef char fits_flash[(WORDS<=EEPROM_PAGE_LENGTH)?1:-1];
/* 两页轮换，先写非当前页、读回CRC与序列号；旧页在掉电时仍可用。 */
int sc_store_load(ScRoute *r){
    int i,found=0; unsigned pages[2]={SC_ROUTE_SLOT_A,SC_ROUTE_SLOT_B};
    for(i=0;i<2;i++){
        flash_read_page(0,pages[i],(uint32*)&slot,WORDS);
        if(sc_route_valid(&slot)&&(!found||(int32_t)(slot.sequence-sequence)>0)){
            *r=slot;sequence=slot.sequence;active_slot=i;found=1;
        }
    }
    return found;
}
int sc_store_save(ScRoute *r){
#if SC_FLASH_ENABLE
    unsigned page; int next=active_slot==0?1:0;
    if(r->count&&!sc_route_usable(r))return 0;
    page=next?SC_ROUTE_SLOT_B:SC_ROUTE_SLOT_A;
    sc_route_seal(r,sequence+1u);
    flash_write_page(0,page,(const uint32*)r,WORDS);
    flash_read_page(0,page,(uint32*)&slot,WORDS);
    if(!sc_route_valid(&slot)||slot.sequence!=r->sequence)return 0;
    sequence=slot.sequence;active_slot=next;return 1;
#else
    (void)r;return 0;
#endif
}
