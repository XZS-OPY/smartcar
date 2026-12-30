/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "zf_common_headfile.h"
#include "sc_board.h"
#include <math.h>
#include <string.h>

static volatile uint32_t milliseconds;
static uint32_t ticks_per_us;
static int imu_ok;
static float bias;
#if SC_MOTOR_ENABLE
static volatile uint32_t last_drive;
static volatile int motor_running;
static int reverse_dir;
#endif

void sc_tick_isr(void)
{
    milliseconds++;
#if SC_MOTOR_ENABLE
    /* 主循环卡住时，只要 1 ms 中断仍正常运行就撤掉电机 PWM。 */
    if (motor_running && milliseconds - last_drive >= SC_CONTROL_TIMEOUT_MS) {
        pwm_set_duty(ATOM0_CH2_P21_4, 0);
        motor_running = 0;
    }
#endif
}

uint32_t sc_ms(void)
{
    return milliseconds;
}

void sc_rc_isr(void)
{
    static uint32_t last_ticks, us, remainder;
    uint32_t ticks, delta;
    uint8 byte;
    if (!uart_query_byte(UART_2, &byte)) return;
    ticks = IfxStm_getLower(IfxStm_getAddress((IfxStm_Index)0));
    delta = ticks - last_ticks;
    last_ticks = ticks;
    us += delta / ticks_per_us;
    remainder += delta % ticks_per_us;
    us += remainder / ticks_per_us;
    remainder %= ticks_per_us;
    sc_sbus_byte(byte, us, sc_ms());
}

ScRc sc_board_rc(void)
{
    boolean state = disableInterrupts();
    ScRc rc = sc_rc_snapshot();
    restoreInterrupts(state);
    return rc;
}

void sc_board_init(void)
{
    unsigned i;
    gpio_init(P20_6, GPI, 1, GPI_PULL_UP);
    gpio_init(P20_7, GPI, 1, GPI_PULL_UP);
    gpio_init(P11_2, GPI, 1, GPI_PULL_UP);
    gpio_init(P11_3, GPI, 1, GPI_PULL_UP);
#if SC_MOTOR_ENABLE
    reverse_dir = 0;
    gpio_init(P21_2, GPO, SC_MOTOR_DIR, GPO_PUSH_PULL);
    pwm_init(ATOM0_CH2_P21_4, 20000, 0);
    pwm_init(ATOM1_CH1_P33_9, 50, SC_SERVO_CENTER_US / 2);
#endif
    ticks_per_us = (uint32_t)IfxStm_getFrequency(IfxStm_getAddress((IfxStm_Index)0)) / 1000000u;
    if (!ticks_per_us) ticks_per_us = 1;
    uart_sbus_init(UART_2, 100000, UART2_TX_P10_5, UART2_RX_P10_6);
    pit_ms_init(CCU60_CH0, 1);

    imu_ok = imu660ra_init() == 0;
    if (imu_ok) {
        float sum = 0, peak = 0;
        for (i = 0; i < 200; i++) {
            float z;
            imu660ra_get_gyro();
            z = imu660ra_gyro_transition(imu660ra_gyro_z);
            if (fabsf(z) > peak) peak = fabsf(z);
            sum += z;
            system_delay_ms(5);
        }
        bias = sum / 200.0f;
        if (peak > 10.0f) imu_ok = 0; /* 上电时明显转动：仍允许独立遥控 */
    }
#if SC_SCREEN_114
    ips114_init();
#else
    ips200_init(IPS200_TYPE_SPI);
#endif
}

int sc_board_gyro(float *gyro_dps)
{
    *gyro_dps = 0;
    if (!imu_ok) return 0;
#if !IMU660RA_USE_SOFT_IIC
    /* 使用与库自检相同的 ID 和 SPI 空字节，检测运行中断线。 */
    {
        uint8 data[2];
        IMU660RA_CS(0);
        spi_read_8bit_registers(IMU660RA_SPI, IMU660RA_CHIP_ID | IMU660RA_SPI_R, data, 2);
        IMU660RA_CS(1);
        if (data[1] != 0x24) {
            imu_ok = 0;
            return 0;
        }
    }
#endif
    imu660ra_get_gyro();
    *gyro_dps = SC_GYRO_SIGN * (imu660ra_gyro_transition(imu660ra_gyro_z) - bias);
    return 1;
}

void sc_board_drive(float steer, float throttle, int arm)
{
#if SC_MOTOR_ENABLE
    int reverse = throttle < 0;
    uint32 limit = reverse ? SC_REVERSE_DUTY : SC_MAX_DUTY;
    uint32 duty = arm ? (uint32)(sc_clamp(fabsf(throttle), 0, 1) * limit) : 0;
    int us = SC_SERVO_CENTER_US;
    if (arm) us += (int)(SC_STEER_SIGN * sc_clamp(steer, -1, 1) * SC_SERVO_RANGE_US);
    us = (int)sc_clamp((float)us,
                       SC_SERVO_MIN_US,
                       SC_SERVO_MAX_US);
    /* 控制层已完成换向等待。零油门、失联和 K4 停机都保持原 DIR。 */
    if (duty && reverse != reverse_dir) {
        if (motor_running) duty = 0;
        else {
            gpio_set_level(P21_2, reverse ? !SC_MOTOR_DIR : SC_MOTOR_DIR);
            reverse_dir = reverse;
        }
    }
    last_drive = milliseconds;
    motor_running = duty != 0;
    pwm_set_duty(ATOM0_CH2_P21_4, duty);
    pwm_set_duty(ATOM1_CH1_P33_9, (uint32)(us / 2));
#else
    (void)steer;
    (void)throttle;
    (void)arm;
#endif
}

unsigned sc_board_buttons(void)
{
    return (!gpio_get_level(P20_6) ? 1u : 0u) | (!gpio_get_level(P20_7) ? 2u : 0u) |
           (!gpio_get_level(P11_2) ? 4u : 0u) | (!gpio_get_level(P11_3) ? 8u : 0u);
}

void sc_display_line(unsigned row, const char *text)
{
    char buf[31];
    unsigned i, width;
#if SC_SCREEN_114
    if ((row + 1) * 16 > ips114_height_max) return;
    width = ips114_width_max / 8;
#else
    if ((row + 1) * 16 > ips200_height_max) return;
    width = ips200_width_max / 8;
#endif
    if (width > sizeof(buf) - 1) width = sizeof(buf) - 1;
    for (i = 0; i < width; i++) buf[i] = *text ? *text++ : ' ';
    buf[width] = 0;
#if SC_SCREEN_114
    ips114_show_string(0, (uint16)(row * 16), buf);
#else
    ips200_show_string(0, (uint16)(row * 16), buf);
#endif
}

#if SC_FLASH_ENABLE
#define WORDS (sizeof(ScRoute) / sizeof(uint32))
typedef char fits_page[(sizeof(ScRoute) % sizeof(uint32) == 0 && WORDS <= EEPROM_PAGE_LENGTH) ? 1 : -1];
static union { ScRoute route; uint32 words[WORDS]; } slot;
static const unsigned pages[2] = {SC_ROUTE_SLOT_A, SC_ROUTE_SLOT_B};
static int active_slot = -1;
static uint32_t sequence;

/* 逐飞驱动每个 8 字节物理页只用前 4 字节。拒绝覆盖其他格式或占用保留区的数据。 */
static int writable(unsigned page)
{
    const volatile uint32 *data = (const volatile uint32 *)IfxFlash_dFlashTableEepLog[page].start;
    unsigned i;
    int empty = 1;
    for (i = 0; i < EEPROM_PAGE_SIZE / sizeof(uint32); i++) {
        if (!data[i]) continue;
        if (i % 2 || i >= WORDS * 2) return 0;
        empty = 0;
    }
    if (empty) return 1;
    flash_read_page(0, page, slot.words, WORDS);
    return sc_route_valid(&slot.route);
}
#endif

int sc_store_load(ScRoute *r)
{
#if SC_FLASH_ENABLE
    int i;
    active_slot = -1;
    sequence = 0;
    for (i = 0; i < 2; i++) {
        flash_read_page(0, pages[i], slot.words, WORDS);
        if (sc_route_valid(&slot.route) &&
            (active_slot < 0 || (int32_t)(slot.route.sequence - sequence) > 0)) {
            *r = slot.route;
            sequence = r->sequence;
            active_slot = i;
        }
    }
    return active_slot >= 0;
#else
    (void)r;
    return 0;
#endif
}

int sc_store_save(ScRoute *r)
{
#if SC_FLASH_ENABLE
    int next = active_slot == 0 ? 1 : 0;
    unsigned page = pages[next];
    if (!sc_route_usable(r) || !writable(page)) return 0;
    slot.route = *r;
    sc_route_seal(&slot.route, sequence + 1u);
    flash_write_page(0, page, slot.words, WORDS);
    flash_read_page(0, page, slot.words, WORDS);
    if (!sc_route_valid(&slot.route) || slot.route.sequence != sequence + 1u) return 0;
    *r = slot.route;
    sequence = r->sequence;
    active_slot = next;
    return 1;
#else
    (void)r;
    return 0;
#endif
}
