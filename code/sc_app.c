/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "sc_app.h"
#include "sc_board.h"
#include "sc_control.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef enum { LOCKED, MANUAL, RECORD, REPLAY } Mode;
enum { K1 = 1, K2 = 2, K3 = 4, K4 = 8 };
enum { RC_RECORD = 1, RC_MARK = 2, RC_UNDO = 4, RC_SAVE = 8 };

static struct {
    Mode mode;
    const char *status;
    ScRoute route, draft;
    ScFollower follow;
    ScOutput drive;
    ScRc rc;
    float yaw;
    int imu, fresh, neutral, holding, wait_center;
    uint32_t step, start, since_input, hold_start, button_since, ui;
    unsigned raw_keys, keys, aux_ready, aux_high, row;
} app;

static void zero_output(void)
{
    sc_drive_stop(&app.drive, app.step);
    sc_board_drive(0, 0, 0);
}

static void lock(const char *why, uint32_t now)
{
    app.mode = LOCKED;
    app.status = why;
    app.holding = app.neutral = app.wait_center = 0;
    app.since_input = now;
    app.aux_ready = app.aux_high = 0;
    zero_output();
}

/* 每次按下只产生一个事件。K4 在控制周期直接按电平检查，优先于其他操作。 */
static unsigned buttons(unsigned raw, uint32_t now)
{
    unsigned event = 0;
    if (raw != app.raw_keys) {
        app.raw_keys = raw;
        app.button_since = now;
    }
    if (now - app.button_since >= 25u) {
        event = raw & ~app.keys;
        app.keys = raw;
    }
    return event;
}

/* 必须在解锁后先见低位，再连续两帧高位才触发。长按、上电高位、断线重连不触发。 */
static unsigned aux_events(void)
{
    static const unsigned channels[] = {
        SC_RC_RECORD_CH, SC_RC_MARK_CH, SC_RC_UNDO_CH, SC_RC_SAVE_CH
    };
    unsigned i, event = 0;
    for (i = 0; i < 4; i++) {
        unsigned mask = 1u << i, ch = channels[i];
        uint16_t v;
        if (ch < 3 || ch > 6) continue;
        v = app.rc.ch[ch - 1];
        if (v <= SC_RC_SWITCH_LOW) app.aux_ready |= mask;
        if (v < SC_RC_SWITCH_HIGH) app.aux_high &= ~mask;
        else if (app.aux_ready & mask) {
            if (app.aux_high & mask) {
                event |= mask;
                app.aux_ready &= ~mask;
            }
            app.aux_high |= mask;
        }
    }
    return event;
}

static void begin_record(uint32_t now)
{
    if (!app.imu) { app.status = "NO IMU"; return; }
    if (!app.neutral) { app.status = "CENTER RC"; return; }
    sc_route_reset(&app.draft);
    sc_route_add(&app.draft, 0, 0, 0, 0, 0);
    app.start = now;
    app.yaw = 0;
    app.mode = RECORD;
    app.status = "RECORDING";
}

static void end_record(uint32_t now, const char *why)
{
    /* 最后一个点始终是零油门。无效或取消的录制不覆盖上一次完整路线。 */
    ScRoute *r = &app.draft;
    zero_output();
    if (sc_route_add(r, now - app.start, app.yaw, 0, 0, 0) && sc_route_usable(r)) {
        app.route = *r;
        app.status = why;
    } else app.status = "EMPTY / OLD KEPT";
    app.mode = MANUAL;
    app.wait_center = 1;
}

static void record_step(uint32_t now, unsigned key, unsigned aux)
{
    ScRoute *r = &app.draft;
    const ScPoint *last = &r->p[r->count - 1];
    uint32_t ms = now - app.start;
    int mark = (key & K2) || (aux & RC_MARK);
    /* 正反转之间的零油门也要立即采样，保留实际停顿。 */
    int changed = (sc_point_throttle(r, last) == 0) != (app.drive.throttle == 0);
    if ((key & K1) || (aux & RC_RECORD)) {
        end_record(now, "REC OK IN RAM");
        return;
    }
    if (r->count >= SC_ROUTE_MAX - 1 || ms >= 65535u - SC_CONTROL_TIMEOUT_MS) {
        end_record(now, "FULL / IN RAM");
        return;
    }
    if (aux & RC_UNDO) {
        app.status = sc_route_unmark(r) ? "MARK UNDONE" : "NO MARK";
        mark = 0;
    }
    if (mark || changed || ms - last->ms >= SC_SAMPLE_MS) {
        sc_route_add(r, ms, app.yaw, app.drive.steer, app.drive.throttle, mark);
        if (mark) app.status = "MARK ADDED";
    }
}

static void begin_replay(uint32_t now)
{
    if (!app.imu) { app.status = "NO IMU"; return; }
    if (!sc_route_usable(&app.route)) { app.status = "NO ROUTE"; return; }
    app.mode = REPLAY;
    app.status = "REPLAY";
    app.yaw = 0;
    app.start = now;
    sc_follow_begin(&app.follow);
    zero_output();
}

static void manual_keys(uint32_t now, unsigned key, unsigned aux)
{
    if ((key & K1) || (aux & RC_RECORD)) {
        app.holding = 0;
        begin_record(now);
    } else if ((key & K2) || (aux & RC_SAVE)) {
        app.holding = 0;
        if (!app.neutral) { app.status = "CENTER RC"; return; }
        if (!sc_route_usable(&app.route)) { app.status = "NO ROUTE"; return; }
        zero_output();
        app.status = sc_store_save(&app.route) ? "SAVED" : "RAM / SAVE FAIL";
        /* 写 Flash 期间禁止驱动。只接受写完后新收到的中位信号。 */
        app.step = app.since_input = sc_ms();
        app.neutral = 0;
        app.wait_center = 1;
        app.aux_ready = app.aux_high = 0;
    } else if (key & K3) {
        app.holding = app.neutral;
        app.hold_start = now;
        app.status = app.holding ? "HOLD K3 TO RUN" : "CENTER RC";
    } else if (app.holding) {
        if (!(app.raw_keys & K3) || !app.neutral) {
            app.holding = 0;
            app.status = "RC READY";
        } else if (now - app.hold_start >= SC_REPLAY_HOLD_MS) {
            app.holding = 0;
            begin_replay(now);
        }
    }
}

static void control(uint32_t now, uint32_t dt, unsigned raw)
{
    unsigned key = buttons(raw, now), aux = 0;
    ScDrive input, demand;
    uint32_t previous_tick = app.rc.tick, previous_faults = app.rc.faults;
    int was_fresh = app.fresh;
    float gyro;
    int centered;

    app.rc = sc_board_rc();
    /* 快照可能恰好跨越一次 1 ms 中断，须用取完快照后的时钟判断帧龄。 */
    app.fresh = app.rc.valid && app.rc.faults == previous_faults &&
                sc_ms() - app.rc.tick < SC_RC_TIMEOUT_MS;
    if ((raw & K4) || (app.keys & K4)) { lock("STOP / K3 ARM", now); return; }
    if (dt >= SC_CONTROL_TIMEOUT_MS) { lock("TIME FAULT", now); return; }
    if (!app.fresh) { lock("RC LOST", now); return; }
    if (!was_fresh) app.status = app.route.count ? "ROUTE READY" : "K3 ARM";

    input = sc_rc_input(&app.rc);
    centered = input.steer == 0 && input.throttle == 0;
    if (!centered) app.since_input = now;
    app.neutral = centered && now - app.since_input >= SC_NEUTRAL_MS;
    app.imu = sc_board_gyro(&gyro) && fabsf(gyro) <= 2000.0f;
    if (app.imu) app.yaw = sc_wrap_deg(app.yaw + gyro * (dt * 0.001f));

    if (app.mode == LOCKED) {
        if (!SC_MOTOR_ENABLE) app.status = "DRIVE DISABLED";
        else if (key & K3) {
            if (!app.neutral) app.status = "CENTER RC";
            else {
                app.mode = MANUAL;
                app.wait_center = 0;
                app.status = "RC READY";
            }
        }
        return; /* 解锁这一次 K3 不用于回放 */
    }

    if (app.rc.tick != previous_tick) aux = aux_events();
    if (app.wait_center) {
        if (!app.neutral) return;
        app.wait_center = 0;
    }

    demand = input;
    if (app.mode == REPLAY) {
        /* 遥控优先，切回后不会因为松开摇杆而恢复自动。 */
        if (!centered || (aux & RC_RECORD) || (key & K1)) {
            app.mode = MANUAL;
            app.status = "RC TAKEOVER";
            zero_output();
        } else {
            int result;
            if (!app.imu) { lock("IMU FAULT", now); return; }
            result = sc_follow_step(&app.follow, &app.route, now - app.start, app.yaw, &demand);
            if (result < 0) { lock("YAW FAULT", now); return; }
            if (!result) {
                app.mode = MANUAL;
                app.status = "FINISH";
                zero_output();
                return;
            }
        }
    } else if (app.mode == RECORD) {
        if (!app.imu) {
            app.mode = MANUAL;
            app.status = "IMU / OLD KEPT";
        }
    } else {
        manual_keys(now, key, aux);
        if (app.wait_center || app.mode == REPLAY) return;
    }

    sc_drive_step(&app.drive, demand, now, dt);
    if (app.mode == RECORD && now != app.start) {
        record_step(now, key, aux);
        if (app.mode != RECORD) return;
    }
    if (sc_ms() - now >= SC_CONTROL_TIMEOUT_MS) { lock("TIME FAULT", now); return; }
    sc_board_drive(app.drive.steer, app.drive.throttle, 1);
}

/* 每次只刷新一行，避免整屏传输阻塞遥控和陀螺仪采样。 */
static void display(uint32_t now)
{
    static const char *names[] = {"LOCKED", "MANUAL", "RECORD", "REPLAY"};
    const ScRoute *r = app.mode == RECORD ? &app.draft : &app.route;
    unsigned ms = app.mode == RECORD || app.mode == REPLAY ? now - app.start :
                  (r->count ? r->p[r->count - 1].ms : 0);
    char s[48];
    unsigned row = app.row;
    switch (row) {
    case 0:
        sprintf(s, "%s RC:%s %s", names[app.mode], app.fresh ? "OK" : "--",
                app.drive.throttle > 0 ? "FWD" : (app.drive.throttle < 0 ? "REV" : "---"));
        break;
    case 1: sprintf(s, "%s", app.status); break;
    case 2: sprintf(s, "IMU:%s Yaw%+d", app.imu ? "OK" : "--", (int)app.yaw); break;
    case 3: sprintf(s, "1:%u 2:%u", (unsigned)app.rc.ch[0], (unsigned)app.rc.ch[1]); break;
    case 4: sprintf(s, "3:%u 4:%u", (unsigned)app.rc.ch[2], (unsigned)app.rc.ch[3]); break;
    case 5: sprintf(s, "5:%u 6:%u", (unsigned)app.rc.ch[4], (unsigned)app.rc.ch[5]); break;
    case 6: sprintf(s, "P%u M%u %u.%02us", app.mode == REPLAY ? app.follow.index + 1 : (unsigned)r->count,
                    app.mode == REPLAY ? app.follow.marks : (unsigned)r->marks, ms / 1000, ms / 10 % 100); break;
    case 7:
        if (app.mode == LOCKED) sprintf(s, "%s", app.neutral ? "K3 ARM" : "CENTER RC");
        else if (app.mode == RECORD) sprintf(s, "K1 END  K2 MARK");
        else if (app.mode == REPLAY) sprintf(s, "Yaw err %+d", (int)app.follow.error_deg);
        else sprintf(s, "%s", app.wait_center ? "CENTER RC" : "K1 REC K2 SAVE");
        break;
    default: sprintf(s, "%s", app.mode == MANUAL ? "Hold K3 RUN K4 STOP" : "K4 STOP"); break;
    }
    sc_display_line(row, s);
    app.row = (row + 1) % 9;
}

void sc_app_init(void)
{
    float gyro;
    memset(&app, 0, sizeof(app));
    sc_board_init();
    app.imu = sc_board_gyro(&gyro);
    sc_route_reset(&app.route);
    app.status = sc_store_load(&app.route) ? "ROUTE LOADED" : "K3 ARM";
    app.raw_keys = app.keys = sc_board_buttons();
    app.step = app.ui = app.since_input = sc_ms();
    zero_output();
}

void sc_app_task(void)
{
    uint32_t now = sc_ms(), dt = now - app.step;
    if (dt >= SC_CONTROL_MS) {
        app.step = now;
        control(now, dt, sc_board_buttons());
    }
    if (now - app.ui >= 20u) {
        app.ui = now;
        display(now);
    }
}
