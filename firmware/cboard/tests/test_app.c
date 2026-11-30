/* Exercise the shipping foreground loop through serial bytes and physical KEY levels. */
#include "rescue/app.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t ms, errors, random_word, expiry;
static uint16_t raw_left, raw_right, output_guide_us;
static int16_t actual_left, actual_right;
static bool key, gyro_good, bridge_fault, home_switch, servo_tx_ok;
static uint8_t incoming[RL_WIRE_MAX];
static size_t rxlen, index_rx;
static rl_frame_t last_reply, last_status;
static rescue_app_t app;
static const app_config_t profile = {
    .board = {.driver = BOARD_TB6612},
    .mode = PROFILE_RAISED,
    .allow_motion = true,
    .drive = {{188.5f, 188.5f}, {56000, 56000}, 0.45f, 1.5f, 1, 350, 100, 100, 0}};

bool board_init(board_config_t config)
{
    (void)config;
    return true;
}
uint32_t board_millis(void)
{
    return ms;
}
uint32_t board_reset_flags(void)
{
    return 0x1234;
}
bool board_random_u32(uint32_t *word)
{
    *word = ++random_word;
    return true;
}
bool board_key_pressed(void)
{
    return key;
}
void board_led(bool red, bool green, bool blue)
{
    (void)red;
    (void)green;
    (void)blue;
}
void board_buzzer(bool on)
{
    (void)on;
}
void board_watchdog_feed(void) {}
void board_drive_off(void)
{
    actual_left = actual_right = 0;
}
bool board_drive_until(int16_t l, int16_t r, uint32_t until)
{
    actual_left = l;
    actual_right = r;
    expiry = until;
    return !key && !bridge_fault;
}
bool board_drive_tripped(void)
{
    return false;
}
bool board_drive_clear_trip(void)
{
    return !key && !bridge_fault;
}
uint8_t board_bridge_faults(void)
{
    return bridge_fault;
}
void board_encoder_raw(uint16_t *l, uint16_t *r)
{
    *l = raw_left;
    *r = raw_right;
}
board_imu_t board_imu_read(void)
{
    return (board_imu_t){.accel_m_s2 = {0, 0, 9.81f}, .gyro_valid = gyro_good, .accel_valid = true};
}
board_aux_t board_aux_read(void)
{
    return (board_aux_t){0};
}
bool board_battery_raw(uint16_t *counts)
{
    *counts = 1650;
    return true;
}
int board_link_read(void)
{
    return index_rx < rxlen ? incoming[index_rx++] : -1;
}
bool board_link_write(const uint8_t *p, size_t n)
{
    rl_parser_t parser = {0};
    rl_frame_t f;
    for (size_t i = 0; i < n; i++)
        if (rl_feed(&parser, p[i], &f) == RL_FRAME) {
            if (f.type == RL_STATUS)
                last_status = f;
            else
                last_reply = f;
        }
    return true;
}
uint32_t board_link_errors(void)
{
    return errors;
}
bool board_servo_write(const uint8_t *p, size_t n)
{
    (void)p;
    (void)n;
    return servo_tx_ok;
}
uint32_t board_servo_errors(void)
{
    return 0;
}
int board_servo_read(void)
{
    return -1;
}
bool board_home_active(void)
{
    return home_switch;
}
bool board_i2c_write(uint8_t a, const uint8_t *p, size_t n)
{
    (void)a;
    (void)p;
    (void)n;
    return false;
}
bool board_i2c_read_reg(uint8_t a, uint8_t reg, uint8_t *p, size_t n)
{
    (void)a;
    (void)reg;
    (void)p;
    (void)n;
    return false;
}

void board_guide_off(void)
{
    output_guide_us = 0;
}
bool board_guide_until(uint16_t pulse_us, uint32_t deadline_ms)
{
    assert(app.cfg->board.guide_pwm && !key && !actual_left && !actual_right && ms != deadline_ms);
    output_guide_us = pulse_us;
    return true;
}

static void tick(unsigned duration)
{
    for (unsigned i = 0; i < duration; ++i) {
        ++ms;
        app_poll(&app);
    }
}
static void inject(rl_frame_t f)
{
    memset(&last_reply, 0, sizeof last_reply);
    index_rx = 0;
    rxlen = rl_encode(&f, incoming, sizeof incoming);
    assert(rxlen);
    app_poll(&app);
    assert(index_rx == rxlen);
}
static void hello(uint32_t nonce)
{
    rl_frame_t f = {.type = RL_HELLO, .seq = 7, .len = 4};
    rl_put_u32(f.payload, nonce);
    inject(f);
}
static void wheels(uint16_t seq, uint32_t until, int16_t left, int16_t right)
{
    rl_frame_t f = {
        .type = RL_WHEELS, .seq = seq, .session = app.session, .len = 4, .deadline_ms = until};
    rl_put_i16(f.payload, left);
    rl_put_i16(f.payload + 2, right);
    inject(f);
    assert(last_reply.type == RL_ACK);
}
static void click(void)
{
    key = true;
    tick(40);
    key = false;
    tick(28);
}
static void init(const app_config_t *cfg)
{
    key = false;
    gyro_good = true;
    bridge_fault = false;
    servo_tx_ok = false;
    home_switch = false;
    errors = 0;
    rxlen = index_rx = 0;
    ms = UINT32_MAX - 700;
    output_guide_us = 0;
    app_init(&app, cfg);
}
static void start(void)
{
    init(&profile);
    hello(1);
    assert(last_reply.type == RL_WELCOME);
    tick(1050);
    assert(app.state == MATCH_READY);
    click();
    assert(app.state == MATCH_RUNNING);
}

static void query(uint8_t kind, uint8_t reply, uint16_t seq)
{
    inject((rl_frame_t){.type = kind, .session = app.session, .seq = seq});
    assert(last_reply.type == reply && last_reply.seq == seq && last_reply.session == app.session);
}

static uint16_t feedback(void)
{
    query(RL_FEEDBACK_QUERY, RL_FEEDBACK, 404);
    assert(last_reply.len == RL_FEEDBACK_BYTES && rl_get_u32(last_reply.payload) == ms);
    return rl_get_u16(last_reply.payload + 16);
}

static void push(uint16_t seq, uint8_t op, uint16_t position)
{
    rl_frame_t f = {.type = RL_PUSH,
                    .session = app.session,
                    .seq = seq,
                    .len = 3,
                    .deadline_ms = ms + 100,
                    .payload = {op}};
    rl_put_u16(f.payload + 1, position);
    inject(f);
    assert(last_reply.type == RL_ACK && last_reply.payload[0] == RL_PUSH &&
           last_reply.payload[1] == RL_OK);
}

static void test_camera_extension(void)
{
    init(&profile);
    hello(31);
    assert(rl_get_u32(last_reply.payload + 4) & RL_CAP_CONTROL_FEEDBACK);
    query(RL_PROFILE_QUERY, RL_PROFILE, 403);
    const uint8_t *p = last_reply.payload;
    assert(last_reply.len == RL_PROFILE_BYTES && rl_get_u16(p) == 100 && rl_get_u16(p + 2) == 100);
    assert(rl_get_u32(p + 4) == 350000 && rl_get_u32(p + 8) == 188500 &&
           rl_get_u32(p + 20) == 56000 && rl_get_u32(p + 32) == 180000 &&
           rl_get_u16(p + 36) == 10 && rl_get_u16(p + 38) == 40 && p[40] == RL_P_VALID);
    assert(feedback() == 0);
    /* Broadcast and solicited transmissions can legitimately use the same sequence, even in
     * the very same foreground iteration. Only the distinct reply type resolves the request. */
    app.telemetry_seq = 404;
    app.last_status = ms - 40;
    query(RL_STATUS_QUERY, RL_STATUS_REPLY, 404);
    assert(last_status.type == RL_STATUS && last_status.seq == 404 && last_status.len == 53 &&
           last_reply.len == 53 && memcmp(last_reply.payload, last_status.payload, 53) == 0);
    inject((rl_frame_t){.type = RL_STATE_QUERY, .session = app.session, .seq = 410});
    assert(last_status.type == RL_STATUS && last_status.seq == 410); /* Original v1 wire shape. */
    inject((rl_frame_t){.type = RL_PROFILE_QUERY, .seq = 403, .session = app.session + 1});
    assert(last_reply.type == RL_ACK && last_reply.payload[1] == RL_SESSION);
    inject((rl_frame_t){
        .type = RL_FEEDBACK_QUERY, .seq = 403, .session = app.session, .deadline_ms = 1});
    assert(last_reply.type == RL_ACK && last_reply.payload[1] == RL_RANGE);

    start();
    assert((feedback() & (RL_F_WHEEL_LEASE | RL_F_CAN_DRIVE | RL_F_LAST_ACTION | RL_F_STOWED)) ==
           (RL_F_WHEEL_LEASE | RL_F_CAN_DRIVE));
    wheels(65535, ms + 95, -30, 20);
    raw_left += 70;
    raw_right += 90;
    tick(12);
    const uint16_t flags = feedback();
    assert((flags & (RL_F_ENCODERS | RL_F_GYRO | RL_F_ACCEL | RL_F_LAST_ACTION)) ==
           (RL_F_ENCODERS | RL_F_GYRO | RL_F_ACCEL | RL_F_LAST_ACTION));
    assert(rl_get_u32(p + 4) == app.drive.last_ms && rl_get_u32(p + 8) == app.gyro_ms);
    assert(rl_get_u16(p + 18) == 65535 && p[20] == RL_WHEELS && rl_get_i16(p + 21) == -30 &&
           rl_get_i16(p + 23) == 20 && rl_get_u16(p + 30) == 83 && rl_get_i32(p + 34) == -70 &&
           rl_get_i32(p + 38) == 90);
    wheels(0, ms + 80, 120, 0); /* Rejected action must not overwrite accepted history. */
    assert(last_reply.payload[1] == RL_RANGE);
    feedback();
    assert(rl_get_u16(p + 18) == 65535);
    inject((rl_frame_t){.type = RL_STOP});
    assert((feedback() & (RL_F_LAST_ACTION | RL_F_WHEEL_LEASE | RL_F_CAN_DRIVE)) ==
           RL_F_LAST_ACTION);
    assert(!rl_get_u16(p + 30) && !rl_get_i16(p + 21));
    hello(32);
    assert(!(feedback() & RL_F_LAST_ACTION));

    /* Exercise the production PUSH request with a feedback fixture. No device transaction
     * is substituted for a target in the foreground interlock; HOLD represents a servo sample. */
    start();
    app_config_t cfg = profile;
    cfg.devices.servo_enabled = cfg.board.servo_present = true;
    cfg.devices.home_ticks = 1000;
    cfg.devices.end_ticks = 600;
    cfg.devices.tolerance_ticks = 5;
    cfg.devices.travel_timeout_ms = 900;
    app.cfg = &cfg;
    devices_t *d = &app.devices;
    d->config = cfg.devices;
    d->mode_ok = d->home_raw = d->home_stable = home_switch = servo_tx_ok = true;
    d->feedback.valid = d->torque_off_confirmed = true;
    d->feedback.position_ticks = 1000;
    d->feedback.status_ms = d->torque_checked_ms = ms;
    d->state = DEV_IDLE;
    query(RL_PROFILE_QUERY, RL_PROFILE, 407);
    assert((p[40] & RL_P_STROKE) && rl_get_u16(p + 26) == 600);
    assert(feedback() & RL_F_STOWED);
    push(24, RL_HOME, 0);
    assert((feedback() & (RL_F_PUSH_LEASE | RL_F_AT_TARGET | RL_F_CAN_DRIVE)) == RL_F_PUSH_LEASE);
    assert(p[25] == RL_HOME && rl_get_u16(p + 28) == 24 && rl_get_u16(p + 32) == 100);
    d->homed = true;
    d->state = DEV_HOLD;
    assert(feedback() & RL_F_AT_TARGET);
    push(25, RL_POSITION, 500);
    assert(!(feedback() & RL_F_AT_TARGET)); /* HOME's previous HOLD cannot complete this target. */
    push(26, RL_POSITION, 500);
    wheels(27, ms + 80, 0, 0);
    d->feedback.position_ticks = 800;
    d->state = DEV_HOLD;
    assert(feedback() & RL_F_AT_TARGET);
    assert(p[25] == RL_POSITION && rl_get_u16(p + 26) == 500 && rl_get_u16(p + 28) == 25 &&
           rl_get_u16(p + 18) == 27 && p[20] == RL_WHEELS && rl_get_u16(p + 58) == 800);
    d->feedback.position_ticks = 700;
    assert(
        !(feedback() & RL_F_AT_TARGET)); /* Fresh reading left tolerance despite historical HOLD. */
    push(28, RL_RELEASE, 0);
    assert(!(feedback() & (RL_F_PUSH_LEASE | RL_F_AT_TARGET | RL_F_STOWED)));
    assert(!rl_get_u16(p + 28) && !rl_get_u16(p + 32));
}

/* The Python contract test decodes the actual application's wire output. This catches field
 * ordering or width changes even if both codecs still accept frames of the same byte count. */
static void write_reply(void)
{
    uint8_t wire[RL_WIRE_MAX];
    size_t n = rl_encode(&last_reply, wire, sizeof wire);
    assert(n && fwrite(wire, 1, n, stdout) == n);
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--camera-fixture") == 0) {
        start();
        query(RL_PROFILE_QUERY, RL_PROFILE, 55);
        write_reply();
        wheels(0xabcd, ms + 100, -25, 40);
        raw_left += 100;
        raw_right += 50;
        tick(12);
        feedback();
        write_reply();
        return 0;
    }
    test_camera_extension();
    app_config_t locked = profile;
    locked.allow_motion = false;
    init(&locked);
    hello(0);
    assert(last_reply.payload[1] == RL_RANGE && !app.session);
    hello(15);
    tick(1050);
    click();
    assert(app.state == MATCH_LOCKED && !actual_left && !actual_right);
    wheels(1, ms + 100, 10, 10);
    assert(last_reply.payload[1] == RL_STATE);
    inject((rl_frame_t){.type = RL_DIAG_QUERY, .session = app.session, .seq = 19});
    assert(last_reply.type == RL_DIAG && rl_get_u16(last_reply.payload + 16) == 1650);
    assert(last_reply.payload[31] & 1);

    app_config_t invalid = profile;
    invalid.battery = (battery_cal_t){60000, 61000, 0, 65535, 8000};
    init(&invalid);
    tick(60);
    assert((app.faults & FAULT_CONFIG) && !app.battery_valid);
    app_config_t observe = profile;
    observe.board.servo_present = true;
    observe.devices.servo_enabled = true;
    observe.devices.servo_observe_only = true;
    assert(!app_config_valid(&observe));
    observe.allow_motion = false;
    observe.mode = PROFILE_DIAGNOSTIC;
    assert(app_config_valid(&observe));

    init(&profile);
    key = true;
    hello(3);
    tick(1100);
    key = false;
    tick(30);
    assert(app.state == MATCH_READY); /* A key held across readiness never starts. */
    key = true;
    tick(2100);
    key = false;
    tick(30);
    assert(app.state == MATCH_READY); /* No pusher: long press does not launch. */
    inject((rl_frame_t){.type = RL_AUX_QUERY, .session = app.session});
    assert(last_reply.type == RL_AUX && (rl_get_u16(last_reply.payload + 4) & 1));
    inject((rl_frame_t){.type = RL_DEVICE_QUERY, .session = app.session});
    assert(last_reply.type == RL_DEVICE && last_reply.len == 20 && !last_reply.payload[11]);

    start();
    uint32_t session = app.session;
    wheels(65535, ms + 90, 80, 80);
    assert(last_reply.payload[1] == RL_OK);
    tick(25);
    assert(actual_left > 0 && actual_right > 0 && expiry == app.wheels_until);
    const uint32_t old_expiry = app.wheels_until;
    wheels(65535, ms + 120, 70, 70);
    assert(last_reply.payload[1] == RL_SEQUENCE && app.wheels_until == old_expiry);
    wheels(0, ms + 151, 5, 5);
    assert(last_reply.payload[1] == RL_EXPIRED);
    wheels(0, ms + 100, 101, 0);
    assert(last_reply.payload[1] == RL_RANGE);
    wheels(0, ms + 90, 0, 0);
    assert(!actual_left && !actual_right && last_reply.payload[1] == RL_OK);
    hello(1);
    assert(app.session == session && app.state == MATCH_RUNNING && app.seq_seen);
    tick(90);
    assert(app.state == MATCH_STOPPED && app.reason == STOP_LEASE);
    click();
    assert(app.state == MATCH_STOPPED);

    start();
    wheels(10, ms + 100, 95, 95);
    tick(12);
    key = true;
    tick(1);
    assert(app.reason == STOP_KEY && !actual_left);
    start();
    hello(2);
    assert(app.reason == STOP_LEASE && last_reply.type == RL_WELCOME);
    start();
    inject((rl_frame_t){.type = RL_STOP, .session = 0, .seq = 0});
    assert(app.reason == STOP_REMOTE);
    /* Receipt of RELEASE alone cannot prove physical stow. Exercise the application gate
     * with a known calibrated fixture state; bus transactions themselves run in test_devices. */
    start();
    app_config_t mechanism = profile;
    mechanism.board.servo_present = true;
    mechanism.devices.servo_enabled = true;
    app.cfg = &mechanism;
    app.devices.config.servo_enabled = true;
    app.devices.config.home_ticks = 1000;
    app.devices.config.tolerance_ticks = 10;
    app.devices.state = DEV_IDLE;
    app.devices.home_stable = true;
    home_switch = true;
    app.devices.feedback.valid = true;
    app.devices.feedback.position_ticks = 1000;
    app.devices.feedback.status_ms = ms;
    wheels(7, ms + 80, 25, 0);
    assert(last_reply.payload[1] == RL_STATE);
    app.devices.torque_off_confirmed = true;
    app.devices.torque_checked_ms = ms;
    wheels(8, ms + 80, 25, 0);
    assert(last_reply.payload[1] == RL_OK);
    home_switch = false;
    tick(1);
    assert(app.faults & FAULT_PUSHER);
    start();
    errors++;
    tick(1);
    assert(app.reason == STOP_FAULT && (app.faults & FAULT_LINK));
    start();
    bridge_fault = true;
    tick(1);
    assert(app.faults & FAULT_BRIDGE);
    start();
    gyro_good = false;
    tick(80);
    assert(app.faults & FAULT_IMU);
    start();
    ms += 35;
    app_poll(&app);
    assert(app.reason == STOP_LATE);
    start();
    app.started = ms - 180000;
    app_poll(&app);
    assert(app.reason == STOP_TIME);
    return 0;
}
