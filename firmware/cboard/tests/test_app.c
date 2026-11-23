/* Exercise the shipping foreground loop through serial bytes and physical KEY levels. */
#include "rescue/app.h"
#include <assert.h>
#include <string.h>

static uint32_t ms, errors, random_word, expiry;
static uint16_t raw_left, raw_right;
static int16_t actual_left, actual_right;
static bool key, gyro_good, bridge_fault, home_switch;
static uint8_t incoming[RL_WIRE_MAX];
static size_t rxlen, index_rx;
static rl_frame_t last_reply, last_status;
static rescue_app_t app;
static const app_config_t profile = {
    .board = {.driver = BOARD_TB6612},
    .allow_motion = true,
    .drive = {{188.5f, 188.5f}, {56000, 56000}, 0.45f, 1.5f, 1, 350, 100, 100}};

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
    return false;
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
    errors = 0;
    rxlen = index_rx = 0;
    ms = UINT32_MAX - 700;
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
int main(void)
{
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
