/* Host-only byte-stream fixture. Reuse the board HAL and time source from the C
 * foreground regression. The separately linked production app and codecs use
 * board_link_write below, so Python sees the exact transmitted bytes. */
#define main app_regression_main
#define board_link_write app_regression_link_write
#define board_servo_write app_regression_servo_write
#define board_servo_read app_regression_servo_read
#include "test_app.c"
#undef board_servo_read
#undef board_servo_write
#undef board_link_write
#undef main

/* The same STS register-level model runs both device-unit and complete system tests.
 * Only its UART tx/rx and calibration are reused; app.devices is the production controller. */
#include "sts_fixture.h"

static int home_override;
static uint8_t tx_fifo[16384];
static size_t tx_used;
static app_config_t fixture_profile;

bool board_link_write(const uint8_t *bytes, size_t count)
{
    if (count > sizeof tx_fifo - tx_used)
        return false;
    memcpy(tx_fifo + tx_used, bytes, count);
    tx_used += count;
    return true;
}

void sdk_boot(int motion_enabled)
{
    tx_used = 0;
    raw_left = raw_right = 0;
    home_switch = false;
    home_override = -1;
    fixture_profile = profile;
    fixture_profile.allow_motion = motion_enabled != 0;
    fixture_profile.mode = motion_enabled ? PROFILE_RAISED : PROFILE_DIAGNOSTIC;
    init(&fixture_profile);
}

void sdk_boot_with_servo(void)
{
    sdk_boot(1);
    reset_sts_fixture();
    b.position = b.target = c.home_ticks; /* A physically stowed initial bench fixture. */
    fixture_profile.mode = PROFILE_MATCH;
    fixture_profile.drive.low_progress_timeout_ms = 1400;
    memset(fixture_profile.profile_digest, 0xa5, sizeof fixture_profile.profile_digest);
    fixture_profile.board.servo_present = true;
    fixture_profile.devices = c;
    init(&fixture_profile);
}

void sdk_boot_guide(void)
{
    sdk_boot(1);
    fixture_profile.board.compact_tb6612 = true;
    fixture_profile.board.guide_pwm = true;
    fixture_profile.allow_motion = false;
    fixture_profile.guide_min_us = 1400;
    fixture_profile.guide_max_us = 1600;
    init(&fixture_profile);
}

unsigned sdk_guide_pulse(void)
{
    return output_guide_us;
}

void sdk_boot_rehearsal(void)
{
    sdk_boot(1);
    fixture_profile.mode = PROFILE_REHEARSAL;
    fixture_profile.drive.low_progress_timeout_ms = 1400;
    memset(fixture_profile.profile_digest, 0x5a, sizeof fixture_profile.profile_digest);
    init(&fixture_profile);
}

bool board_servo_write(const uint8_t *p, size_t n)
{
    return fixture_profile.board.servo_present && tx(p, n);
}

int board_servo_read(void)
{
    return fixture_profile.board.servo_present ? rx() : -1;
}

void sdk_home_override(int level)
{
    home_override = level; /* -1 follows shaft position; 0/1 forces an independent contact. */
    home_switch = level < 0 ? b.position == c.home_ticks : level != 0;
}

void sdk_tick(unsigned duration_ms)
{
    for (unsigned i = 0; i < duration_ms; ++i) {
        if (fixture_profile.board.servo_present) {
            if (b.torque && !b.jam)
                b.position = b.target;
            home_switch = home_override < 0 ? b.position == c.home_ticks : home_override != 0;
        }
        tick(1);
    }
}

uint32_t sdk_millis(void)
{
    return ms;
}

void sdk_key(int pressed)
{
    key = pressed != 0;
}

void sdk_turn(int left_counts, int right_counts)
{
    raw_left = (uint16_t)(raw_left - left_counts);
    raw_right = (uint16_t)(raw_right + right_counts);
}

size_t sdk_write(const uint8_t *bytes, size_t count)
{
    if (count > sizeof incoming)
        return 0;
    memcpy(incoming, bytes, count);
    index_rx = 0;
    rxlen = count;
    app_poll(&app);
    return index_rx;
}

size_t sdk_read(uint8_t *bytes, size_t capacity)
{
    const size_t count = capacity < tx_used ? capacity : tx_used;
    memcpy(bytes, tx_fifo, count);
    tx_used -= count;
    memmove(tx_fifo, tx_fifo + count, tx_used);
    return count;
}
