/* A byte-level peripheral model. No board header, old project, or physical device required. */
#include "rescue/devices.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "sts_fixture.h"

static uint32_t clock_ms;
static devices_t d;

static bool adc_write(uint8_t address, const uint8_t *p, size_t n)
{
    assert(address == 0x48 && n == 3 && p[0] == 1);
    b.adc_config = (uint16_t)(256 * p[1] + p[2]);
    assert((b.adc_config & 0x8fff) == 0x8383);
    return !b.adc_nack;
}

static bool adc_read(uint8_t address, uint8_t reg, uint8_t *p, size_t n)
{
    assert(address == 0x48 && n == 2);
    unsigned channel = ((b.adc_config >> 12) & 7) - 4;
    assert(channel < 4);
    uint16_t word = reg == 1 ? b.adc_config : (uint16_t)((uint16_t)b.adc_code[channel] << 4);
    if (reg == 1 && b.adc_busy)
        word &= 0x7fff;
    p[0] = (uint8_t)(word >> 8);
    p[1] = (uint8_t)word;
    return !b.adc_nack;
}

static const devices_io_t io = {tx, rx, adc_write, adc_read};

static void reset(void)
{
    reset_sts_fixture();
    clock_ms = UINT32_MAX - 25; /* All normal sequences exercise the unsigned clock rollover. */
    devices_init(&d, &c, &io);
}

static void ticks(unsigned n, bool allow)
{
    while (n-- != 0) {
        ++clock_ms;
        if (b.torque && !b.jam)
            b.position = b.target;
        devices_step(&d, clock_ms, b.position == c.home_ticks, allow);
    }
}

static void test_sequence(void)
{
    reset();
    b.raw_current = 0x8002; /* STS sign-magnitude -> -2 counts; calibrated here to -12 mA. */
    ticks(70, true);
    assert(d.state == DEV_IDLE && d.torque_off_confirmed && b.enables == 0);
    assert(d.feedback.valid && d.feedback.current_ma_valid && d.feedback.current_ma == -12);
    assert(d.feedback.load_permille == -3 && d.feedback.temperature_c == 37);
    assert(!devices_command(&d, DEV_POSITION, 100, clock_ms));
    assert(devices_command(&d, DEV_HOME, 0, clock_ms));
    ticks(100, true);
    assert(d.homed && d.state == DEV_HOLD && b.position == 500 && b.torque);
    assert(!devices_command(&d, DEV_POSITION, 1001, clock_ms));
    assert(devices_command(&d, DEV_POSITION, 1000, clock_ms));
    ticks(220, true);
    assert(d.state == DEV_HOLD && b.position == 1800 && b.max_torque_seen == 150);
    ticks(1, false);
    assert(!b.torque && !d.homed && !d.torque_off_confirmed);
    ticks(30, false);
    assert(d.state == DEV_IDLE && d.torque_off_confirmed && !d.homed);
    assert(!devices_command(&d, DEV_HOME, 0, clock_ms));
}

static void test_faults(void)
{
    reset();
    b.model = 402;
    ticks(70, true);
    assert(d.fault == DEV_BAD_CONFIG && !b.torque);
    reset();
    b.mode = 1;
    ticks(70, true);
    assert(d.fault == DEV_WRONG_MODE && b.enables == 0);
    reset();
    b.corrupt = true;
    ticks(100, true);
    assert(d.fault == DEV_BUS && !d.torque_off_confirmed && !d.feedback.valid);
    reset();
    ticks(70, true);
    assert(devices_command(&d, DEV_HOME, 0, clock_ms));
    b.raw_current = 101;
    ticks(80, true);
    assert(d.state == DEV_FAULT && d.fault == DEV_OVERLOAD && !b.torque);
    reset();
    b.jam = true;
    ticks(70, true);
    assert(devices_command(&d, DEV_HOME, 0, clock_ms));
    ticks(1300, true);
    assert(d.fault == DEV_TIMEOUT && !b.torque);
    reset();
    ticks(70, true);
    b.alarm = 4;
    ticks(80, true);
    assert(d.fault == DEV_SERVO_ALARM && d.feedback.error == 4 && !d.feedback.valid);
    reset();
    ticks(70, true);
    b.position = 3000;
    ticks(80, true);
    assert(d.fault == DEV_LIMIT);
    reset();
    ticks(70, true);
    b.mute = true;
    ticks(120, true);
    assert(d.fault == DEV_BUS && !d.feedback.valid);
    reset();
    ticks(70, true);
    assert(devices_command(&d, DEV_HOME, 0, clock_ms));
    ticks(1, true); /* The goal has been sent; the enable command has not. */
    assert(devices_command(&d, DEV_RELEASE, 0, clock_ms));
    ticks(60, true);
    assert(b.enables == 0 && !d.homed && d.torque_off_confirmed);
}

static void test_stow_and_alarm(void)
{
    reset();
    b.position = c.home_ticks;
    ticks(80, true);
    assert(devices_is_stowed(&d, true, clock_ms));
    assert(!devices_is_stowed(&d, false, clock_ms));
    assert(!devices_is_stowed(&d, true, clock_ms + 101));
    b.torque = true; /* Simulate the external servo restarting independently of the C board. */
    b.target = c.home_ticks;
    ticks(220, true);
    assert(d.fault == DEV_BUS && !b.torque && !devices_is_stowed(&d, true, clock_ms));
    reset();
    ticks(70, true);
    b.short_alarm = true;
    b.alarm = 0x20;
    ticks(25, true);
    assert(d.fault == DEV_SERVO_ALARM && d.latched_servo_error == 0x20);
    b.alarm = 0;
    ticks(180, true);
    assert(d.latched_servo_error == 0x20);
    assert(d.torque_off_confirmed && !d.feedback.error_valid);
    reset();
    c.servo_id = 0;
    assert(devices_config_valid(&c));
    c.servo_id = 254;
    assert(!devices_config_valid(&c));
    c.servo_enabled = false;
    c.ads_enabled = true;
    c.ads_address = 0x88;
    assert(!devices_config_valid(&c));
}

static void test_observe_only(void)
{
    reset();
    c = (devices_config_t){.servo_enabled = true, .servo_observe_only = true, .servo_id = 1};
    assert(devices_config_valid(&c));
    devices_init(&d, &c, &io);
    b.mode = 2;
    b.raw_current = 130; /* Initial inspection works without a known mode or current limit. */
    ticks(160, true);
    assert(d.model_seen && d.observed_model == 401 && d.mode_seen && d.observed_mode == 2);
    assert(d.fault == DEV_OK && d.torque_off_confirmed && d.state == DEV_IDLE);
    assert(d.feedback.valid && d.feedback.position_ticks == 700 && d.feedback.current_raw == 130);
    assert(!d.feedback.current_ma_valid && !devices_is_stowed(&d, true, clock_ms));
    assert(!devices_command(&d, DEV_HOME, 0, clock_ms));
    assert(!devices_command(&d, DEV_POSITION, 500, clock_ms));
    assert(devices_command(&d, DEV_RELEASE, 0, clock_ms));
    assert(!b.torque && b.enables == 0 && b.max_torque_seen == 0);
    c.expected_model = 500;
    devices_init(&d, &c, &io);
    ticks(70, false);
    assert(d.fault == DEV_BAD_CONFIG && d.model_seen && d.observed_model == 401);
}

static void test_optional_hardware(void)
{
    reset();
    devices_config_t off = {0};
    devices_init(&d, &off, &io);
    ticks(150, true);
    assert(d.state == DEV_OFFLINE && b.writes == 0 && !d.adc[0].raw_valid);
    off.ads_enabled = true;
    off.ads_address = 0x48;
    off.adc_cal[1] = (devices_adc_cal_t){.raw_zero = 50, .units_per_kcount = 2000};
    off.adc_cal[2] = (devices_adc_cal_t){.units_per_kcount = 3000};
    b.adc_code[0] = -2;
    b.adc_code[1] = 1000;
    b.adc_code[2] = 2047;
    devices_init(&d, &off, &io);
    ticks(60, false);
    assert(d.adc[0].raw_valid && d.adc[0].raw == -2 && !d.adc[0].valid);
    assert(d.adc[1].valid && d.adc[1].scaled == 1900);
    assert(d.adc[2].raw_valid && !d.adc[2].valid);
    b.adc_nack = true;
    ticks(20, false);
    assert(!d.adc[0].raw_valid && !d.adc[1].valid);
    b.adc_nack = false;
    b.adc_busy = true;
    ticks(90, false);
    assert(!d.adc[1].valid);
    reset();
    c.current_uA_per_count = 0;
    devices_init(&d, &c, &io);
    ticks(100, true);
    assert(d.feedback.valid && !d.feedback.current_ma_valid);
}

int main(void)
{
    test_sequence();
    test_faults();
    test_optional_hardware();
    test_stow_and_alarm();
    test_observe_only();
    puts("devices: STS3215 trajectories, release, feedback faults and ADS1015 sampling passed");
}
