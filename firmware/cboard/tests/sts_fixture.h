/* Byte-level simulated STS3215 bus, shared by device and host-to-firmware tests.
 * b.position and the independent home contact are supplied by the fixture's plant.
 * The production driver must send valid read/write packets and consume the responses. */
#ifndef RESCUE_TEST_STS_FIXTURE_H
#define RESCUE_TEST_STS_FIXTURE_H
#include "rescue/devices.h"
#include <assert.h>
#include <string.h>

typedef struct {
    uint8_t fifo[48], count, at, last[20], mode, alarm;
    unsigned writes, enables, feedback_reads;
    uint16_t model, target, position, max_torque_seen, raw_current;
    bool torque, jam, corrupt, mute, short_alarm;
    uint16_t adc_config;
    bool adc_nack, adc_busy;
    int16_t adc_code[4];
} bench_t;

static bench_t b;
static devices_config_t c;

static void status_packet(uint8_t id, const uint8_t *p, unsigned n)
{
    assert(b.at == b.count);
    b.at = 0;
    b.fifo[0] = b.fifo[1] = 255;
    b.fifo[2] = id;
    b.fifo[3] = (uint8_t)(n + 2);
    b.fifo[4] = b.alarm;
    unsigned sum = id + n + 2 + b.alarm;
    for (unsigned i = 0; i < n; ++i) {
        b.fifo[5 + i] = p[i];
        sum += p[i];
    }
    b.fifo[5 + n] = (uint8_t)~sum ^ (uint8_t)b.corrupt;
    b.count = (uint8_t)(6 + n);
}

static bool tx(const uint8_t *p, size_t n)
{
    assert(n >= 8 && n <= sizeof(b.last) && p[0] == 255 && p[1] == 255);
    assert(p[2] == 1 && n == (size_t)p[3] + 4);
    unsigned sum = 0;
    for (size_t i = 2; i < n; ++i)
        sum += p[i];
    assert((sum & 255U) == 255U);
    memcpy(b.last, p, n);
    ++b.writes;
    uint8_t data[15] = {0};
    unsigned size = 0;
    if (p[4] == 3) {
        if (p[5] == 40) {
            b.torque = p[6] != 0;
            if (b.torque)
                ++b.enables;
        } else {
            assert(p[5] == 41 && n == 16);
            b.target = (uint16_t)(p[7] + 256U * p[8]);
            b.max_torque_seen = (uint16_t)(p[13] + 256U * p[14]);
            assert(b.target >= c.home_ticks && b.target <= c.end_ticks);
        }
    } else {
        assert(p[4] == 2);
        size = p[6];
        switch (p[5]) {
        case 3:
            data[0] = (uint8_t)b.model;
            data[1] = (uint8_t)(b.model >> 8);
            break;
        case 33:
            data[0] = b.mode;
            break;
        case 40:
            data[0] = b.torque;
            break;
        case 56:
            ++b.feedback_reads;
            data[0] = (uint8_t)b.position;
            data[1] = (uint8_t)(b.position >> 8);
            data[4] = 3;
            data[5] = 4; /* sign at bit 10 -> -3 per mille */
            data[6] = 60;
            data[7] = 37;
            data[13] = (uint8_t)b.raw_current;
            data[14] = (uint8_t)(b.raw_current >> 8);
            break;
        default:
            assert(0);
        }
    }
    if (!b.mute)
        status_packet(1, data, b.alarm && b.short_alarm ? 0 : size);
    return true;
}

static int rx(void)
{
    return b.at < b.count ? b.fifo[b.at++] : -1;
}

static void reset_sts_fixture(void)
{
    memset(&b, 0, sizeof(b));
    b.model = 401;
    b.position = 700;
    c = (devices_config_t){.servo_enabled = true,
                           .servo_id = 1,
                           .expected_model = 401,
                           .home_ticks = 500,
                           .end_ticks = 1800,
                           .tolerance_ticks = 10,
                           .speed_ticks_s = 200,
                           .acceleration = 2,
                           .torque_limit = 150,
                           .max_current_raw = 100,
                           .current_uA_per_count = 6000,
                           .travel_timeout_ms = 1200};
}

#endif
