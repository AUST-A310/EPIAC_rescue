/* Optional pusher and power sensors. All transactions run from one foreground owner. */
#include "rescue/devices.h"
#include <string.h>

enum {
    OP_NONE,
    OP_VERIFY_OFF,
    OP_CHECK_IDLE_TORQUE,
    OP_MODEL,
    OP_MODE,
    OP_FEEDBACK,
    OP_GOAL,
    OP_ENABLE
};
enum { STS_MODEL = 3, STS_MODE = 33, STS_TORQUE = 40, STS_ACCEL = 41, STS_POSITION = 56 };
enum {
    RESPONSE_MS = 15,
    POLL_MS = 20,
    FEEDBACK_MAX_MS = 100,
    ADC_MAX_MS = 100,
    HOME_DEBOUNCE_MS = 15,
    SEGMENT_TICKS = 256
};

static int magnitude(int a)
{
    return a < 0 ? -a : a;
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static void put_le16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}

static int16_t signed_magnitude(uint16_t value, unsigned bit)
{
    const uint16_t sign = (uint16_t)(1U << bit);
    int n = value & (sign - 1U);
    return (int16_t)((value & sign) ? -n : n);
}

static bool calibrated(const devices_config_t *c)
{
    int travel = magnitude((int)c->end_ticks - c->home_ticks);
    return c->expected_model != 0 && c->expected_model != UINT16_MAX && c->home_ticks <= 4095 &&
           c->end_ticks <= 4095 && c->tolerance_ticks > 0 &&
           c->tolerance_ticks < SEGMENT_TICKS / 2 && travel > 2 * c->tolerance_ticks &&
           c->speed_ticks_s > 0 && c->speed_ticks_s <= 32767 && c->acceleration > 0 &&
           c->torque_limit > 0 && c->torque_limit <= 1000 && c->max_current_raw > 0 &&
           c->max_current_raw <= 32767 && c->travel_timeout_ms >= 100;
}

bool devices_config_valid(const devices_config_t *cfg)
{
    if (cfg->servo_observe_only && !cfg->servo_enabled)
        return false;
    return (!cfg->servo_enabled ||
            (cfg->servo_id < 254 && (cfg->servo_observe_only || calibrated(cfg)))) &&
           (!cfg->ads_enabled || (cfg->ads_address >= 0x48 && cfg->ads_address <= 0x4b));
}

static bool servo_bus_available(const devices_t *d)
{
    return d->config.servo_id < 254 && d->io.servo_write && d->io.servo_read;
}

static void release(devices_t *d)
{
    d->homed = false;
    if (d->releasing)
        return;
    d->next = d->pending = OP_NONE;
    d->rx_count = 0;
    d->off_sent = false;
    d->torque_off_confirmed = false;
    d->releasing = true;
    if (d->fault == DEV_OK)
        d->state = DEV_OFFLINE;
}

static void fail(devices_t *d, devices_fault_t fault)
{
    if (d->fault == DEV_OK)
        d->fault = fault;
    d->state = DEV_FAULT;
    release(d);
}

void devices_init(devices_t *d, const devices_config_t *cfg, const devices_io_t *io)
{
    memset(d, 0, sizeof(*d));
    d->config = *cfg;
    d->io = *io;
    if (!devices_config_valid(cfg) || (cfg->ads_enabled && (!io->i2c_write || !io->i2c_read_reg)))
        fail(d, DEV_BAD_CONFIG);
    if (cfg->servo_enabled) {
        if (!servo_bus_available(d) || !devices_config_valid(cfg))
            fail(d, DEV_BAD_CONFIG);
        else
            release(d);
    }
}

static bool active(const devices_t *d)
{
    return d->state == DEV_HOMING || d->state == DEV_MOVING || d->state == DEV_HOLD;
}

bool devices_is_stowed(const devices_t *d, bool home_now, uint32_t now)
{
    return !d->config.servo_observe_only && d->state == DEV_IDLE && !d->releasing &&
           d->torque_off_confirmed && now - d->torque_checked_ms <= 300 && d->feedback.valid &&
           now - d->feedback.status_ms <= FEEDBACK_MAX_MS && home_now && d->home_stable &&
           magnitude((int)d->feedback.position_ticks - d->config.home_ticks) <=
               d->config.tolerance_ticks;
}

bool devices_command(devices_t *d, devices_action_t action, uint16_t extent, uint32_t now)
{
    if (action == DEV_RELEASE) {
        if (d->config.servo_enabled && (active(d) || !d->torque_off_confirmed))
            release(d);
        return true;
    }
    if (d->config.servo_observe_only || !d->allowed || d->releasing || !d->mode_ok ||
        d->fault != DEV_OK || !d->feedback.valid || now - d->feedback.status_ms > FEEDBACK_MAX_MS ||
        (d->state != DEV_IDLE && d->state != DEV_HOLD))
        return false;
    int span = (int)d->config.end_ticks - d->config.home_ticks;
    if (action == DEV_HOME) {
        d->goal = d->config.home_ticks;
        d->state = DEV_HOMING;
        d->homed = false;
    } else if (action == DEV_POSITION && d->homed && extent <= 1000) {
        d->goal = (uint16_t)((int)d->config.home_ticks + (int)extent * span / 1000);
        d->state = DEV_MOVING;
    } else {
        return false;
    }
    d->request_ms = now;
    d->next = OP_GOAL;
    return true;
}

/* No unbounded wait for a missing actuator. Packets here use explicit little-endian fields. */
static bool send_sts(devices_t *d, uint8_t instruction, const uint8_t *params, uint8_t n)
{
    uint8_t frame[18] = {255, 255, d->config.servo_id, (uint8_t)(n + 2), instruction};
    unsigned sum = frame[2] + frame[3] + instruction;
    for (unsigned i = 0; i < n; ++i) {
        sum += params[i];
        frame[5 + i] = params[i];
    }
    frame[5 + n] = (uint8_t)~sum;
    return d->io.servo_write(frame, 6U + n);
}

static void transact(devices_t *d, uint8_t op, uint32_t now)
{
    uint8_t params[10];
    uint8_t instruction = 2, size = 2;
    switch (op) {
    case OP_CHECK_IDLE_TORQUE:
    case OP_VERIFY_OFF:
        params[0] = STS_TORQUE;
        params[1] = 1;
        break;
    case OP_MODEL:
        params[0] = STS_MODEL;
        params[1] = 2;
        break;
    case OP_MODE:
        params[0] = STS_MODE;
        params[1] = 1;
        break;
    case OP_FEEDBACK:
        params[0] = STS_POSITION;
        params[1] = 15;
        break;
    case OP_GOAL: {
        /* Keep each absolute command inside the calibrated non-wrapping interval. */
        const int current = d->feedback.position_ticks;
        int delta = (int)d->goal - current;
        if (delta > SEGMENT_TICKS)
            delta = SEGMENT_TICKS;
        if (delta < -SEGMENT_TICKS)
            delta = -SEGMENT_TICKS;
        d->step_goal = (uint16_t)(current + delta);
        instruction = 3;
        size = 10;
        params[0] = STS_ACCEL;
        params[1] = d->config.acceleration;
        put_le16(params + 2, d->step_goal);
        put_le16(params + 4, 0); /* Motion time reserved in STS position mode. */
        put_le16(params + 6, d->config.speed_ticks_s);
        put_le16(params + 8, d->config.torque_limit);
        break;
    }
    case OP_ENABLE:
        instruction = 3;
        params[0] = STS_TORQUE;
        params[1] = 1;
        break;
    default:
        return;
    }
    if (!send_sts(d, instruction, params, size))
        return; /* Transport still busy. Keep the same operation queued. */
    if (op == OP_ENABLE)
        d->torque_off_confirmed = false;
    d->next = OP_NONE;
    d->pending = op;
    d->rx_count = 0;
    d->sent_ms = now;
}

static void record_feedback(devices_t *d, const uint8_t *p, uint32_t now)
{
    devices_feedback_t *f = &d->feedback;
    f->position_ticks = signed_magnitude(le16(p), 15);
    f->load_permille = signed_magnitude(le16(p + 4), 10);
    f->voltage_decivolts = p[6];
    f->temperature_c = p[7];
    f->current_raw = signed_magnitude(le16(p + 13), 15);
    f->current_ma_valid = d->config.current_uA_per_count != 0;
    f->current_ma = (int32_t)f->current_raw * d->config.current_uA_per_count / 1000;
    f->status_ms = now;
    f->valid = true;
    if (d->config.servo_observe_only)
        return; /* No mechanical thresholds exist yet. All motion commands are rejected. */
    if (magnitude(f->current_raw) > d->config.max_current_raw) {
        fail(d, DEV_OVERLOAD);
        return;
    }
    int pos = f->position_ticks, home = d->config.home_ticks, end = d->config.end_ticks;
    int tol = d->config.tolerance_ticks;
    int low = home < end ? home : end;
    int high = home > end ? home : end;
    if (pos < 0 || pos > 4095 || pos < low - tol || pos > high + tol ||
        (d->home_raw && d->home_stable && magnitude(pos - home) > tol)) {
        fail(d, DEV_LIMIT);
        return;
    }
    if (!active(d) || d->next || d->torque_off_confirmed)
        return;
    if (d->state == DEV_HOMING && d->home_stable && magnitude(pos - home) <= tol) {
        d->homed = true;
        d->state = DEV_HOLD;
    } else if (d->state == DEV_MOVING && magnitude(pos - d->goal) <= tol &&
               (d->goal != home || d->home_stable)) {
        d->state = DEV_HOLD;
    } else if (d->state != DEV_HOLD && d->step_goal != d->goal &&
               magnitude(pos - d->step_goal) <= tol) {
        d->next = OP_GOAL;
    }
}

static void answer(devices_t *d, uint32_t now)
{
    uint8_t op = d->pending, err = d->rx[4];
    const uint8_t *p = d->rx + 5;
    unsigned n = d->rx[3] - 2U;
    unsigned expected = op == OP_FEEDBACK                                                      ? 15U
                        : op == OP_MODEL                                                       ? 2U
                        : (op == OP_VERIFY_OFF || op == OP_CHECK_IDLE_TORQUE || op == OP_MODE) ? 1U
                                                                                               : 0U;
    if (op == OP_NONE || (n != expected && !(err && n == 0)))
        return;
    d->pending = OP_NONE;
    d->feedback.error = err;
    d->feedback.error_ms = now;
    d->feedback.error_valid = true;
    d->latched_servo_error |= err;
    if (err) {
        d->feedback.valid = d->feedback.current_ma_valid = false;
        fail(d, DEV_SERVO_ALARM);
        /* Even with a latched alarm the torque register may confirm the stop. */
        if (op != OP_VERIFY_OFF || n != 1) {
            if (op == OP_VERIFY_OFF)
                d->off_sent = false;
            return;
        }
    }
    switch (op) {
    case OP_CHECK_IDLE_TORQUE:
        if (p[0] != 0)
            fail(d, DEV_BUS);
        else
            d->torque_checked_ms = now;
        break;
    case OP_VERIFY_OFF:
        if (p[0] != 0) {
            fail(d, DEV_BUS);
            d->off_sent = false;
        } else {
            d->releasing = false;
            d->torque_off_confirmed = true;
            d->torque_checked_ms = now;
            if (d->fault == DEV_OK) {
                if (!d->mode_ok)
                    d->next = OP_MODEL;
                else
                    d->state = DEV_IDLE;
            }
        }
        break;
    case OP_MODEL:
        d->observed_model = le16(p);
        d->model_seen = true;
        d->model_ms = now;
        if (d->config.expected_model && d->observed_model != d->config.expected_model)
            fail(d, DEV_BAD_CONFIG);
        else
            d->next = OP_MODE;
        break;
    case OP_MODE:
        d->observed_mode = p[0];
        d->mode_seen = true;
        d->mode_ms = now;
        if (p[0] != 0 && !d->config.servo_observe_only)
            fail(d, DEV_WRONG_MODE);
        else {
            d->mode_ok = true;
            d->next = OP_FEEDBACK;
        }
        break;
    case OP_GOAL:
        if (d->torque_off_confirmed)
            d->next = OP_ENABLE;
        else if (!d->next)
            d->next = OP_FEEDBACK;
        break;
    case OP_ENABLE:
        d->next = OP_FEEDBACK;
        break;
    case OP_FEEDBACK:
        d->feedback_poll_ms = now;
        record_feedback(d, p, now);
        if (!d->releasing && d->fault == DEV_OK && d->state == DEV_OFFLINE)
            d->state = DEV_IDLE;
        break;
    default:
        break;
    }
}

static void receive(devices_t *d, uint32_t now)
{
    /* A complete feedback packet is 21 bytes. Bound noisy lines to 48 bytes per call. */
    for (unsigned i = 0; i < 48; ++i) {
        int byte = d->io.servo_read();
        if (byte < 0)
            return;
        uint8_t b = (uint8_t)byte;
        if (d->pending == OP_NONE)
            continue;
        if (d->rx_count < 2 && b != 255) {
            d->rx_count = 0;
            continue;
        }
        if (d->rx_count == 2 && b != d->config.servo_id) {
            d->rx_count = b == 255 ? 2 : 0;
            continue;
        }
        if (d->rx_count == 3 && (b < 2 || b > sizeof(d->rx) - 4)) {
            d->rx_count = 0;
            continue;
        }
        d->rx[d->rx_count++] = b;
        if (d->rx_count >= 6 && d->rx_count == 4U + d->rx[3]) {
            unsigned sum = 0;
            for (unsigned j = 2; j < d->rx_count; ++j)
                sum += d->rx[j];
            if ((sum & 255U) == 255U)
                answer(d, now);
            d->rx_count = 0;
        }
    }
}

static void servo_step(devices_t *d, uint32_t now, bool home, bool allowed)
{
    if (home != d->home_raw) {
        d->home_raw = home;
        d->home_edge_ms = now;
    }
    if (now - d->home_edge_ms >= HOME_DEBOUNCE_MS)
        d->home_stable = home;
    d->allowed = allowed;
    if (!allowed && active(d))
        release(d);
    if (active(d) && now - d->feedback.status_ms > FEEDBACK_MAX_MS)
        fail(d, DEV_BUS);
    if ((d->state == DEV_MOVING || d->state == DEV_HOMING) &&
        now - d->request_ms >= d->config.travel_timeout_ms)
        fail(d, DEV_TIMEOUT);
    if (d->pending != OP_NONE && now - d->sent_ms >= RESPONSE_MS) {
        d->pending = OP_NONE;
        fail(d, DEV_BUS);
        d->off_sent = false;
    }
    receive(d, now);
    if (d->releasing) {
        /* Supersede any interrupted transaction. Discard old ACKs for a complete timeout
         * after TORQUE=0 before asking the physical actuator to read register 40 back. */
        if (!d->off_sent) {
            uint8_t off[] = {STS_TORQUE, 0};
            if (send_sts(d, 3, off, 2)) {
                d->off_sent = true;
                d->release_ms = now;
            }
        } else if (!d->pending && now - d->release_ms >= RESPONSE_MS) {
            transact(d, OP_VERIFY_OFF, now);
        }
    } else if (d->fault == DEV_OK && d->pending == OP_NONE) {
        if (d->next)
            transact(d, d->next, now);
        else if (d->state == DEV_IDLE && now - d->torque_checked_ms >= 200)
            transact(d, OP_CHECK_IDLE_TORQUE, now);
        else if (now - d->feedback_poll_ms >= POLL_MS)
            transact(d, OP_FEEDBACK, now);
    }
}

static void adc_next(devices_t *d, uint32_t now, bool good)
{
    devices_adc_sample_t *sample = &d->adc[d->adc_channel];
    if (!good)
        sample->valid = sample->raw_valid = false;
    d->adc_channel = (uint8_t)((d->adc_channel + 1U) % 4U);
    d->adc_phase = 0;
    d->adc_ms = now;
}

static void adc_step(devices_t *d, uint32_t now)
{
    const uint8_t addr = d->config.ads_address;
    if (addr < 0x48 || addr > 0x4b || !d->io.i2c_write || !d->io.i2c_read_reg)
        return;
    /* MUX=AINx/GND, PGA=±4.096V (2 mV/count), single-shot, 1600 SPS, comparator off. */
    uint16_t cfg = (uint16_t)(0x8383U | ((4U + d->adc_channel) << 12));
    uint8_t b[3];
    switch (d->adc_phase) {
    case 0:
        b[0] = 1;
        b[1] = (uint8_t)(cfg >> 8);
        b[2] = (uint8_t)cfg;
        if (!d->io.i2c_write(addr, b, 3)) {
            adc_next(d, now, false);
            return;
        }
        d->adc_phase = 1;
        d->adc_ms = now;
        break;
    case 1:
        if (now == d->adc_ms)
            return;
        if (now - d->adc_ms > 15 || !d->io.i2c_read_reg(addr, 1, b, 2) ||
            (((uint16_t)b[0] << 8 | b[1]) & 0x7fffU) != (cfg & 0x7fffU)) {
            adc_next(d, now, false);
            return;
        }
        if ((b[0] & 0x80) != 0)
            d->adc_phase = 2;
        break;
    default: {
        if (!d->io.i2c_read_reg(addr, 0, b, 2)) {
            adc_next(d, now, false);
            return;
        }
        int code = ((int)b[0] << 4) | (b[1] >> 4);
        if (code >= 2048)
            code -= 4096;
        devices_adc_sample_t *s = &d->adc[d->adc_channel];
        devices_adc_cal_t cal = d->config.adc_cal[d->adc_channel];
        s->raw = (int16_t)code;
        s->stamp_ms = now;
        s->raw_valid = true;
        int64_t scaled = (int64_t)(code - (int)cal.raw_zero) * cal.units_per_kcount / 1000;
        s->valid = cal.units_per_kcount != 0 && scaled >= INT32_MIN && scaled <= INT32_MAX &&
                   code != 2047 && code != -2048;
        s->scaled = s->valid ? (int32_t)scaled : 0;
        adc_next(d, now, true);
        break;
    }
    }
}

void devices_step(devices_t *d, uint32_t now, bool home, bool allowed)
{
    if (d->feedback.error_valid && now - d->feedback.error_ms > FEEDBACK_MAX_MS)
        d->feedback.error_valid = false;
    if (d->feedback.valid && now - d->feedback.status_ms > FEEDBACK_MAX_MS)
        d->feedback.valid = d->feedback.current_ma_valid = false;
    if (d->config.servo_enabled && servo_bus_available(d))
        servo_step(d, now, home, allowed);
    if (d->config.ads_enabled) {
        for (unsigned i = 0; i < 4; ++i)
            if (now - d->adc[i].stamp_ms > ADC_MAX_MS)
                d->adc[i].valid = d->adc[i].raw_valid = false;
        adc_step(d, now);
    }
}
