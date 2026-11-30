#include "rescue/app.h"

#include <math.h>
#include <string.h>

enum {
    CONTROL_MS = 10,
    STATUS_MS = 40,
    MAX_LEASE_MS = 150,
    MATCH_MS = 180000,
    IMU_MAX_AGE_MS = 70
};

static bool battery_configured(const battery_cal_t *b)
{
    return b->raw_low || b->raw_high || b->mv_low || b->mv_high || b->cutoff_mv;
}

static bool field_profile(const app_config_t *c)
{
    return c->mode == PROFILE_REHEARSAL || c->mode == PROFILE_MATCH;
}

bool app_config_valid(const app_config_t *c)
{
    if (!drive_cal_valid(&c->drive) || !devices_config_valid(&c->devices) ||
        (c->devices.servo_observe_only && c->allow_motion) ||
        !board_config_valid(c->board) ||
        c->board.servo_present != c->devices.servo_enabled ||
        c->board.i2c_present != c->devices.ads_enabled)
        return false;
    const uint8_t unset[32] = {0};
    if (c->mode > PROFILE_MATCH ||
        (field_profile(c) && (!c->allow_motion || !memcmp(c->profile_digest, unset, sizeof unset) ||
         c->board.servo_present != (c->mode == PROFILE_MATCH) || !c->drive.low_progress_timeout_ms)) ||
        (c->mode == PROFILE_RAISED && c->board.servo_present) ||
        (c->mode == PROFILE_DIAGNOSTIC && c->allow_motion))
        return false;
    if (c->board.guide_pwm) {
        if (c->mode != PROFILE_RAISED || c->allow_motion ||
            c->guide_min_us < BOARD_GUIDE_MIN_US || c->guide_max_us > BOARD_GUIDE_MAX_US ||
            c->guide_min_us >= c->guide_max_us)
            return false;
    } else if (c->guide_min_us || c->guide_max_us)
        return false;
    const battery_cal_t *b = &c->battery;
    return !battery_configured(b) ||
           (b->raw_high <= 4095 && b->raw_high > b->raw_low && b->mv_high > b->mv_low &&
            b->mv_high <= 30000 && b->cutoff_mv <= b->mv_high);
}

static void stop(rescue_app_t *a, enum stop_reason reason, uint32_t now)
{
    board_drive_off();
    board_guide_off();
    a->guide_active = false;
    drive_stop(&a->drive);
    a->push_active = false;
    a->vision_seen = false;
    if (a->state == MATCH_RUNNING) {
        a->elapsed = now - a->started;
        a->state = MATCH_STOPPED;
        a->reason = reason;
    }
    a->key_armed = false;
}

static bool healthy_imu(const rescue_app_t *a, uint32_t now)
{
    return a->gyro_samples >= 100 && a->gyro_seen && a->accel_seen &&
           now - a->gyro_ms <= IMU_MAX_AGE_MS && now - a->accel_ms <= IMU_MAX_AGE_MS;
}

static void sample_imu(rescue_app_t *a, uint32_t now)
{
    const board_imu_t imu = board_imu_read();
    float accel_sq = 0, gyro_sq = 0;
    for (unsigned i = 0; i < 3; ++i) {
        accel_sq += imu.accel_m_s2[i] * imu.accel_m_s2[i];
        gyro_sq += imu.gyro_rad_s[i] * imu.gyro_rad_s[i];
    }
    if (imu.accel_valid && isfinite(accel_sq)) {
        memcpy(a->accel, imu.accel_m_s2, sizeof a->accel);
        a->accel_seen = true;
        a->accel_ms = now;
    }
    if (imu.gyro_valid && isfinite(gyro_sq)) {
        memcpy(a->gyro_raw, imu.gyro_rad_s, sizeof a->gyro_raw);
        a->gyro_ms = now;
        a->gyro_seen = true;
        if (a->gyro_samples < 100) {
            const float gravity_sq =
                a->accel[0] * a->accel[0] + a->accel[1] * a->accel[1] + a->accel[2] * a->accel[2];
            if (gyro_sq < 0.01f && fabsf(a->drive.speed[0]) < 3 && fabsf(a->drive.speed[1]) < 3 &&
                a->accel_seen && now - a->accel_ms <= IMU_MAX_AGE_MS && gravity_sq > 75 &&
                gravity_sq < 120) {
                a->gyro_sum += imu.gyro_rad_s[2];
                if (++a->gyro_samples == 100)
                    a->gyro_bias = a->gyro_sum / 100;
            } else {
                a->gyro_sum = 0;
                a->gyro_samples = 0;
            }
        }
        a->gyro_z = imu.gyro_rad_s[2] - a->gyro_bias;
    }
}

static void sample_battery(rescue_app_t *a, uint32_t now)
{
    a->battery_ms = now;
    a->battery_raw_valid = board_battery_raw(&a->battery_raw);
    a->battery_valid = false;
    const battery_cal_t *b = &a->cfg->battery;
    if ((a->faults & FAULT_CONFIG) || !a->battery_raw_valid || !battery_configured(b))
        return;
    int32_t mv = b->mv_low + ((int32_t)a->battery_raw - b->raw_low) * (b->mv_high - b->mv_low) /
                                 (b->raw_high - b->raw_low);
    if (mv >= 0 && mv <= 30000 && a->battery_raw < 4095) {
        a->battery_mv = (uint16_t)mv;
        a->battery_valid = true;
    }
}

static bool battery_ok(const rescue_app_t *a)
{
    return !a->cfg->battery.cutoff_mv ||
           (a->battery_valid && a->battery_mv >= a->cfg->battery.cutoff_mv);
}

void app_init(rescue_app_t *a, const app_config_t *c)
{
    *a = (rescue_app_t){.cfg = c};
    const bool valid = app_config_valid(c);
    board_config_t safe = {.driver = BOARD_TB6612};
    /* Invalid profiles use their selected bridge wiring when possible, with auxiliaries off. */
    if (c->board.driver == BOARD_DRV8874)
        safe.driver = BOARD_DRV8874;
    else
        safe.compact_tb6612 = c->board.compact_tb6612;
    if (!board_init(valid ? c->board : safe))
        a->faults |= FAULT_BOARD;
    if (!valid)
        a->faults |= FAULT_CONFIG;
    board_drive_off();
    if (a->faults & FAULT_BOARD)
        return; /* Timers and DWT may be unavailable. */
    a->last_status = a->last_tick = a->key_since = board_millis();
    a->key_stable = a->key_raw = board_key_pressed();
    uint16_t left, right;
    board_encoder_raw(&left, &right);
    drive_init(&a->drive, a->last_tick, left, right);
    const devices_io_t io = {board_servo_write, board_servo_read, board_i2c_write,
                             board_i2c_read_reg};
    const devices_config_t none = {0};
    devices_init(&a->devices, valid ? &c->devices : &none, &io);
    if (a->devices.fault)
        a->faults |= FAULT_PUSHER;
    sample_battery(a, a->last_tick);
    a->state = MATCH_LOCKED;
}

static uint32_t capabilities(const rescue_app_t *a)
{
    const devices_config_t *d = &a->cfg->devices;
    return RL_CAP_IDENTITY | RL_CAP_CONTROL_FEEDBACK | 1u | (a->cfg->board.driver == BOARD_TB6612 ? 2u : 4u) |
           (a->gyro_seen ? 8u : 0) | (a->accel_seen ? 16u : 0) |
           (battery_configured(&a->cfg->battery) ? 32u : 0) |
           (d->ads_enabled && d->adc_cal[0].units_per_kcount && d->adc_cal[1].units_per_kcount
                ? 64u
                : 0) |
           (d->servo_enabled ? 128u | 256u : 0) | (d->ads_enabled ? 512u : 0) |
           (a->cfg->allow_motion && !(a->faults & FAULT_CONFIG) ? 1024u : 0) |
           (a->cfg->board.compact_tb6612 ? RL_CAP_COMPACT_TB6612 : 0) |
           (a->cfg->board.guide_pwm && !(a->faults & FAULT_CONFIG) ? RL_CAP_GUIDE_PWM : 0);
}

static int16_t as_i16(float x)
{
    return (int16_t)fminf(INT16_MAX, fmaxf(INT16_MIN, x));
}

static void transmit(rescue_app_t *a, const rl_frame_t *f)
{
    uint8_t wire[RL_WIRE_MAX];
    const size_t n = rl_encode(f, wire, sizeof wire);
    if (!n || !board_link_write(wire, n))
        ++a->tx_drops;
}

static void send_status(rescue_app_t *a, uint32_t now, uint16_t seq, uint8_t type)
{
    const devices_t *d = &a->devices;
    rl_status_t s = {.now_ms = now,
                     .elapsed_ms = a->state == MATCH_RUNNING ? now - a->started : a->elapsed,
                     .faults = a->faults,
                     .match_state = a->state,
                     .push_state = d->state,
                     .stop_reason = a->reason,
                     .gyro_z_mrad_s = as_i16(a->gyro_z * 1000),
                     .battery_mv = a->battery_mv,
                     .left_mm_s = as_i16(a->drive.speed[0]),
                     .right_mm_s = as_i16(a->drive.speed[1]),
                     .left_permille = a->drive.output[0],
                     .right_permille = a->drive.output[1],
                     .inputs = (uint8_t)(a->key_stable | (board_home_active() ? 2 : 0))};
    /* Convert the accumulated modulo counters to the signed wire representation bit-for-bit. */
    memcpy(&s.left_counts, &a->drive.accumulated[0], 4);
    memcpy(&s.right_counts, &a->drive.accumulated[1], 4);
    s.accel_x_mg = as_i16(a->accel[0] * 101.97162f);
    s.accel_y_mg = as_i16(a->accel[1] * 101.97162f);
    s.accel_z_mg = as_i16(a->accel[2] * 101.97162f);
    if (a->drive.measured)
        s.valid |= RL_V_ENCODERS;
    if (a->gyro_samples == 100 && now - a->gyro_ms <= IMU_MAX_AGE_MS)
        s.valid |= RL_V_GYRO;
    if (a->accel_seen && now - a->accel_ms <= IMU_MAX_AGE_MS)
        s.valid |= RL_V_ACCEL;
    if (a->battery_valid && now - a->battery_ms <= 100)
        s.valid |= RL_V_BATTERY;
    if (a->cfg->board.servo_present)
        s.valid |= RL_V_HOME;
    if (d->latched_servo_error || (d->feedback.error_valid && now - d->feedback.error_ms <= 100)) {
        s.push_error = d->latched_servo_error ? d->latched_servo_error : d->feedback.error;
        s.valid |= RL_V_PUSH_ERROR;
    }
    if (d->feedback.valid && now - d->feedback.status_ms <= 100) {
        if (d->feedback.position_ticks >= 0) {
            s.push_position = (uint16_t)d->feedback.position_ticks;
            s.valid |= RL_V_PUSH_POS;
        }
        if (d->feedback.current_ma_valid) {
            s.push_ma = as_i16((float)d->feedback.current_ma);
            s.valid |= RL_V_PUSH_CURRENT;
        }
    }
    if (d->adc[0].valid && now - d->adc[0].stamp_ms <= 100 && d->adc[0].scaled >= 0 &&
        d->adc[0].scaled <= UINT16_MAX) {
        s.left_ma = (uint16_t)d->adc[0].scaled;
        s.valid |= RL_V_LEFT_CURRENT;
    }
    if (d->adc[1].valid && now - d->adc[1].stamp_ms <= 100 && d->adc[1].scaled >= 0 &&
        d->adc[1].scaled <= UINT16_MAX) {
        s.right_ma = (uint16_t)d->adc[1].scaled;
        s.valid |= RL_V_RIGHT_CURRENT;
    }
    rl_frame_t out = {.session = a->session, .seq = seq};
    rl_pack_status(&out, &s);
    out.type = type; /* 0x83 periodic/legacy; 0x8a can only be a strict query reply. */
    transmit(a, &out);
}

static void send_diag(rescue_app_t *a, uint16_t seq)
{
    const devices_t *d = &a->devices;
    rl_frame_t f = {.type = RL_DIAG, .session = a->session, .seq = seq, .len = 36};
    rl_put_u32(f.payload, board_reset_flags());
    rl_put_u32(f.payload + 4, board_link_errors());
    rl_put_u32(f.payload + 8, a->bad_frames);
    rl_put_u32(f.payload + 12, a->tx_drops);
    rl_put_u16(f.payload + 16, a->battery_raw);
    const uint32_t now = board_millis();
    uint8_t bits = a->battery_raw_valid && now - a->battery_ms <= 100;
    for (unsigned i = 0; i < 4; ++i) {
        rl_put_i16(f.payload + 18 + i * 2, d->adc[i].raw);
        if (d->adc[i].raw_valid && now - d->adc[i].stamp_ms <= 100)
            bits |= (uint8_t)(2u << i);
        if (i >= 2 && d->adc[i].valid && now - d->adc[i].stamp_ms <= 100 && d->adc[i].scaled >= 0 &&
            d->adc[i].scaled <= UINT16_MAX) {
            rl_put_u16(f.payload + 26 + (i - 2) * 2, (uint16_t)d->adc[i].scaled);
            bits |= (uint8_t)(32u << (i - 2));
        }
    }
    f.payload[30] = d->fault;
    f.payload[31] = bits | (d->torque_off_confirmed ? 128 : 0);
    rl_put_i16(f.payload + 32, d->feedback.current_raw);
    f.payload[34] =
        (uint8_t)(d->homed | (d->feedback.valid && now - d->feedback.status_ms <= 100 ? 2 : 0));
    f.payload[35] = d->state;
    transmit(a, &f);
}

static void send_device(rescue_app_t *a, uint32_t now, uint16_t seq)
{
    const devices_t *d = &a->devices;
    const uint32_t age = now - d->feedback.status_ms;
    const bool fresh = d->feedback.valid && age <= 100;
    rl_frame_t out = {.type = RL_DEVICE, .session = a->session, .seq = seq, .len = 20};
    rl_put_u32(out.payload, now);
    rl_put_u32(out.payload + 4, board_servo_errors());
    rl_put_u16(out.payload + 8, d->observed_model);
    out.payload[10] = d->observed_mode;
    out.payload[11] = d->model_seen | (d->mode_seen ? 2 : 0) | (fresh ? 4 : 0) |
                      (d->config.servo_observe_only ? 8 : 0);
    rl_put_i16(out.payload + 12, d->feedback.load_permille);
    out.payload[14] = d->feedback.voltage_decivolts;
    out.payload[15] = d->feedback.temperature_c;
    rl_put_u16(out.payload + 16, fresh ? (uint16_t)age : UINT16_MAX);
    rl_put_i16(out.payload + 18, d->feedback.current_raw);
    transmit(a, &out);
}

static void send_aux(rescue_app_t *a, uint32_t now, uint16_t seq)
{
    rl_frame_t f = {.type = RL_AUX, .session = a->session, .seq = seq, .len = 22};
    const uint32_t mag_age = now - a->aux.magnetic_requested_ms;
    const bool mag_ok = a->aux.magnetic_valid && mag_age <= 150;
    const bool temp_ok = a->aux.temperature_valid && now - a->aux_ms <= 100;
    uint16_t valid = (a->gyro_seen && now - a->gyro_ms <= IMU_MAX_AGE_MS) ? 1 : 0;
    rl_put_u32(f.payload, now);
    rl_put_u16(f.payload + 4, valid | (mag_ok ? 2 : 0) | (temp_ok ? 4 : 0));
    for (unsigned i = 0; i < 3; ++i) {
        rl_put_i16(f.payload + 6 + 2 * i, as_i16(a->gyro_raw[i] * 1000));
        rl_put_i16(f.payload + 12 + 2 * i, as_i16(a->aux.magnetic_uT[i] * 10));
    }
    rl_put_i16(f.payload + 18, as_i16(a->aux.temperature_c * 100));
    rl_put_u16(f.payload + 20, mag_ok ? (uint16_t)mag_age : UINT16_MAX);
    transmit(a, &f);
}

/* Release acknowledgement, a fresh position and the independent switch must agree
 * before the base can move. This permits recovery by homing while the base is still. */
static bool pusher_stowed(const rescue_app_t *a, uint32_t now)
{
    if (!a->cfg->devices.servo_enabled)
        return true;
    return devices_is_stowed(&a->devices, board_home_active(), now);
}

/** Physical profile as loaded on this board; skip conversion of invalid floating-point
 * profiles (including NaN and infinity). Distances and acceleration have micrometre resolution. */
static void send_profile(rescue_app_t *a, uint16_t seq)
{
    const app_config_t *cfg = a->cfg;
    const devices_config_t *d = &cfg->devices;
    rl_frame_t out = {
        .type = RL_PROFILE, .session = a->session, .seq = seq, .len = RL_PROFILE_BYTES};
    uint8_t *p = out.payload;
    const bool valid = !(a->faults & FAULT_CONFIG);
    if (valid) {
        rl_put_u16(p, cfg->drive.max_mm_s);
        rl_put_u16(p + 2, cfg->drive.max_permille);
        rl_put_u32(p + 4, (uint32_t)lroundf(cfg->drive.accel_mm_s2 * 1000.0f));
        rl_put_u32(p + 8, (uint32_t)lroundf(cfg->drive.circumference_mm[0] * 1000.0f));
        rl_put_u32(p + 12, (uint32_t)lroundf(cfg->drive.circumference_mm[1] * 1000.0f));
        rl_put_u32(p + 16, cfg->drive.counts_per_turn[0]);
        rl_put_u32(p + 20, cfg->drive.counts_per_turn[1]);
        if (d->servo_enabled && !d->servo_observe_only) {
            rl_put_u16(p + 24, d->home_ticks);
            rl_put_u16(p + 26, d->end_ticks);
            rl_put_u16(p + 28, d->tolerance_ticks);
            p[40] |= RL_P_STROKE;
        }
        rl_put_u16(p + 30, cfg->battery.cutoff_mv);
        p[40] |= RL_P_VALID;
    }
    rl_put_u32(p + 32, MATCH_MS);
    rl_put_u16(p + 36, CONTROL_MS);
    rl_put_u16(p + 38, STATUS_MS);
    if (d->servo_enabled)
        p[40] |= RL_P_SERVO;
    if (d->servo_observe_only)
        p[40] |= RL_P_OBSERVE_ONLY;
    transmit(a, &out);
}

/** A query-only snapshot. Publish each sample together with its acquisition time. While a
 * target is held, only its first successful request identifies the operation; renewals keep
 * that sequence. Fresh switches/position must still confirm a HOLD before reporting arrival. */
static void send_feedback(rescue_app_t *a, uint32_t now, uint16_t seq)
{
    const devices_t *d = &a->devices;
    rl_frame_t out = {
        .type = RL_FEEDBACK, .session = a->session, .seq = seq, .len = RL_FEEDBACK_BYTES};
    uint8_t *p = out.payload;
    uint16_t flags = 0;
    rl_put_u32(p, now);
    if (a->drive.measured) {
        flags |= RL_F_ENCODERS;
        rl_put_u32(p + 4, a->drive.last_ms);
        rl_put_u32(p + 34, a->drive.accumulated[0]);
        rl_put_u32(p + 38, a->drive.accumulated[1]);
        rl_put_i16(p + 42, as_i16(a->drive.speed[0]));
        rl_put_i16(p + 44, as_i16(a->drive.speed[1]));
    }
    if (a->gyro_seen && a->gyro_samples == 100 && now - a->gyro_ms <= IMU_MAX_AGE_MS) {
        flags |= RL_F_GYRO;
        rl_put_u32(p + 8, a->gyro_ms);
        rl_put_i16(p + 46, as_i16(a->gyro_z * 1000.0f));
    }
    if (a->accel_seen && now - a->accel_ms <= IMU_MAX_AGE_MS) {
        flags |= RL_F_ACCEL;
        rl_put_u32(p + 12, a->accel_ms);
        for (unsigned i = 0; i < 3; ++i)
            rl_put_i16(p + 48 + 2 * i, as_i16(a->accel[i] * 101.97162f));
    }
    if (a->seq_seen) {
        flags |= RL_F_LAST_ACTION;
        rl_put_u16(p + 18, a->last_seq);
        p[20] = a->last_action_kind;
    }
    rl_put_i16(p + 21, a->drive.requested[0]);
    rl_put_i16(p + 23, a->drive.requested[1]);
    const bool wheel_lease =
        a->state == MATCH_RUNNING && rl_deadline_valid(now, a->wheels_until, MAX_LEASE_MS);
    if (wheel_lease) {
        flags |= RL_F_WHEEL_LEASE;
        rl_put_u16(p + 30, (uint16_t)(a->wheels_until - now));
    }
    const bool home_now = a->cfg->devices.servo_enabled && board_home_active();
    const bool stowed = a->cfg->devices.servo_enabled && devices_is_stowed(d, home_now, now);
    if (stowed)
        flags |= RL_F_STOWED;
    if (wheel_lease && !a->faults && !a->push_active && (!a->cfg->devices.servo_enabled || stowed))
        flags |= RL_F_CAN_DRIVE;
    if (d->homed)
        flags |= RL_F_HOMED;
    if (d->torque_off_confirmed && now - d->torque_checked_ms <= 300)
        flags |= RL_F_TORQUE_OFF;
    const bool position_ok =
        d->feedback.valid && now - d->feedback.status_ms <= 100 && d->feedback.position_ticks >= 0;
    if (position_ok) {
        flags |= RL_F_PUSH_POSITION;
        rl_put_u32(p + 54, d->feedback.status_ms);
        rl_put_u16(p + 58, (uint16_t)d->feedback.position_ticks);
    }
    if (a->push_active && rl_deadline_valid(now, a->push_until, MAX_LEASE_MS)) {
        flags |= RL_F_PUSH_LEASE;
        p[25] = a->push_action;
        rl_put_u16(p + 26, a->push_position);
        rl_put_u16(p + 28, a->push_started_seq);
        rl_put_u16(p + 32, (uint16_t)(a->push_until - now));
        const int error = (int)d->feedback.position_ticks - d->goal;
        const int tol = d->config.tolerance_ticks;
        if (d->state == DEV_HOLD && d->fault == DEV_OK && d->homed && position_ok &&
            error >= -tol && error <= tol &&
            (d->goal != d->config.home_ticks || (d->home_stable && home_now)))
            flags |= RL_F_AT_TARGET;
    }
    rl_put_u16(p + 16, flags);
    transmit(a, &out);
}

static void ack(rescue_app_t *a, const rl_frame_t *f, enum rl_result code)
{
    rl_frame_t reply = {.type = RL_ACK,
                        .session = a->session,
                        .seq = f->seq,
                        .len = 2,
                        .payload = {f->type, (uint8_t)code}};
    transmit(a, &reply);
}

static void end_setup(rescue_app_t *a)
{
    board_guide_off();
    a->guide_active = false;
    a->push_active = false;
    a->vision_seen = false;
    a->state = MATCH_LOCKED;
    a->key_armed = false;
    board_drive_off();
}

static enum rl_result motion_request(rescue_app_t *a, const rl_frame_t *f, uint32_t now)
{
    if (a->state != MATCH_RUNNING && a->state != MATCH_SETUP)
        return RL_STATE;
    if (!rl_deadline_valid(now, f->deadline_ms, MAX_LEASE_MS))
        return RL_EXPIRED;
    if (a->seq_seen && !rl_seq_newer(f->seq, a->last_seq))
        return RL_SEQUENCE;
    if (a->faults)
        return RL_FAULT;

    if (f->type == RL_GUIDE_PWM) {
        if (!a->cfg->board.guide_pwm)
            return RL_UNAVAILABLE;
        if (a->state != MATCH_SETUP)
            return RL_STATE;
        const uint16_t pulse_us = rl_get_u16(f->payload);
        if (!pulse_us) {
            end_setup(a);
        } else {
            if (pulse_us < a->cfg->guide_min_us || pulse_us > a->cfg->guide_max_us)
                return RL_RANGE;
            if (!board_guide_until(pulse_us, f->deadline_ms))
                return RL_STATE;
            a->guide_active = true;
            a->guide_until = f->deadline_ms;
        }
    } else if (f->type == RL_WHEELS) {
        const int16_t left = rl_get_i16(f->payload), right = rl_get_i16(f->payload + 2);
        const int max = a->cfg->drive.max_mm_s;
        if (a->state != MATCH_RUNNING)
            return RL_STATE;
        if (left < -max || left > max || right < -max || right > max)
            return RL_RANGE;
        if ((left || right) && (a->push_active || !pusher_stowed(a, now)))
            return RL_STATE;
        a->drive.requested[0] = left;
        a->drive.requested[1] = right;
        a->wheels_until = f->deadline_ms;
        if (!left && !right) {
            board_drive_off();
            drive_stop(&a->drive);
        }
    } else {
        if (!a->cfg->devices.servo_enabled)
            return RL_UNAVAILABLE;
        const uint8_t op = f->payload[0];
        const uint16_t extent = rl_get_u16(f->payload + 1);
        if (op > RL_POSITION || extent > 1000 || (op != RL_POSITION && extent))
            return RL_RANGE;
        if (a->state == MATCH_SETUP && op == RL_POSITION)
            return RL_STATE;
        if (op != RL_RELEASE && (a->drive.requested[0] || a->drive.requested[1] ||
                                 fabsf(a->drive.speed[0]) > 15 || fabsf(a->drive.speed[1]) > 15))
            return RL_STATE;
        if (op == RL_RELEASE) {
            (void)devices_command(&a->devices, DEV_RELEASE, 0, now);
            a->push_active = false;
            if (a->state == MATCH_SETUP)
                end_setup(a);
        } else {
            const bool renewal =
                a->push_active && a->push_action == op && a->push_position == extent;
            if (!renewal) {
                /* Grant this device transaction only after local and wire interlocks passed. */
                devices_step(&a->devices, now, board_home_active(), true);
                if (!devices_command(&a->devices, op == RL_HOME ? DEV_HOME : DEV_POSITION, extent,
                                     now))
                    return a->devices.fault ? RL_FAULT : RL_STATE;
                a->push_started_seq = f->seq;
            }
            a->push_active = true;
            a->push_until = f->deadline_ms;
            a->push_action = op;
            a->push_position = extent;
        }
    }
    a->seq_seen = true;
    a->last_seq = f->seq;
    a->last_action_kind = f->type;
    return RL_OK;
}

#ifdef RESCUE_SOURCE_HEADER
#include "rescue_source_id.h"
#else
#define RESCUE_SOURCE_BYTES {0}
#endif
static void send_identity(rescue_app_t *a, uint16_t seq)
{
    static const uint8_t revision[20] = RESCUE_SOURCE_BYTES;
    rl_frame_t out = {.type = RL_IDENTITY, .session = a->session, .seq = seq, .len = RL_IDENTITY_BYTES};
    out.payload[0] = 1; /* identity schema */
    out.payload[1] = (uint8_t)a->cfg->mode;
    memcpy(out.payload + 2, a->cfg->profile_digest, 32);
    memcpy(out.payload + 34, revision, 20);
    transmit(a, &out);
}

static void receive(rescue_app_t *a, const rl_frame_t *f, uint32_t now)
{
    if (f->type == RL_STOP && f->deadline_ms == 0) {
        stop(a, STOP_REMOTE, now);
        if (a->state == MATCH_SETUP)
            end_setup(a);
        ack(a, f, RL_OK);
        return;
    }
    if (f->type == RL_HELLO && !f->session && !f->deadline_ms) {
        const uint32_t nonce = rl_get_u32(f->payload);
        if (!nonce) {
            ack(a, f, RL_RANGE);
            return;
        }
        if (!a->session || nonce != a->nonce) {
            if (a->state == MATCH_RUNNING)
                stop(a, STOP_LEASE, now);
            if (a->state == MATCH_SETUP)
                end_setup(a);
            uint32_t fresh;
            if (!board_random_u32(&fresh) || !fresh || fresh == a->session) {
                a->faults |= FAULT_RNG;
                a->session = 0;
                ack(a, f, RL_FAULT);
                return;
            }
            a->session = fresh;
            a->nonce = nonce;
            a->vision_seen = false;
            a->seq_seen = false;
            a->key_armed = false;
        }
        rl_frame_t out = {.type = RL_WELCOME, .session = a->session, .seq = f->seq, .len = 10};
        rl_put_u32(out.payload, nonce);
        rl_put_u32(out.payload + 4, capabilities(a));
        rl_put_u16(out.payload + 8, MAX_LEASE_MS);
        transmit(a, &out);
        return;
    }
    /* Reply only to requests. An electrical TX/RX loopback must not amplify replies. */
    if (f->type >= 0x80)
        return;
    if (!a->session || f->session != a->session) {
        ack(a, f, RL_SESSION);
        return;
    }
    if (f->type == RL_VISION_READY) {
        enum rl_result result = RL_OK;
        if (!field_profile(a->cfg))
            result = RL_UNAVAILABLE;
        else if (a->state == MATCH_RUNNING || a->state == MATCH_SETUP)
            result = RL_OK; /* The physical release may precede its asynchronous status packet. */
        else if (a->state != MATCH_READY && a->state != MATCH_LOCKED)
            result = RL_STATE;
        else if (!rl_deadline_valid(now, f->deadline_ms, MAX_LEASE_MS))
            result = RL_EXPIRED;
        else if (a->vision_seen && !rl_seq_newer(f->seq, a->vision_seq))
            result = RL_SEQUENCE;
        else {
            a->vision_seen = true;
            a->vision_seq = f->seq;
            a->vision_until = f->deadline_ms;
        }
        ack(a, f, result);
        return;
    }
    if (f->type == RL_WHEELS || f->type == RL_PUSH || f->type == RL_GUIDE_PWM) {
        ack(a, f, motion_request(a, f, now));
        return;
    }
    if (f->deadline_ms) {
        ack(a, f, RL_RANGE);
        return;
    }
    if (f->type == RL_IDENTITY_QUERY)
        send_identity(a, f->seq);
    else if (f->type == RL_STATE_QUERY)
        send_status(a, now, f->seq, RL_STATUS);
    else if (f->type == RL_STATUS_QUERY)
        send_status(a, now, f->seq, RL_STATUS_REPLY);
    else if (f->type == RL_DIAG_QUERY)
        send_diag(a, f->seq);
    else if (f->type == RL_DEVICE_QUERY)
        send_device(a, now, f->seq);
    else if (f->type == RL_AUX_QUERY)
        send_aux(a, now, f->seq);
    else if (f->type == RL_PROFILE_QUERY)
        send_profile(a, f->seq);
    else if (f->type == RL_FEEDBACK_QUERY)
        send_feedback(a, now, f->seq);
    else if (f->type == RL_SYNC) {
        rl_frame_t out = {.type = RL_SYNC_REPLY, .session = a->session, .seq = f->seq, .len = 12};
        memcpy(out.payload, f->payload, 4);
        rl_put_u32(out.payload + 4, now);
        rl_put_u32(out.payload + 8, board_millis());
        transmit(a, &out);
    }
}

static void interlock(rescue_app_t *a, uint32_t now)
{
    const bool key = board_key_pressed();
    if (board_bridge_faults())
        a->faults |= FAULT_BRIDGE;
    if (a->devices.fault)
        a->faults |= FAULT_PUSHER;
    const uint32_t servo_errors = board_servo_errors();
    if (servo_errors != a->last_servo_errors && a->push_active)
        a->faults |= FAULT_PUSHER;
    a->last_servo_errors = servo_errors;
    const uint32_t errors = board_link_errors();
    if (errors != a->last_uart_errors) {
        a->parser = (rl_parser_t){.discard = true};
        if (a->state == MATCH_RUNNING || a->state == MATCH_SETUP)
            a->faults |= FAULT_LINK;
        a->last_uart_errors = errors;
    }
    if (a->state == MATCH_RUNNING) {
        if (key)
            stop(a, STOP_KEY, now);
        else if (now - a->started >= MATCH_MS)
            stop(a, STOP_TIME, now);
        else if (!rl_deadline_valid(now, a->wheels_until, MAX_LEASE_MS) ||
                 (a->push_active && !rl_deadline_valid(now, a->push_until, MAX_LEASE_MS)))
            stop(a, STOP_LEASE, now);
        else {
            if (!healthy_imu(a, now))
                a->faults |= FAULT_IMU;
            if (!battery_ok(a))
                a->faults |= FAULT_BATTERY;
            if ((a->drive.requested[0] || a->drive.requested[1]) && !pusher_stowed(a, now))
                a->faults |= FAULT_PUSHER;
            if (board_drive_tripped())
                a->faults |= FAULT_BRIDGE;
            if (a->faults)
                stop(a, STOP_FAULT, now);
        }
    } else if (a->state == MATCH_SETUP) {
        if (key || a->faults || !battery_ok(a) || now - a->setup_started >= 15000 ||
            (a->push_active && !rl_deadline_valid(now, a->push_until, MAX_LEASE_MS)) ||
            (a->guide_active && !rl_deadline_valid(now, a->guide_until, MAX_LEASE_MS)))
            end_setup(a);
    }
    if (a->state == MATCH_LOCKED || a->state == MATCH_READY) {
        const bool wheels_ready = a->cfg->allow_motion && a->drive.measured &&
                                  healthy_imu(a, now) &&
                                  (!a->cfg->devices.servo_enabled || a->devices.state == DEV_IDLE);
        const bool ready = a->session && !a->faults && battery_ok(a) &&
                           (wheels_ready || a->cfg->board.guide_pwm);
        a->state = ready ? MATCH_READY : MATCH_LOCKED;
        if (!ready)
            a->key_armed = false;
    }
    if (key != a->key_raw) {
        a->key_raw = key;
        a->key_since = now;
    }
    if (now - a->key_since < 25)
        return;
    if (key != a->key_stable) {
        a->key_stable = key;
        if (key) {
            a->key_pressed_at = now;
            a->key_armed = a->released && a->state == MATCH_READY;
            a->released = false;
        } else if (a->key_armed && a->state == MATCH_READY && board_drive_clear_trip()) {
            if (now - a->key_pressed_at >= 2000) {
                if (a->cfg->devices.servo_enabled || a->cfg->board.guide_pwm) {
                    a->state = MATCH_SETUP;
                    a->setup_started = now;
                }
            } else if (a->cfg->allow_motion &&
                       (!field_profile(a->cfg) ||
                        (a->vision_seen && rl_deadline_valid(now, a->vision_until, MAX_LEASE_MS) &&
                         pusher_stowed(a, now)))) {
                a->vision_seen = false;
                a->state = MATCH_RUNNING;
                a->started = now;
                a->wheels_until = now + MAX_LEASE_MS;
            }
            a->key_armed = false;
        }
    }
    if (!key)
        a->released = true;
}

void app_poll(rescue_app_t *a)
{
    if (a->faults & FAULT_BOARD) {
        board_drive_off();
        return;
    }
    uint32_t now = board_millis();
    interlock(a, now);
    if (now - a->last_tick >= CONTROL_MS) {
        const uint32_t dt = now - a->last_tick;
        a->last_tick = now;
        if (dt > 30 && a->state == MATCH_RUNNING) {
            a->faults |= FAULT_TIMING;
            stop(a, STOP_LATE, now);
        }
        uint16_t left, right;
        board_encoder_raw(&left, &right);
        if (!(a->faults & FAULT_CONFIG)) {
            const drive_result_t r = drive_update(&a->drive, &a->cfg->drive, now, left, right,
                                                  a->state == MATCH_RUNNING);
            if (r != DRIVE_OK && a->state == MATCH_RUNNING) {
                const uint32_t flags[] = {0, FAULT_TIMING, FAULT_ENCODER, FAULT_STALL,
                                          FAULT_REVERSE};
                a->faults |= flags[r];
                stop(a, STOP_FAULT, now);
            }
        }
        sample_imu(a, now);
        if (now - a->battery_ms >= 50) {
            sample_battery(a, now);
            a->aux = board_aux_read();
            a->aux_ms = now;
        }
        interlock(a, board_millis());
        now = board_millis();
        const uint32_t end = a->started + MATCH_MS;
        const uint32_t until = end - now < a->wheels_until - now ? end : a->wheels_until;
        if (a->state == MATCH_RUNNING &&
            !board_drive_until(a->drive.output[0], a->drive.output[1], until)) {
            if (board_key_pressed())
                stop(a, STOP_KEY, now);
            else {
                a->faults |= FAULT_BRIDGE;
                stop(a, STOP_FAULT, now);
            }
        }
    }
    for (unsigned n = 0; n < 96; ++n) {
        const int byte = board_link_read();
        if (byte < 0)
            break;
        rl_frame_t frame;
        const rl_parse_result_t result = rl_feed(&a->parser, (uint8_t)byte, &frame);
        if (result == RL_BAD)
            ++a->bad_frames;
        if (result == RL_FRAME) {
            now = board_millis();
            interlock(a, now);
            receive(a, &frame, now);
        }
    }
    now = board_millis();
    interlock(a, now);
    devices_step(&a->devices, now, board_home_active(),
                 (a->state == MATCH_RUNNING || a->state == MATCH_SETUP) && a->push_active);
    if (a->session && now - a->last_status >= STATUS_MS) {
        a->last_status = now;
        send_status(a, now, a->telemetry_seq++, RL_STATUS);
    }
    board_led(a->faults != 0, a->state == MATCH_RUNNING || a->state == MATCH_READY,
              a->state == MATCH_LOCKED || a->state == MATCH_SETUP);
    board_buzzer(a->state == MATCH_RUNNING && now - a->started < 80);
    board_watchdog_feed();
}
