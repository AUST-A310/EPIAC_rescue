#include "rescue/control.h"
#include <math.h>

static float limit(float value, float low, float high)
{
    return fminf(high, fmaxf(low, value));
}

bool drive_cal_valid(const drive_cal_t *c)
{
    for (unsigned i = 0; i < 2; ++i) {
        if (!(c->circumference_mm[i] >= 80 && c->circumference_mm[i] <= 400) ||
            c->counts_per_turn[i] < 64 || c->counts_per_turn[i] > 100000)
            return false;
    }
    return (!c->low_progress_timeout_ms || (c->low_progress_timeout_ms >= 250 && c->low_progress_timeout_ms <= 10000)) &&
           c->kp >= 0 && c->kp <= 10 && c->ki >= 0 && c->ki <= 100 && c->feedforward >= 0 &&
           c->feedforward <= 10 && c->accel_mm_s2 >= 10 && c->accel_mm_s2 <= 2000 &&
           c->max_mm_s > 0 && c->max_mm_s <= 300 && c->max_permille > 0 && c->max_permille <= 1000;
}

void drive_init(drive_t *d, uint32_t now, uint16_t left, uint16_t right)
{
    *d = (drive_t){.raw = {left, right}, .last_ms = now, .initialized = true};
}

void drive_stop(drive_t *d)
{
    for (unsigned i = 0; i < 2; ++i) {
        d->requested[i] = d->output[i] = 0;
        d->integral[i] = d->reference[i] = 0;
        d->expected_counts[i] = 0;
        d->progress_counts[i] = d->progress_ms[i] = 0;
        d->stalled_ms[i] = d->backward_ms[i] = 0;
    }
}

static drive_result_t regulate(drive_t *d, const drive_cal_t *c, unsigned i, unsigned ms, int delta)
{
    if (!d->requested[i]) {
        d->expected_counts[i] = 0;
        d->progress_counts[i] = d->progress_ms[i] = 0;
        d->reference[i] = d->integral[i] = 0;
        d->output[i] = 0;
        d->stalled_ms[i] = d->backward_ms[i] = 0;
        return DRIVE_OK;
    }
    const float dt = ms * 0.001f;
    const float step = c->accel_mm_s2 * dt;
    const float previous = d->reference[i];
    d->reference[i] += limit(d->requested[i] - previous, -step, step);
    if (previous * d->reference[i] <= 0)
        d->integral[i] = 0;
    const float ref = d->reference[i];
    const float low = ref < 0 ? -(float)c->max_permille : 0;
    const float high = ref > 0 ? c->max_permille : 0;
    const float error = ref - d->speed[i];
    const float base = c->feedforward * ref + c->kp * error;
    const float next_i =
        limit(d->integral[i] + c->ki * error * dt, -(float)c->max_permille, c->max_permille);
    if ((base + next_i <= high || error < 0) && (base + next_i >= low || error > 0))
        d->integral[i] = next_i;
    d->output[i] = (int16_t)limit(base + d->integral[i], low, high);
    /* At a small sustained target even full integral effort can fall below the normal
     * stall threshold. Measure signed encoder progress over a commissioned time window;
     * a direction change or a stopped axis starts a fresh window. */
    if (c->low_progress_timeout_ms && fabsf(ref) >= 1 &&
        ref * previous > 0 && ref * d->requested[i] > 0) {
        if (d->progress_ms[i] < c->low_progress_timeout_ms)
            d->progress_ms[i] += ms;
        d->expected_counts[i] += fabsf(ref) * dt * c->counts_per_turn[i] / c->circumference_mm[i];
        d->progress_counts[i] += ref > 0 ? delta : -delta;
        /* Coarse encoders can legitimately produce zero ticks in one short interval.
         * Wait for four expected counts to distinguish a fault from quantization. */
        if (d->progress_ms[i] >= c->low_progress_timeout_ms && d->expected_counts[i] >= 4.0f) {
            const float minimum = fmaxf(1.0f, d->expected_counts[i] * 0.10f);
            if (d->progress_counts[i] < minimum)
                return d->progress_counts[i] < -minimum ? DRIVE_REVERSED : DRIVE_STALL;
            d->expected_counts[i] = 0;
            d->progress_counts[i] = d->progress_ms[i] = 0;
        }
    } else {
        d->expected_counts[i] = 0;
        d->progress_counts[i] = d->progress_ms[i] = 0;
    }
    const bool effort = fabsf(ref) >= 35 && fabsf((float)d->output[i]) >= 60;
    d->stalled_ms[i] = effort && fabsf(d->speed[i]) < 5 ? d->stalled_ms[i] + ms : 0;
    d->backward_ms[i] =
        effort && ref * d->speed[i] < 0 && fabsf(d->speed[i]) > 15 ? d->backward_ms[i] + ms : 0;
    if (d->stalled_ms[i] >= 450)
        return DRIVE_STALL;
    if (d->backward_ms[i] >= 180)
        return DRIVE_REVERSED;
    return DRIVE_OK;
}

drive_result_t drive_update(drive_t *d, const drive_cal_t *c, uint32_t now, uint16_t left,
                            uint16_t right, bool enabled)
{
    const uint16_t raw[2] = {left, right};
    const uint32_t ms = now - d->last_ms;
    if (!d->initialized || ms == 0 || ms > 30) {
        /* Preserve odometry history but do not integrate an ambiguous gap. */
        d->raw[0] = left;
        d->raw[1] = right;
        d->last_ms = now;
        d->measured = false;
        drive_stop(d);
        return DRIVE_TIMING;
    }
    int delta[2];
    float speed[2];
    for (unsigned i = 0; i < 2; ++i) {
        const unsigned diff = (uint16_t)(raw[i] - d->raw[i]);
        const int signed_diff = diff < 32768u ? (int)diff : (int)diff - 65536;
        delta[i] = i == 0 ? -signed_diff : signed_diff;
        speed[i] = delta[i] * c->circumference_mm[i] * 1000 / (ms * (float)c->counts_per_turn[i]);
    }
    d->raw[0] = left;
    d->raw[1] = right;
    d->last_ms = now;
    if (fabsf(speed[0]) > 1600 || fabsf(speed[1]) > 1600) {
        drive_stop(d);
        d->measured = false;
        return DRIVE_ENCODER;
    }
    d->measured = true;
    if (!enabled)
        drive_stop(d);
    for (unsigned i = 0; i < 2; ++i) {
        d->accumulated[i] += (uint32_t)delta[i];
        d->speed[i] += ms / (30.0f + ms) * (speed[i] - d->speed[i]);
    }
    if (enabled) {
        for (unsigned i = 0; i < 2; ++i) {
            drive_result_t result = regulate(d, c, i, ms, delta[i]);
            if (result != DRIVE_OK) {
                drive_stop(d);
                return result;
            }
        }
    }
    return DRIVE_OK;
}
