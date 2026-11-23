#ifndef RESCUE_CONTROL_H
#define RESCUE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

/** All two-element arrays use physical LEFT, RIGHT. Positive speed points to the nose.
 * The rig uses clockwise-negative TIM8 for the left wheel and TIM1 positive for right.
 * Distances use loaded circumference (mm), resolution uses x4 counts per wheel turn.
 */
typedef struct {
    float circumference_mm[2];
    uint32_t counts_per_turn[2];
    float kp, ki, feedforward; /**< Per mille per mm/s, per mm/s/s integral, per mm/s. */
    float accel_mm_s2;
    uint16_t max_mm_s, max_permille;
    uint16_t low_progress_timeout_ms; /**< Calibrated 250..10000 ms; zero disables on bench. */
} drive_cal_t;

typedef struct {
    uint16_t raw[2];
    uint32_t accumulated[2]; /**< Signed displacement encoded modulo 2^32, forward positive. */
    float speed[2], reference[2], integral[2];
    uint32_t last_ms;
    uint16_t stalled_ms[2], backward_ms[2];
    int32_t progress_counts[2];
    float expected_counts[2];
    uint16_t progress_ms[2];
    int16_t requested[2], output[2];
    bool initialized, measured;
} drive_t;

typedef enum { DRIVE_OK, DRIVE_TIMING, DRIVE_ENCODER, DRIVE_STALL, DRIVE_REVERSED } drive_result_t;

bool drive_cal_valid(const drive_cal_t *cal);
/** Capture a rest reference. First call after reset; raw encoder counters need not be zero. */
void drive_init(drive_t *drive, uint32_t now, uint16_t left_raw, uint16_t right_raw);
/** Clear commanded velocity, integrator and outputs; retain odometry. */
void drive_stop(drive_t *drive);
/** Sample both counters and update PI. Caller schedules at 100 Hz, acceptable elapsed
 * 1..30 ms. Returns a stop reason on implausible displacement, stalls or wrong direction.
 * An inhibited update still measures speed and counts. Hardware disable is the caller's duty.
 */
drive_result_t drive_update(drive_t *drive, const drive_cal_t *cal, uint32_t now, uint16_t left_raw,
                            uint16_t right_raw, bool enabled);
#endif
