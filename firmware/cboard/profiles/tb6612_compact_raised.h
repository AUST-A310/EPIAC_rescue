/* Compact harness, 65 mm wheels as the nominal starting point. Wheel tests need
 * both wheels raised and a short physical KEY press. The servo image reuses this
 * pin map with wheel motion locked and a long KEY press for SETUP. */
#ifndef COMPACT_SERVO_BENCH
#define COMPACT_SERVO_BENCH false
#endif

#define APP_PROFILE                                                           \
    {                                                                         \
        .mode = PROFILE_RAISED,                                                \
        .board = {.driver = BOARD_TB6612, .compact_tb6612 = true,                \
                  .guide_pwm = COMPACT_SERVO_BENCH},                            \
        .drive = {.circumference_mm = {204.204f, 204.204f},                     \
                  .counts_per_turn = {56000, 56000},                            \
                  .kp = 0.45f, .ki = 1.5f, .feedforward = 1.0f,                 \
                  .accel_mm_s2 = 350, .max_mm_s = 100, .max_permille = 100},    \
        .guide_min_us = COMPACT_SERVO_BENCH ? 1400 : 0,                         \
        .guide_max_us = COMPACT_SERVO_BENCH ? 1600 : 0,                         \
        .allow_motion = !COMPACT_SERVO_BENCH                                   \
    }
