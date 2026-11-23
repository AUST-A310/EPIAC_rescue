/* Candidate PH/EN wiring only. See docs/board.md before changing the harness.
 * ADS1015 ADDR=GND. No calibrated current/rail readings until slopes are set.
 * Servo observes ID 1 with torque disabled; check the installed unicast ID. */
#define APP_PROFILE                                                                                \
    {.board = {.driver = BOARD_DRV8874, .i2c_present = true, .servo_present = true},               \
     .drive = {.circumference_mm = {188.496f, 188.496f},                                           \
               .counts_per_turn = {56000, 56000},                                                  \
               .kp = 0.45f,                                                                        \
               .ki = 1.5f,                                                                         \
               .feedforward = 1.0f,                                                                \
               .accel_mm_s2 = 350,                                                                 \
               .max_mm_s = 100,                                                                    \
               .max_permille = 100},                                                               \
     .devices = {.ads_enabled = true,                                                              \
                 .ads_address = 0x48,                                                              \
                 .servo_enabled = true,                                                            \
                 .servo_observe_only = true,                                                       \
                 .servo_id = 1},                                                                   \
     .allow_motion = false}
