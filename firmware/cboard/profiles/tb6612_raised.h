/* Explicit wheel-only commissioning profile. Signed speed requests still require
 * a fresh session, a physical KEY start and continuous deadlines. Re-measure the
 * circumference, PI gains and feasible speed under load before a floor run. */
#define APP_PROFILE                                                                                \
    {.mode = PROFILE_RAISED, .board = {.driver = BOARD_TB6612},                                                            \
     .drive = {.circumference_mm = {188.496f, 188.496f},                                           \
               .counts_per_turn = {56000, 56000},                                                  \
               .kp = 0.45f,                                                                        \
               .ki = 1.5f,                                                                         \
               .feedforward = 1.0f,                                                                \
               .accel_mm_s2 = 350,                                                                 \
               .max_mm_s = 100,                                                                    \
               .max_permille = 100},                                                               \
     .allow_motion = true}
