#include "rescue/app.h"

/* Override with a team-measured profile header containing a single APP_PROFILE
 * aggregate initializer. CMake takes -DRESCUE_PROFILE=/path/to/profile.h.
 * Raw sensor data are accessible even if engineering-unit calibration is absent. */
#ifdef RESCUE_PROFILE
#include RESCUE_PROFILE
#else
#define APP_PROFILE                                                                                \
    {.board = {.driver = BOARD_TB6612},                                                            \
     .drive = {.circumference_mm = {188.496f, 188.496f},                                           \
               .counts_per_turn = {56000, 56000},                                                  \
               .kp = 0.45f,                                                                        \
               .ki = 1.5f,                                                                         \
               .feedforward = 1.0f,                                                                \
               .accel_mm_s2 = 350,                                                                 \
               .max_mm_s = 100,                                                                    \
               .max_permille = 100},                                                               \
     .allow_motion = false}
#endif

const app_config_t rescue_profile = APP_PROFILE;
