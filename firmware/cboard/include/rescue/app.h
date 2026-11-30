#ifndef RESCUE_APP_H
#define RESCUE_APP_H
#include "rescue/board.h"
#include "rescue/control.h"
#include "rescue/devices.h"
#include "rescue/link.h"

enum match_state { MATCH_LOCKED, MATCH_READY, MATCH_RUNNING, MATCH_STOPPED, MATCH_SETUP };
enum stop_reason { STOP_NONE, STOP_KEY, STOP_REMOTE, STOP_LEASE, STOP_FAULT, STOP_TIME, STOP_LATE };
enum fault_bits {
    FAULT_CONFIG = 1u,
    FAULT_BOARD = 2u,
    FAULT_LINK = 4u,
    FAULT_BRIDGE = 8u,
    FAULT_ENCODER = 16u,
    FAULT_STALL = 32u,
    FAULT_REVERSE = 64u,
    FAULT_IMU = 128u,
    FAULT_BATTERY = 256u,
    FAULT_PUSHER = 512u,
    FAULT_TIMING = 1024u,
    FAULT_RNG = 2048u
};

typedef struct {
    uint16_t raw_low, raw_high, mv_low, mv_high, cutoff_mv;
} battery_cal_t; /**< Two measured PF10 ADC/millivolt pairs; all zero disables scaling. */

enum profile_mode { PROFILE_DIAGNOSTIC, PROFILE_RAISED, PROFILE_REHEARSAL, PROFILE_MATCH };
typedef struct {
    board_config_t board;
    drive_cal_t drive;
    devices_config_t devices;
    battery_cal_t battery;
    uint16_t guide_min_us, guide_max_us; /**< Measured travel limits for PWM-only bench mode. */
    enum profile_mode mode;
    uint8_t profile_digest[32]; /**< SHA-256 of the canonical commissioned parameter set and purpose. */
    bool allow_motion; /**< Build/commissioning decision. Default image is diagnostic. */
} app_config_t;

/** Single owner in the board foreground. Configuration must outlive the instance. */
typedef struct {
    const app_config_t *cfg;
    drive_t drive;
    devices_t devices;
    rl_parser_t parser;
    enum match_state state;
    enum stop_reason reason;
    uint32_t faults, session, nonce, started, elapsed, wheels_until, push_until;
    uint32_t guide_until, last_tick, last_status, key_since, key_pressed_at, setup_started, gyro_ms, accel_ms,
        battery_ms;
    uint32_t bad_frames, tx_drops, last_uart_errors, last_servo_errors;
    uint16_t last_seq, telemetry_seq, battery_raw, battery_mv, gyro_samples, push_position;
    uint32_t vision_until;
    uint16_t vision_seq;
    bool vision_seen, guide_active;
    uint16_t push_started_seq; /**< First accepted HOME/POSITION in the current target lease. */
    uint8_t push_action, last_action_kind;
    bool seq_seen, key_raw, key_stable, released, key_armed, push_active;
    bool gyro_seen, accel_seen, battery_raw_valid, battery_valid;
    float gyro_bias, gyro_sum, gyro_z, gyro_raw[3], accel[3];
    board_aux_t aux;
    uint32_t aux_ms;
} rescue_app_t;

bool app_config_valid(const app_config_t *config);
void app_init(rescue_app_t *app, const app_config_t *config);
/** Call continuously. The speed loop is internally scheduled every 10 ms.
 * Process at most 96 received bytes per poll so UART load cannot starve control.
 */
void app_poll(rescue_app_t *app);
#endif
