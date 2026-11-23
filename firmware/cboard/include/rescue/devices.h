#ifndef RESCUE_DEVICES_H
#define RESCUE_DEVICES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Mechanical states. OFFLINE includes startup verification; FAULT latches until re-init. */
typedef enum { DEV_OFFLINE, DEV_IDLE, DEV_HOMING, DEV_MOVING, DEV_HOLD, DEV_FAULT } devices_state_t;
typedef enum { DEV_HOME, DEV_POSITION, DEV_RELEASE } devices_action_t;
typedef enum {
    DEV_OK,
    DEV_BAD_CONFIG,
    DEV_BUS,
    DEV_SERVO_ALARM,
    DEV_WRONG_MODE,
    DEV_LIMIT,
    DEV_OVERLOAD,
    DEV_TIMEOUT
} devices_fault_t;

/** Two-point calibration: scaled = (raw - raw_zero) * units_per_kcount / 1000.
 * A zero slope leaves only ADC raw codes valid. AIN0/1 units mA; AIN2/3 mV.
 */
typedef struct {
    int16_t raw_zero;
    int32_t units_per_kcount;
} devices_adc_cal_t;
typedef struct {
    bool servo_enabled, ads_enabled;
    bool servo_observe_only;       /**< Commissioning: read sensors with torque verified off, no
                                      HOME/POSITION. */
    uint8_t servo_id, ads_address; /**< Unicast 0..253; seven-bit ADC address 0x48..0x4b. */
    uint16_t expected_model; /**< Required for motion; zero permits model discovery only in observe
                                mode. */
    uint16_t home_ticks,
        end_ticks; /**< Calibrated single-turn endpoints (0..4095); either direction. */
    uint16_t tolerance_ticks, speed_ticks_s;
    uint8_t acceleration;     /**< STS register 41 value, nonzero. */
    uint16_t torque_limit;    /**< STS register 48, 1..1000 per mille PWM ceiling. */
    uint16_t max_current_raw; /**< Measured maximum absolute current counts; required. */
    uint16_t
        current_uA_per_count; /**< Optional measured conversion; zero leaves current_ma invalid. */
    uint16_t travel_timeout_ms;
    devices_adc_cal_t adc_cal[4];
} devices_config_t;

/** Bounded full-packet TX (last stop bit then RX); never wait for the servo response.
 * Buffered RX returns one byte or -1; the transceiver suppresses local echo.
 * I2C operations are bounded, read_reg performs a repeated START. No callback retains pointers.
 */
typedef struct {
    bool (*servo_write)(const uint8_t *, size_t);
    int (*servo_read)(void);
    bool (*i2c_write)(uint8_t, const uint8_t *, size_t);
    bool (*i2c_read_reg)(uint8_t, uint8_t, uint8_t *, size_t);
} devices_io_t;

typedef struct {
    bool valid, current_ma_valid, error_valid;
    uint8_t error, temperature_c, voltage_decivolts;
    int16_t position_ticks, load_permille, current_raw;
    int32_t current_ma;
    uint32_t error_ms;  /**< Last well-formed status packet from the selected servo. */
    uint32_t status_ms; /**< Board clock at last complete feedback block. */
} devices_feedback_t;
typedef struct {
    bool raw_valid, valid; /**< valid means a fresh, calibrated scaled reading. */
    int16_t raw;
    int32_t scaled;
    uint32_t stamp_ms;
} devices_adc_sample_t;

typedef struct {
    devices_config_t config;
    devices_io_t io;
    uint16_t observed_model; /**< Last unicast register 3 word; model_seen distinguishes a missing
                                response. */
    uint8_t observed_mode;   /**< Last mode at register 33; see mode_seen and mode_ms. */
    bool model_seen, mode_seen;
    uint32_t model_ms,
        mode_ms; /**< Last successful identity reads; historical samples, not link presence. */
    devices_state_t state;
    devices_fault_t fault;
    bool homed, torque_off_confirmed;
    uint8_t latched_servo_error; /**< OR of actual nonzero STS alarm bytes, cleared by
                                    initialization. */
    devices_feedback_t feedback;
    devices_adc_sample_t adc[4]; /**< AIN0 left CS, AIN1 right CS, AIN2 5 V, AIN3 6 V. */
    /* Internal transaction and scheduling state. Keep one instance per board. */
    uint8_t pending, next, rx_count, rx[24], adc_channel, adc_phase;
    uint16_t goal, step_goal;
    uint32_t sent_ms, request_ms, feedback_poll_ms, home_edge_ms, adc_ms, release_ms,
        torque_checked_ms;
    bool mode_ok, allowed, home_raw, home_stable, releasing, off_sent;
} devices_t;

/** Validate selected devices, addresses, single-turn limits and calibrated motion thresholds. */
bool devices_config_valid(const devices_config_t *cfg);
/** True only for an installed stowed pusher with fresh origin, feedback and torque-off evidence. */
bool devices_is_stowed(const devices_t *d, bool home_now, uint32_t now_ms);
/** Static zero configuration keeps both peripherals off. Call once before polling. */
void devices_init(devices_t *d, const devices_config_t *cfg, const devices_io_t *io);
/** Single-owner foreground service. Call at least every 5 ms, clock wraps modulo 2^32.
 * motion_allowed is the live local interlock AND valid motion lease; false revokes active torque.
 * home_active is true when the physical origin switch asserts. Debounce occurs internally.
 */
void devices_step(devices_t *d, uint32_t now_ms, bool home_active, bool motion_allowed);
/** HOME uses calibrated absolute ticks and requires the home switch. POSITION accepts
 * 0..1000 of calibrated linear stroke only after HOME. RELEASE is idempotent, clears homing.
 * Returns true when accepted, completion is reported through state/homed/feedback.
 */
bool devices_command(devices_t *d, devices_action_t action, uint16_t extent_permille,
                     uint32_t now_ms);

#endif
