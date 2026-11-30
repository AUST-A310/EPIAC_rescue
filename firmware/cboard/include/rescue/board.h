#ifndef RESCUE_BOARD_H
#define RESCUE_BOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Hardware selection is fixed by the wiring, and must not change while running. */
typedef enum { BOARD_TB6612, BOARD_DRV8874 } board_driver_t;
typedef struct {
    board_driver_t driver;
    bool servo_present; /**< External level-shifted UART1 bus and home switch installed. */
    bool i2c_present;   /**< Open-drain bus on PF1/PF0 with external 3.3 V pull-ups. */
    bool compact_tb6612; /**< PF0=AIN1, PB7=AIN2, PF1=BIN1. */
    bool guide_pwm;      /**< PA9 drives one SPT5425LV in the compact harness. */
} board_config_t;

static inline bool board_config_valid(board_config_t c)
{
    if (c.compact_tb6612)
        return c.driver == BOARD_TB6612 && !c.servo_present && !c.i2c_present;
    return !c.guide_pwm && (c.driver == BOARD_TB6612 || c.driver == BOARD_DRV8874);
}

typedef struct {
    float accel_m_s2[3]; /**< BMI088 sensor X/Y/Z; specific force in m/s². */
    float gyro_rad_s[3]; /**< Sensor frame, including uncompensated static bias. */
    bool accel_valid;
    bool gyro_valid;
} board_imu_t;

/** Entry at reset, before starting the application. Drives are disabled on all return paths. */
bool board_init(board_config_t config);
uint32_t board_millis(void);       /**< Monotonic boot time, modulo 2^32 ms. */
uint32_t board_reset_flags(void);  /**< RCC_CSR reset flags as observed at boot. */
void board_uid(uint32_t words[3]); /**< Factory 96-bit identifier; public, not entropy. */
bool board_random_u32(
    uint32_t *word);          /**< True only if the on-chip RNG returned a healthy fresh word. */
bool board_key_pressed(void); /**< Raw PA0 electrical state; true when held down. */
void board_led(bool red, bool green, bool blue);
void board_buzzer(bool on);     /**< Fixed 4 kHz note; caller determines duration. */
void board_watchdog_feed(void); /**< Call from the healthy foreground loop; never from an ISR. */

/** Signed permille, vehicle left/right; zero on both sides disables the bridges.
 * valid_until_ms is an absolute board_millis() deadline in the next 2^31 ms.
 * SysTick enforces the earlier of that deadline and the 50 ms refresh limit.
 * Raw KEY, bridge fault or missed renewal
 * latches a cutoff. Return false if rejected. Foreground only. */
bool board_drive_until(int16_t left_permille, int16_t right_permille, uint32_t valid_until_ms);
void board_drive_off(void);        /**< Immediate low STBY/nSLEEP and zero CCRs. */
bool board_drive_tripped(void);    /**< Latched electrical KEY, driver fault or watchdog lease. */
bool board_drive_clear_trip(void); /**< Requires disabled outputs, released KEY and clear faults. */
uint8_t board_bridge_faults(
    void); /**< DRV8874 left bit 0, right bit 1, high means fault; TB6612 has no pin. */
/** Raw 16-bit hardware counters. Physical left=TIM8 (forward decreases),
 * right=TIM1 (forward increases). Sample faster than a half-counter turn. */
void board_encoder_raw(uint16_t *left, uint16_t *right);
/** Bounded reads, per-sensor valid only after fresh data-ready and successful SPI transfer. */
board_imu_t board_imu_read(void);
typedef struct {
    float magnetic_uT[3];           /**< IST8310 XYZ in microteslas, before vehicle compensation. */
    float temperature_c;            /**< BMI088 accelerometer die temperature in degrees Celsius. */
    uint32_t magnetic_requested_ms; /**< Conservative epoch of completed magnetic conversion. */
    bool magnetic_valid;
    bool temperature_valid;
} board_aux_t;
/** Foreground, typically 20 Hz. Retrieves a completed magnetic conversion and
 * requests the next one, without waiting for sensor conversion. BMI088 updates
 * temperature about every 1.28 s; a successful read may repeat the last value. */
board_aux_t board_aux_read(void);
bool board_battery_raw(
    uint16_t *counts); /**< PF10/ADC3_IN8, 0..4095; no assumed divider or battery voltage. */

int board_link_read(void);                         /**< USART6 FIFO byte 0..255 or -1 if empty. */
bool board_link_write(const uint8_t *p, size_t n); /**< Queue a whole frame or return false. */
uint32_t board_link_errors(void); /**< Cumulative RX overrun, framing, noise and ring drops. */

enum { BOARD_GUIDE_MIN_US = 500, BOARD_GUIDE_MAX_US = 2500, BOARD_GUIDE_MAX_LEASE_MS = 150 };
/** Arm one 50 Hz pulse stream while the bridge is disabled. The narrower mechanical
 * limit and local KEY authorization are enforced by the app. No position feedback. */
bool board_guide_until(uint16_t pulse_us, uint32_t deadline_ms);
void board_guide_off(void);

/** Optional USART1 1 Mbaud 8N1. A successful bounded transaction sent the
 * final stop bit and selected receive on the external driver. Up to 32 bytes. */
bool board_servo_write(const uint8_t *p, size_t n);
int board_servo_read(void); /**< Byte 0..255, or -1 if disabled/empty. */
uint32_t board_servo_errors(void);
bool board_home_active(void); /**< Optional active-low PE1 switch; false if disabled. */
/** PF1/PF0 open-drain bus. Address is 7-bit, transaction up to four data bytes.
 * A register read issues repeated START. False on NACK, busy or timeout. */
bool board_i2c_write(uint8_t addr7, const uint8_t *p, size_t n);
bool board_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *p, size_t n);

#endif
