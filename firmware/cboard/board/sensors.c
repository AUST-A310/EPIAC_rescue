#include "rescue/board.h"
#include "registers.h"

#define SPI_BASE 0x40013000u
#define SPI_SR REG32(SPI_BASE + 8u)
#define SPI_DR8 (*(volatile uint8_t *)(uintptr_t)(SPI_BASE + 12u))
#define ADC3 0x40012200u
#define EXTI_PR REG32(0x40013c14u)
enum imu_die { GYRO, ACCEL };
static bool gyro_configured, accel_configured;
static bool compass_configured, compass_pending;
static uint32_t compass_started_ms;

static void select_die(enum imu_die die, bool active)
{
    if (die == ACCEL)
        gpio_set(PA, 4, !active);
    else
        gpio_set(PB, 0, !active);
}

static bool exchange(uint8_t out, uint8_t *in)
{
    uint32_t start = cycles();
    while (!(SPI_SR & BIT(1)))
        if (after_us(start, 40))
            return false;
    SPI_DR8 = out;
    while (!(SPI_SR & BIT(0)))
        if (after_us(start, 40))
            return false;
    *in = SPI_DR8;
    return true;
}
static bool end_transfer(enum imu_die die, bool ok)
{
    uint32_t start = cycles();
    while ((SPI_SR & BIT(7)) && !after_us(start, 40)) {
    }
    ok = ok && !(SPI_SR & (BIT(7) | BIT(6) | BIT(5)));
    select_die(die, false);
    delay_us(2);
    return ok;
}
static bool read_regs(enum imu_die die, uint8_t reg, uint8_t *data, size_t n)
{
    uint8_t discard;
    select_die(die, true);
    bool ok = exchange((uint8_t)(reg | 0x80u), &discard);
    if (ok && die == ACCEL)
        ok = exchange(0, &discard);
    for (size_t i = 0; ok && i < n; ++i)
        ok = exchange(0, &data[i]);
    return end_transfer(die, ok);
}
static bool write_reg(enum imu_die die, uint8_t reg, uint8_t val)
{
    uint8_t discard;
    select_die(die, true);
    bool ok = exchange(reg, &discard) && exchange(val, &discard);
    ok = end_transfer(die, ok);
    delay_us(1000); /* Includes BMI088 suspend-mode inter-write interval. */
    return ok;
}
static bool reg_equals(enum imu_die die, uint8_t reg, uint8_t mask, uint8_t val)
{
    uint8_t data;
    return read_regs(die, reg, &data, 1) && (data & mask) == val;
}
static bool configure_die(enum imu_die die)
{
    const bool accel = die == ACCEL;
    uint8_t id = accel ? 0x1e : 0x0f;
    if (!reg_equals(die, 0, 0xff, id))
        return false;
    if (!write_reg(die, accel ? 0x7e : 0x14, 0xb6))
        return false;
    delay_us(accel ? 2000 : 35000);
    if (accel) {
        /* A complete dummy transfer after reset switches the accelerometer to SPI. */
        uint8_t dummy;
        (void)read_regs(ACCEL, 0, &dummy, 1);
        if (!write_reg(ACCEL, 0x7c, 0) || !write_reg(ACCEL, 0x7d, 4))
            return false;
        delay_us(55000); /* Suspend-to-active settling, no motor enable at boot. */
        return write_reg(ACCEL, 0x40, 0xaau) && write_reg(ACCEL, 0x41, 1) &&
               reg_equals(ACCEL, 0, 0xff, id) && reg_equals(ACCEL, 0x40, 0xff, 0xaa) &&
               reg_equals(ACCEL, 0x41, 3, 1) && reg_equals(ACCEL, 2, 0x1d, 0);
    }
    return write_reg(GYRO, 0x0f, 1) && write_reg(GYRO, 0x10, 3) && write_reg(GYRO, 0x16, 1) &&
           write_reg(GYRO, 0x18, 1) && write_reg(GYRO, 0x15, 0x80) &&
           reg_equals(GYRO, 0x0f, 7, 1) && reg_equals(GYRO, 0x10, 7, 3);
}

void board_sensors_init(void)
{
    gpio_set(PA, 4, true);
    gpio_set(PB, 0, true);
    gpio_config(PA, 4, OUTPUT, 0, PULL_UP, false);
    gpio_config(PB, 0, OUTPUT, 0, PULL_UP, false);
    gpio_config(PB, 3, ALTERNATE, 5, FLOATING, false);
    gpio_config(PB, 4, ALTERNATE, 5, FLOATING, false);
    gpio_config(PA, 7, ALTERNATE, 5, FLOATING, false);
    /* SPI1 mode 3, software NSS, 8 bits, 2 MHz. */
    REG32(SPI_BASE) = BIT(9) | BIT(8) | BIT(6) | (2u << 3) | BIT(2) | BIT(1) | BIT(0);
    gpio_config(PC, 5, INPUT, 0, PULL_DOWN, false);
    RCC_APB2ENR |= BIT(14); /* SYSCFG clock */
    (void)RCC_APB2ENR;
    REG32(0x4001380cu) = (REG32(0x4001380cu) & ~(15u << 4)) | (2u << 4); /* EXTI5 = PC5. */
    REG32(0x40013c08u) |= BIT(5); /* Capture the rising edge of the short gyro DRDY pulse. */
    REG32(0x40013c00u) |= BIT(5); /* Pending flag polled; EXTI9_5 NVIC IRQ stays disabled. */
    delay_us(35000);
    uint8_t dummy;
    (void)read_regs(ACCEL, 0, &dummy, 1);
    accel_configured = configure_die(ACCEL);
    gyro_configured = configure_die(GYRO);
    EXTI_PR = BIT(5);

    gpio_set(PG, 6, false);
    gpio_config(PG, 6, OUTPUT, 0, FLOATING, false);
    gpio_config(PG, 3, INPUT, 0, PULL_DOWN, false);
    delay_us(1000);
    gpio_set(PG, 6, true);
    delay_us(50000); /* Complete reset before applying the IST8310 configuration. */
    uint8_t identity;
    compass_configured = compass_read(0, &identity, 1) && identity == 0x10 &&
                         compass_write(0x0b, 0x0c) && compass_write(0x41, 0x24) &&
                         compass_write(0x42, 0xc0);

    gpio_config(PF, 10, ANALOG, 0, FLOATING, false);
    REG32(ADC3 + 0x10u) = 7u << 24; /* SMPR2: 480 cycles on channel 8. */
    REG32(ADC3 + 0x34u) = 8u;
    REG32(ADC3 + 8u) = 1u;
    delay_us(10);
}

static bool read_axes(enum imu_die die, float *out)
{
    uint8_t data[6];
    if (!read_regs(die, die == ACCEL ? 0x12 : 2, data, sizeof data))
        return false;
    /* ±6 g accelerometer; ±1000 degrees/second gyroscope. */
    float scale = die == ACCEL ? 6.0f * 9.80665f / 32768.0f : 1000.0f * 0.01745329252f / 32768.0f;
    for (unsigned i = 0; i < 3; ++i) {
        unsigned word = data[i * 2u] | ((unsigned)data[i * 2u + 1u] << 8);
        int value = word <= 32767u ? (int)word : (int)word - 65536;
        out[i] = (float)value * scale;
    }
    return true;
}
board_imu_t board_imu_read(void)
{
    board_imu_t sample = {0};
    if (accel_configured && reg_equals(ACCEL, 0, 0xff, 0x1e) && reg_equals(ACCEL, 3, 0x80, 0x80))
        sample.accel_valid = read_axes(ACCEL, sample.accel_m_s2);
    if (gyro_configured && (EXTI_PR & BIT(5))) {
        EXTI_PR = BIT(5);
        if (reg_equals(GYRO, 0, 0xff, 0x0f))
            sample.gyro_valid = read_axes(GYRO, sample.gyro_rad_s);
    }
    return sample;
}

bool board_battery_raw(uint16_t *counts)
{
    if (counts == NULL)
        return false;
    REG32(ADC3) = 0; /* Clear preceding EOC/OVR; request a new conversion. */
    REG32(ADC3 + 8u) |= BIT(30);
    uint32_t start = cycles();
    while (!(REG32(ADC3) & BIT(1)))
        if (after_us(start, 200))
            return false;
    *counts = (uint16_t)(REG32(ADC3 + 0x4cu) & 0xfffu);
    return true;
}

board_aux_t board_aux_read(void)
{
    board_aux_t sample = {0};
    uint8_t temp[2];
    if (accel_configured && reg_equals(ACCEL, 0, 0xff, 0x1e) && read_regs(ACCEL, 0x22, temp, 2)) {
        int value = ((int)temp[0] << 3) | (temp[1] >> 5);
        if (value != 1024) { /* Bosch specifies 0x80/0x00 as invalid. */
            if (value > 1023)
                value -= 2048;
            sample.temperature_c = (float)value * 0.125f + 23.0f;
            sample.temperature_valid = true;
        }
    }
    if (!compass_configured)
        return sample;
    uint32_t now = board_millis();
    if (compass_pending && gpio_level(PG, 3)) {
        uint8_t frame[8]; /* STAT1, little-endian X/Y/Z, STAT2. */
        if (compass_read(2, frame, sizeof frame) && (frame[0] & 3u) == 1u && !(frame[7] & BIT(3))) {
            for (unsigned i = 0; i < 3; ++i) {
                unsigned raw = frame[1u + 2u * i] | ((unsigned)frame[2u + 2u * i] << 8);
                int counts = raw <= 32767u ? (int)raw : (int)raw - 65536;
                sample.magnetic_uT[i] = (float)counts * 0.3f;
            }
            sample.magnetic_valid = true;
            sample.magnetic_requested_ms = compass_started_ms;
        }
        compass_pending = false;
    }
    if (!compass_pending || (uint32_t)(now - compass_started_ms) >= 100u) {
        compass_pending = compass_write(0x0a, 1);
        compass_started_ms = now;
    }
    return sample;
}
