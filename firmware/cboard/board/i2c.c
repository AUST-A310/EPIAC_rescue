#include "rescue/board.h"
#include "registers.h"

/* Single master on the two exposed I2C2 pins. GPIO open-drain permits a
 * deterministic timeout including clock stretching, without STM32F4 I2C
 * one-/two-byte read ordering constraints. No interrupt masking. */
typedef struct {
    enum gpio_port data_port, clock_port;
    unsigned data_pin, clock_pin, timeout_us;
} bus_pins_t;
static const bus_pins_t expansion = {PF, PF, 0, 1, 1000};
static const bus_pins_t compass = {PC, PA, 9, 8, 1800};
static bool installed;
static uint32_t transaction_start;
/* Transactions run exclusively in the foreground. Each start binds the bus. */
static const bus_pins_t *bus;

void board_bus_init(bool present)
{
    installed = present;
    for (unsigned index = 0; index < (present ? 2u : 1u); ++index) {
        const bus_pins_t *pins = index == 0 ? &compass : &expansion;
        gpio_set(pins->clock_port, pins->clock_pin, true);
        gpio_set(pins->data_port, pins->data_pin, true);
        gpio_config(pins->clock_port, pins->clock_pin, OUTPUT, 0, FLOATING, true);
        gpio_config(pins->data_port, pins->data_pin, OUTPUT, 0, FLOATING, true);
    }
}

static bool clock_high(void)
{
    gpio_set(bus->clock_port, bus->clock_pin, true);
    while (!gpio_level(bus->clock_port, bus->clock_pin) &&
           !after_us(transaction_start, bus->timeout_us)) {
    }
    return !after_us(transaction_start, bus->timeout_us);
}
static bool start_bus(void)
{
    gpio_set(bus->data_port, bus->data_pin, true);
    delay_us(5);
    if (!clock_high() || !gpio_level(bus->data_port, bus->data_pin))
        return false;
    delay_us(5);
    gpio_set(bus->data_port, bus->data_pin, false);
    delay_us(5);
    gpio_set(bus->clock_port, bus->clock_pin, false);
    return true;
}
static bool stop_bus(void)
{
    gpio_set(bus->data_port, bus->data_pin, false);
    delay_us(5);
    bool ok = clock_high();
    delay_us(5);
    gpio_set(bus->data_port, bus->data_pin, true);
    delay_us(5);
    return ok && gpio_level(bus->data_port, bus->data_pin);
}
static bool bit_transfer(bool tx, bool *rx)
{
    gpio_set(bus->data_port, bus->data_pin, tx);
    delay_us(5);
    if (!clock_high())
        return false;
    delay_us(4);
    *rx = gpio_level(bus->data_port, bus->data_pin);
    gpio_set(bus->clock_port, bus->clock_pin, false);
    return true;
}
static bool put_byte(uint8_t byte)
{
    bool bit;
    for (unsigned i = 0; i < 8; ++i) {
        if (!bit_transfer((byte & 0x80u) != 0, &bit))
            return false;
        byte = (uint8_t)(byte << 1);
    }
    return bit_transfer(true, &bit) && !bit;
}
static bool get_byte(uint8_t *byte, bool last)
{
    bool bit;
    unsigned value = 0;
    for (unsigned i = 0; i < 8; ++i) {
        if (!bit_transfer(true, &bit))
            return false;
        value = (value << 1) | (unsigned)bit;
    }
    *byte = (uint8_t)value;
    return bit_transfer(last, &bit); /* Release for NACK on final byte. */
}
static bool available(const bus_pins_t *pins, uint8_t addr, size_t n)
{
    bus = pins;
    transaction_start = cycles();
    return addr >= 8 && addr <= 0x77 && n > 0 && (bus == &compass ? n <= 8 : installed && n <= 4) &&
           gpio_level(bus->data_port, bus->data_pin) && gpio_level(bus->clock_port, bus->clock_pin);
}
static bool write_bus(const bus_pins_t *pins, uint8_t addr, const uint8_t *p, size_t n)
{
    if (p == NULL || !available(pins, addr, n))
        return false;
    bool ok = start_bus() && put_byte((uint8_t)(addr << 1));
    for (size_t i = 0; ok && i < n; ++i)
        ok = put_byte(p[i]);
    return stop_bus() && ok;
}
static bool read_bus(const bus_pins_t *pins, uint8_t addr, uint8_t reg, uint8_t *p, size_t n)
{
    if (p == NULL || !available(pins, addr, n))
        return false;
    bool ok = start_bus() && put_byte((uint8_t)(addr << 1)) && put_byte(reg) && start_bus() &&
              put_byte((uint8_t)((addr << 1) | 1u));
    for (size_t i = 0; ok && i < n; ++i)
        ok = get_byte(&p[i], i + 1 == n);
    return stop_bus() && ok;
}

bool board_i2c_write(uint8_t addr, const uint8_t *p, size_t n)
{
    return write_bus(&expansion, addr, p, n);
}
bool board_i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *p, size_t n)
{
    return read_bus(&expansion, addr, reg, p, n);
}
bool compass_write(uint8_t reg, uint8_t value)
{
    uint8_t bytes[] = {reg, value};
    return write_bus(&compass, 0x0e, bytes, sizeof bytes);
}
bool compass_read(uint8_t reg, uint8_t *data, size_t n)
{
    return read_bus(&compass, 0x0e, reg, data, n);
}
