#include "rescue/board.h"
#include "registers.h"

static volatile uint32_t ticks_ms;
static uint32_t initial_reset_flags;
static board_driver_t bridge;
static bool compact_tb6612, guide_pwm;
static volatile uint16_t guide_pulse_us;
static volatile uint32_t guide_deadline;
enum { GUIDE_PERIOD_US = 20000u, TIMER_UPDATE = 1u, TIMER_COMPARE_1 = 2u };
static volatile uint32_t drive_deadline;
static bool initialized;
static volatile bool drive_active;
static volatile bool cutoff;
static uint32_t wake_ms;
static bool discard_rng_sample = true;
static uint32_t previous_rng_word;

void gpio_config(enum gpio_port p, unsigned pin, enum gpio_mode mode, unsigned af,
                 enum gpio_pull pull, bool open_drain)
{
    uint32_t base = GPIO_BASE(p);
    unsigned shift = 2u * pin;
    unsigned af_shift = 4u * (pin % 8u);
    uint32_t af_reg = base + 0x20u + 4u * (pin / 8u);
    REG32(af_reg) = (REG32(af_reg) & ~(15u << af_shift)) | (af << af_shift);
    REG32(base + 0x04u) = (REG32(base + 0x04u) & ~BIT(pin)) | ((uint32_t)open_drain << pin);
    REG32(base + 0x08u) = (REG32(base + 0x08u) & ~(3u << shift)) | (2u << shift);
    REG32(base + 0x0cu) = (REG32(base + 0x0cu) & ~(3u << shift)) | ((unsigned)pull << shift);
    REG32(base) = (REG32(base) & ~(3u << shift)) | ((unsigned)mode << shift);
}

static void output_low(enum gpio_port p, unsigned pin)
{
    gpio_set(p, pin, false);
    gpio_config(p, pin, OUTPUT, 0, FLOATING, false);
}

static void encoder_init(timer_regs_t *t)
{
    t->cr1 = 0;
    t->arr = 65535u;
    t->ccmr1 = 0x3131u; /* Both channels use TIx; ICxF=3 (8 consecutive fCK samples). */
    t->ccer = BIT(0) | BIT(4);
    t->smcr = 3; /* Quadrature counting on both inputs (x4). */
    t->egr = 1;
    t->cnt = 0;
    t->cr1 = 1;
}

static void motor_init(void)
{
    output_low(PB, 13); /* Both bridge variants share this active-high enable. */
    if (compact_tb6612) {
        output_low(PB, 12); /* BIN2 */
        output_low(PF, 1);  /* BIN1 */
        output_low(PF, 0);  /* AIN1 */
        output_low(PB, 7);  /* AIN2, UART2 pin 1 */
        output_low(PA, 9);  /* SPT5425LV signal, UART2 pin 2 */
    } else {
        output_low(PI, 7);
        output_low(PE, 13);
        if (bridge == BOARD_DRV8874) {
            gpio_config(PB, 12, INPUT, 0, PULL_UP, false);
            gpio_config(PE, 14, INPUT, 0, PULL_UP, false);
        } else {
            output_low(PB, 12);
            output_low(PE, 14);
        }
    }
    TIM12_REG->psc = 0;
    TIM12_REG->arr = 799; /* APB1 timer clock 16 MHz / 800 = 20 kHz. */
    TIM12_REG->ccr1 = TIM12_REG->ccr2 = 0;
    TIM12_REG->ccmr1 = (6u << 4) | (6u << 12); /* PWM1, immediate compare updates. */
    TIM12_REG->ccer = BIT(0) | BIT(4);
    TIM12_REG->egr = 1;
    gpio_config(PB, 14, ALTERNATE, 9, PULL_DOWN, false);
    gpio_config(PB, 15, ALTERNATE, 9, PULL_DOWN, false);
    TIM12_REG->cr1 = 1;
}

static void guide_timer_init(void)
{
    RCC_APB1ENR |= BIT(3); /* TIM5 */
    (void)RCC_APB1ENR;
    TIM5_REG->psc = CORE_HZ / 1000000u - 1u;
    TIM5_REG->arr = GUIDE_PERIOD_US - 1u;
    TIM5_REG->ccr1 = 1500u;
    TIM5_REG->egr = TIMER_UPDATE;
    TIM5_REG->sr = 0;
    TIM5_REG->dier = TIMER_UPDATE | TIMER_COMPARE_1;
    nvic_enable(50, 0x10);
    TIM5_REG->cr1 = 1;
}

bool board_init(board_config_t config)
{
    /* Entry is a hardware/system reset. Refuse unexpected clock trees. */
    RCC_AHB1ENR |= 0x1ffu;
    RCC_APB1ENR |= BIT(6) | BIT(2); /* TIM12 and TIM4. */
    RCC_APB2ENR |= BIT(0) | BIT(1) | BIT(4) | BIT(5) | BIT(10) | BIT(12);
    (void)RCC_APB2ENR;
    output_low(PB, 13);
    if (!board_config_valid(config) || (REG32(RCC_BASE + 0x08u) & 0xfcfcu) != 0)
        return false;
    bridge = config.driver;
    compact_tb6612 = config.compact_tb6612;
    guide_pwm = config.guide_pwm;
    initial_reset_flags = REG32(RCC_BASE + 0x74u);
    REG32(RCC_BASE + 0x74u) |= BIT(24);
    REG32(0xe000edfcu) |= BIT(24); /* CoreDebug DEMCR.TRCENA */
    REG32(0xe0001000u) |= 1;       /* DWT CYCCNT runs at CORE_HZ */
    uint32_t first_cycle = cycles();
    __asm volatile("nop\n nop\n nop\n nop");
    if (first_cycle == cycles())
        return false;
    motor_init();
    gpio_config(PA, 0, INPUT, 0, PULL_UP, false);
    gpio_config(PE, 9, ALTERNATE, 1, PULL_UP, false);
    gpio_config(PE, 11, ALTERNATE, 1, PULL_UP, false);
    gpio_config(PC, 6, ALTERNATE, 3, PULL_UP, false);
    gpio_config(PI, 6, ALTERNATE, 3, PULL_UP, false);
    encoder_init(TIM1_REG);
    encoder_init(TIM8_REG);
    for (unsigned pin = 10; pin <= 12; ++pin)
        output_low(PH, pin);
    gpio_config(PD, 14, ALTERNATE, 2, FLOATING, false);
    TIM4_REG->psc = 15;
    TIM4_REG->arr = 249;
    TIM4_REG->ccr3 = 0;
    TIM4_REG->ccmr2 = 6u << 4;
    TIM4_REG->ccer = BIT(8);
    TIM4_REG->egr = 1;
    TIM4_REG->cr1 = 1;
    REG32(0xe000ed20u) = (REG32(0xe000ed20u) & 0xffffffu) | 0x20000000u;
    REG32(0xe000e014u) = CORE_HZ / 1000u - 1u;
    REG32(0xe000e018u) = 0;
    REG32(0xe000e010u) = 7u;
    board_serial_init(config.servo_present);
    board_bus_init(config.i2c_present);
    board_sensors_init();
    if (guide_pwm)
        guide_timer_init();

    /* PLLQ serves the RNG, independently of the HSI system clock. */
    REG32(RCC_BASE + 4u) = 16u | (192u << 6) | (4u << 24);
    REG32(RCC_BASE) |= BIT(24);
    uint32_t start = cycles();
    while (!(REG32(RCC_BASE) & BIT(25)) && !after_us(start, 10000)) {
    }
    if (REG32(RCC_BASE) & BIT(25)) {
        RCC_AHB2ENR |= BIT(6);
        (void)RCC_AHB2ENR;
        REG32(0x50060800u) = BIT(2);
    }
    /* IWDG is independent of HSI/SysTick. The nominal 512 ms timeout
     * varies with LSI tolerance. Never feed it automatically from an IRQ. */
    REG32(0x40003000u) = 0xcccc;
    REG32(0x40003000u) = 0x5555;
    REG32(0x40003004u) = 3;
    REG32(0x40003008u) = 511;
    start = cycles();
    while (REG32(0x4000300cu) && !after_us(start, 10000)) {
    }
    board_watchdog_feed();
    initialized = REG32(0x4000300cu) == 0;
    return initialized;
}

uint32_t board_millis(void)
{
    return ticks_ms;
}
uint32_t board_reset_flags(void)
{
    return initial_reset_flags;
}
void board_uid(uint32_t words[3])
{
    if (words != NULL)
        for (unsigned i = 0; i < 3; ++i)
            words[i] = REG32(0x1fff7a10u + i * 4u);
}
bool board_random_u32(uint32_t *word)
{
    if (word == NULL || !(RCC_AHB2ENR & BIT(6)))
        return false;
    uint32_t start = cycles();
    while (!after_us(start, 1000)) {
        uint32_t status = REG32(0x50060804u);
        if (status & 0x66u)
            return false;
        if (status & 1u) {
            uint32_t sample = REG32(0x50060808u);
            if (discard_rng_sample) {
                previous_rng_word = sample;
                discard_rng_sample = false;
            } else {
                if (sample == previous_rng_word)
                    return false;
                previous_rng_word = sample;
                *word = sample;
                return true;
            }
        }
    }
    return false;
}
bool board_key_pressed(void)
{
    return !gpio_level(PA, 0);
}
void board_led(bool r, bool g, bool b)
{
    gpio_set(PH, 12, r);
    gpio_set(PH, 11, g);
    gpio_set(PH, 10, b);
}
void board_buzzer(bool on)
{
    TIM4_REG->ccr3 = on ? 50u : 0u;
}
void board_watchdog_feed(void)
{
    REG32(0x40003000u) = 0xaaaau;
}

void board_encoder_raw(uint16_t *left, uint16_t *right)
{
    if (left != NULL)
        *left = (uint16_t)TIM8_REG->cnt;
    if (right != NULL)
        *right = (uint16_t)TIM1_REG->cnt;
}

uint8_t board_bridge_faults(void)
{
    if (bridge != BOARD_DRV8874)
        return 0;
    return (uint8_t)((gpio_level(PB, 12) ? 0u : 1u) | (gpio_level(PE, 14) ? 0u : 2u));
}

static void bridge_off(void)
{
    gpio_set(PB, 13, false);
    TIM12_REG->ccr1 = 0;
    TIM12_REG->ccr2 = 0;
    drive_active = false;
}
void board_drive_off(void)
{
    uint32_t mask = irq_lock();
    bridge_off();
    irq_restore(mask);
}
bool board_drive_tripped(void)
{
    return cutoff;
}
bool board_drive_clear_trip(void)
{
    uint32_t mask = irq_lock();
    bool ready = initialized && !drive_active && !board_key_pressed() && !board_bridge_faults();
    if (ready)
        cutoff = false;
    irq_restore(mask);
    return ready;
}
static void guide_off(void)
{
    /* Do not truncate a pulse: a shortened high level can command a far position. */
    guide_pulse_us = 0;
}

void board_guide_off(void)
{
    uint32_t mask = irq_lock();
    guide_off();
    irq_restore(mask);
}

bool board_guide_until(uint16_t pulse_us, uint32_t deadline_ms)
{
    uint32_t mask = irq_lock();
    const uint32_t remaining = deadline_ms - ticks_ms;
    const bool allowed = initialized && guide_pwm && !drive_active && !board_key_pressed() &&
                         pulse_us >= BOARD_GUIDE_MIN_US && pulse_us <= BOARD_GUIDE_MAX_US &&
                         remaining && remaining <= BOARD_GUIDE_MAX_LEASE_MS;
    if (allowed) {
        guide_deadline = deadline_ms;
        guide_pulse_us = pulse_us;
    }
    irq_restore(mask);
    return allowed;
}

void TIM5_IRQHandler(void)
{
    const uint32_t pending = TIM5_REG->sr & (TIMER_UPDATE | TIMER_COMPARE_1);
    TIM5_REG->sr = ~pending; /* rc_w0: leave an event that arrived after the read pending. */
    if (pending & TIMER_COMPARE_1)
        gpio_set(PA, 9, false);
    if (pending & TIMER_UPDATE) {
        const uint32_t phase = TIM5_REG->cnt;
        const uint32_t remaining = guide_deadline - ticks_ms;
        const uint16_t pulse = guide_pulse_us;
        /* Leave time for a complete last pulse, including the phase of the ms clock. */
        const bool start = pulse && !board_key_pressed() &&
                           remaining <= BOARD_GUIDE_MAX_LEASE_MS &&
                           remaining > (pulse + 999u) / 1000u &&
                           !(pending & TIMER_COMPARE_1) && phase < 50u;
        if (start)
            TIM5_REG->ccr1 = phase + pulse;
        gpio_set(PA, 9, start);
    }
}

void board_link_fault_cutoff(void)
{
    guide_off();
    if (drive_active) {
        cutoff = true;
        bridge_off();
    }
}

bool board_drive_until(int16_t left, int16_t right, uint32_t valid_until_ms)
{
    uint32_t mask = irq_lock();
    uint32_t remaining = valid_until_ms - ticks_ms;
    if (!initialized ||
        ((left || right) && (guide_pwm || remaining == 0 || remaining >= 0x80000000u)) ||
        left < -1000 || left > 1000 || right < -1000 || right > 1000 || cutoff ||
        board_bridge_faults() || board_key_pressed()) {
        if (left || right || drive_active)
            cutoff = true;
        bridge_off();
        irq_restore(mask);
        return false;
    }
    if (!left && !right) {
        bridge_off();
        irq_restore(mask);
        return true;
    }
    if (!drive_active) {
        drive_active = true;
        wake_ms = ticks_ms;
        gpio_set(PB, 13, true);
    }
    drive_deadline = ticks_ms + (remaining < 50u ? remaining : 50u);
    /* Both inputs change only after removing PWM. PH/EN boards require
     * wake time with EN=0 (allow at least 2 full ms given SysTick phase). */
    TIM12_REG->ccr1 = TIM12_REG->ccr2 = 0;
    if (bridge == BOARD_DRV8874) {
        gpio_set(PI, 7, left > 0);
        gpio_set(PE, 13, right > 0);
    } else {
        gpio_set(PB, 12, left > 0);
        if (compact_tb6612) {
            gpio_set(PF, 1, left < 0);
            gpio_set(PF, 0, right < 0);
            gpio_set(PB, 7, right > 0);
        } else {
            gpio_set(PI, 7, left < 0);
            gpio_set(PE, 13, right < 0);
            gpio_set(PE, 14, right > 0);
        }
    }
    if (bridge != BOARD_DRV8874 || (uint32_t)(ticks_ms - wake_ms) >= 3u) {
        TIM12_REG->ccr1 = ((unsigned)(right < 0 ? -right : right) * 800u) / 1000u;
        TIM12_REG->ccr2 = ((unsigned)(left < 0 ? -left : left) * 800u) / 1000u;
    }
    irq_restore(mask);
    return true;
}
void SysTick_Handler(void)
{
    ++ticks_ms;
    if (guide_pulse_us && (ticks_ms - guide_deadline < UINT32_C(0x80000000) || board_key_pressed()))
        guide_off();
    if (drive_active && ((uint32_t)(ticks_ms - drive_deadline) < 0x80000000u ||
                         board_key_pressed() || board_bridge_faults())) {
        cutoff = true;
        bridge_off();
    }
}
