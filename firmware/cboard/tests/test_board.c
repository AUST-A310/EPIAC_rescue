/* Run the physical motor driver against an F407 register bank. Including the
 * target translation unit lets the wraparound case set its private tick epoch
 * without exporting a setter on the real board. No physical I/O is performed. */
#define RESCUE_MMIO_TEST
#include "../board/board.c"
#include <assert.h>
#include <string.h>

enum {
    APB_BASE = 0x40000000u,
    GPIOA = 0x40020000u,
    GPIOB = 0x40020400u,
    GPIOE = 0x40021000u,
    GPIOF = 0x40021400u,
    GPIOI = 0x40022000u,
    PWM_BASE = 0x40001800u,
    GUIDE_BASE = 0x40000c00u
};
static uint32_t peripheral[0x24000 / 4];
static uint32_t system_control[0x10000 / 4];
static uint32_t rng[3];

static uint32_t *apb(uintptr_t address)
{
    assert(address >= APB_BASE && address < APB_BASE + sizeof(peripheral));
    return &peripheral[(address - APB_BASE) / 4];
}

void *board_test_address(uintptr_t address)
{
    assert((address & 3u) == 0);
    /* Apply write-only GPIO BSRR side effects to the output latch. Test code
     * drives input levels independently, as the external switch/fault lines do. */
    for (unsigned port = 0; port < 9; ++port) {
        uintptr_t gpio = GPIOA + 0x400u * port;
        uint32_t *bsrr = apb(gpio + 0x18u);
        uint32_t *odr = apb(gpio + 0x14u);
        *odr = (*odr & ~(*bsrr >> 16)) | (*bsrr & 0xffffu);
        *bsrr = 0;
    }
    if (address >= APB_BASE && address < APB_BASE + sizeof(peripheral)) {
        if (address == 0x40023800u && (*apb(address) & BIT(24)))
            *apb(address) |= BIT(25);
        return apb(address);
    }
    if (address >= 0xe0000000u && address < 0xe0010000u) {
        uint32_t *word = &system_control[(address - 0xe0000000u) / 4u];
        if (address == 0xe0001004u)
            *word += 16; /* DWT advances 1 us per access. */
        return word;
    }
    assert(address >= 0x50060800u && address < 0x50060800u + sizeof(rng));
    return &rng[(address - 0x50060800u) / 4u];
}

/* Peripheral setup unrelated to wheel control is exercised elsewhere/on board. */
void board_serial_init(bool servo)
{
    (void)servo;
}
void board_bus_init(bool i2c)
{
    (void)i2c;
}
void board_sensors_init(void) {}

static bool pin_out(uintptr_t gpio, unsigned pin)
{
    return (REG32(gpio + 0x14u) & BIT(pin)) != 0;
}
static void pin_in(uintptr_t gpio, unsigned pin, bool high)
{
    if (high)
        REG32(gpio + 0x10u) |= BIT(pin);
    else
        REG32(gpio + 0x10u) &= ~BIT(pin);
}
static void verify_output(unsigned left, unsigned right, bool enabled)
{
    /* Register addresses come from RM0090, independent of the production
     * timer_regs_t layout. Physical B is CH2; physical A is CH1. */
    assert(REG32(PWM_BASE + 0x38u) == left);
    assert(REG32(PWM_BASE + 0x34u) == right);
    assert(pin_out(GPIOB, 13) == enabled);
}

static void verify_tb6612(bool compact)
{
    assert(board_drive_until(+250, -500, 200));
    verify_output(200, 400, true);
    assert(pin_out(GPIOB, 12));
    if (compact) {
        assert(!pin_out(GPIOF, 1) && pin_out(GPIOF, 0) && !pin_out(GPIOB, 7));
    } else {
        assert(!pin_out(GPIOI, 7) && pin_out(GPIOE, 13) && !pin_out(GPIOE, 14));
    }
    assert(board_drive_until(-750, +125, 200));
    verify_output(600, 100, true);
    assert(!pin_out(GPIOB, 12));
    if (compact) {
        assert(pin_out(GPIOF, 1) && !pin_out(GPIOF, 0) && pin_out(GPIOB, 7));
        assert(((REG32(GPIOE) >> 26) & 0xfu) == 0 && ((REG32(GPIOI) >> 14) & 3u) == 0);
        assert(!pin_out(GPIOA, 9)); /* Direction traffic must not reach the servo. */
    } else {
        assert(pin_out(GPIOI, 7) && !pin_out(GPIOE, 13) && pin_out(GPIOE, 14));
    }
    assert(board_drive_until(0, +1000, 200));
    verify_output(0, 800, true);
    assert(board_drive_until(-1000, 0, 200));
    verify_output(800, 0, true);
    assert(board_drive_until(0, 0, 0));
    verify_output(0, 0, false);

    ticks_ms = UINT32_MAX - 1u;
    assert(board_drive_until(100, 100, 1u));
    SysTick_Handler();
    SysTick_Handler();
    verify_output(80, 80, true);
    SysTick_Handler(); /* Absolute deadline 1, before local 50 ms lease. */
    verify_output(0, 0, false);
    assert(board_drive_tripped() && board_drive_clear_trip());
    assert(!board_drive_until(100, 100, board_millis() - 1u));
    verify_output(0, 0, false);
    assert(board_drive_clear_trip());

    assert(board_drive_until(100, 100, board_millis() + 500u));
    for (unsigned i = 0; i < 49; ++i)
        SysTick_Handler();
    verify_output(80, 80, true);
    SysTick_Handler();
    verify_output(0, 0, false);
    assert(board_drive_clear_trip());

    assert(board_drive_until(100, 100, board_millis() + 50u));
    pin_in(GPIOA, 0, false);
    SysTick_Handler();
    verify_output(0, 0, false);
    assert(board_drive_tripped() && !board_drive_clear_trip());
    pin_in(GPIOA, 0, true);
    assert(board_drive_clear_trip());
    assert(board_drive_until(100, 100, board_millis() + 50u));
    board_link_fault_cutoff();
    verify_output(0, 0, false);
    assert(board_drive_tripped());
}

static void verify_drv8874(void)
{
    assert(((REG32(GPIOB) >> 24) & 3u) == 0); /* PB12 and PE14 are inputs. */
    assert(((REG32(GPIOE) >> 28) & 3u) == 0);
    for (unsigned side = 0; side < 2; ++side) {
        assert(board_drive_until(100, -200, board_millis() + 20u));
        verify_output(0, 0, true); /* nSLEEP high, both EN at zero. */
        assert(pin_out(GPIOI, 7) && !pin_out(GPIOE, 13));
        for (unsigned ms = 0; ms < 2; ++ms) {
            SysTick_Handler();
            assert(board_drive_until(100, -200, board_millis() + 20u));
            verify_output(0, 0, true);
        }
        SysTick_Handler();
        assert(board_drive_until(-100, 200, board_millis() + 20u));
        verify_output(80, 160, true);
        assert(!pin_out(GPIOI, 7) && pin_out(GPIOE, 13));
        uintptr_t port = side == 0 ? GPIOB : GPIOE;
        unsigned pin = side == 0 ? 12 : 14;
        pin_in(port, pin, false);
        assert(board_bridge_faults() == BIT(side));
        SysTick_Handler();
        verify_output(0, 0, false);
        assert(board_drive_tripped() && !board_drive_clear_trip());
        pin_in(port, pin, true);
        assert(board_drive_clear_trip());
    }
}

static void guide_event(uint32_t flags, uint32_t count)
{
    REG32(GUIDE_BASE + 0x10u) = flags;
    REG32(GUIDE_BASE + 0x24u) = count;
    TIM5_IRQHandler();
}

static void verify_guide_pwm(void)
{
    assert(REG32(GUIDE_BASE + 0x28u) == 15u);    /* 1 MHz */
    assert(REG32(GUIDE_BASE + 0x2cu) == 19999u); /* 20 ms */
    assert((REG32(0xe000e104u) & BIT(18)) != 0); /* IRQ 50 */
    guide_event(1, 0);
    assert(!pin_out(GPIOA, 9));
    assert(!board_drive_until(100, 100, board_millis() + 20));
    verify_output(0, 0, false);
    assert(board_drive_clear_trip());
    assert(!board_guide_until(400, board_millis() + 10));
    assert(!board_guide_until(1500, board_millis() + 151));

    ticks_ms = UINT32_MAX - 1u;
    assert(board_guide_until(1500, 1u));
    guide_event(1, 17);
    assert(pin_out(GPIOA, 9) && REG32(GUIDE_BASE + 0x34u) == 1517);
    assert(board_guide_until(1560, 1u));
    assert(REG32(GUIDE_BASE + 0x34u) == 1517); /* A renewal waits for the next rising edge. */
    guide_event(2, 1517);
    assert(!pin_out(GPIOA, 9));
    guide_event(1, 0);
    assert(pin_out(GPIOA, 9) && REG32(GUIDE_BASE + 0x34u) == 1560);
    SysTick_Handler();
    guide_event(2, 1560);
    assert(!pin_out(GPIOA, 9));
    guide_event(1, 0); /* Two ms left: do not start a pulse without a full margin. */
    assert(!pin_out(GPIOA, 9));
    SysTick_Handler();
    SysTick_Handler();
    guide_event(1, 0);
    assert(!pin_out(GPIOA, 9));

    assert(board_guide_until(1500, board_millis() + 100));
    guide_event(1, 70);
    assert(!pin_out(GPIOA, 9));
    guide_event(3, 0); /* Pending compare and update may coalesce on late service. */
    assert(!pin_out(GPIOA, 9));
    guide_event(1, 0);
    assert(pin_out(GPIOA, 9));
    pin_in(GPIOA, 0, false);
    SysTick_Handler();
    assert(pin_out(GPIOA, 9)); /* Finish the last pulse at its commanded width. */
    guide_event(2, 1500);
    assert(!pin_out(GPIOA, 9));
    pin_in(GPIOA, 0, true);
    guide_event(1, 0);
    assert(!pin_out(GPIOA, 9));
    assert(board_guide_until(1500, board_millis() + 100));
    guide_event(1, 0);
    board_link_fault_cutoff();
    guide_event(2, 1500);
    assert(!pin_out(GPIOA, 9));
    guide_event(1, 0);
    assert(!pin_out(GPIOA, 9));
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const bool use_drv = strcmp(argv[1], "drv8874") == 0;
    const bool use_guide = strcmp(argv[1], "guide") == 0;
    const bool compact = use_guide || strcmp(argv[1], "compact") == 0;
    assert(use_drv || compact || strcmp(argv[1], "tb6612") == 0);
    pin_in(GPIOA, 0, true);
    pin_in(GPIOB, 12, true);
    pin_in(GPIOE, 14, true);
    board_config_t config = {.driver = use_drv ? BOARD_DRV8874 : BOARD_TB6612,
                             .compact_tb6612 = compact, .guide_pwm = use_guide};
    assert(board_init(config));
    verify_output(0, 0, false);
    assert(REG32(PWM_BASE + 0x2cu) == 799u);            /* ARR */
    assert(REG32(PWM_BASE + 0x18u) == 0x6060u);         /* CCMR1 PWM1 on CH1/CH2 */
    assert((REG32(PWM_BASE + 0x20u) & 0x11u) == 0x11u); /* CCER */
    assert((REG32(GPIOB + 0x24u) >> 24) == 0x99u);      /* PB14/PB15 AF9 */
    assert((REG32(GPIOB) >> 28) == 0xau);               /* PB14/PB15 alternate mode */
    REG32(0x40010424u) = 0xff12u;                       /* TIM8 CNT = physical left */
    REG32(0x40010024u) = 0x0123u;                       /* TIM1 CNT = physical right */
    uint16_t left, right;
    board_encoder_raw(&left, &right);
    assert(left == 0xff12u && right == 0x0123u);
    if (use_drv)
        verify_drv8874();
    else if (use_guide)
        verify_guide_pwm();
    else {
        assert(!board_guide_until(1500, board_millis() + 100));
        verify_tb6612(compact);
    }
    return 0;
}
