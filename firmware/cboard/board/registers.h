#ifndef RESCUE_F407_REGISTERS_H
#define RESCUE_F407_REGISTERS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The register names and offsets follow STM32F4 RM0090. Only the registers
 * used by this board are described. All addresses are peripheral bus addresses. */
#ifdef RESCUE_MMIO_TEST
/* Host register bank models addresses and BSRR writes. Timer register offsets
 * and all GPIO, bridge and deadline code are shared with the target. */
void *board_test_address(uintptr_t address);
#define F407_ADDRESS(addr) board_test_address(addr)
#else
#define F407_ADDRESS(addr) ((void *)(uintptr_t)(addr))
#endif
#define REG32(addr) (*(volatile uint32_t *)F407_ADDRESS(addr))
#define BIT(n) (UINT32_C(1) << (n))
#define RCC_BASE 0x40023800u
#define RCC_AHB1ENR REG32(RCC_BASE + 0x30u)
#define RCC_AHB2ENR REG32(RCC_BASE + 0x34u)
#define RCC_APB1ENR REG32(RCC_BASE + 0x40u)
#define RCC_APB2ENR REG32(RCC_BASE + 0x44u)
#define GPIO_BASE(port) (0x40020000u + (unsigned)(port) * 0x400u)
enum gpio_port { PA, PB, PC, PD, PE, PF, PG, PH, PI };
enum gpio_mode { INPUT, OUTPUT, ALTERNATE, ANALOG };
enum gpio_pull { FLOATING, PULL_UP, PULL_DOWN };
enum { CORE_HZ = 16000000u };

static inline void gpio_set(enum gpio_port p, unsigned pin, bool high)
{
    REG32(GPIO_BASE(p) + 0x18u) = high ? BIT(pin) : BIT(pin + 16u);
}

static inline bool gpio_level(enum gpio_port p, unsigned pin)
{
    return (REG32(GPIO_BASE(p) + 0x10u) & BIT(pin)) != 0;
}

void gpio_config(enum gpio_port p, unsigned pin, enum gpio_mode mode, unsigned af,
                 enum gpio_pull pull, bool open_drain);
static inline uint32_t cycles(void)
{
    return REG32(0xe0001004u);
}
static inline bool after_us(uint32_t start, unsigned us)
{
    return (uint32_t)(cycles() - start) >= us * (CORE_HZ / 1000000u);
}
static inline void delay_us(unsigned us)
{
    uint32_t start = cycles();
    while (!after_us(start, us)) {
    }
}
static inline uint32_t irq_lock(void)
{
#ifdef RESCUE_MMIO_TEST
    return 0; /* Host test calls interrupt handlers synchronously. */
#else
    uint32_t prior;
    __asm volatile("mrs %0,primask\n cpsid i" : "=r"(prior)::"memory");
    return prior;
#endif
}
static inline void nvic_enable(unsigned irq, uint8_t priority)
{
    /* NVIC IPR uses byte lanes in a word-aligned MMIO register. */
    volatile uint8_t *priorities = F407_ADDRESS(0xe000e400u + (irq & ~3u));
    priorities[irq & 3u] = priority;
    REG32(0xe000e100u + 4u * (irq / 32u)) = BIT(irq % 32u);
}

static inline void irq_restore(uint32_t prior)
{
#ifdef RESCUE_MMIO_TEST
    (void)prior;
#else
    __asm volatile("msr primask,%0" ::"r"(prior) : "memory");
#endif
}

typedef struct {
    volatile uint32_t cr1, cr2, smcr, dier, sr, egr, ccmr1, ccmr2, ccer, cnt, psc, arr;
    volatile uint32_t rcr, ccr1, ccr2, ccr3, ccr4;
} timer_regs_t;
#define TIM1_REG ((timer_regs_t *)F407_ADDRESS(0x40010000u))
#define TIM8_REG ((timer_regs_t *)F407_ADDRESS(0x40010400u))
#define TIM12_REG ((timer_regs_t *)F407_ADDRESS(0x40001800u))
#define TIM4_REG ((timer_regs_t *)F407_ADDRESS(0x40000800u))
#define TIM5_REG ((timer_regs_t *)F407_ADDRESS(0x40000c00u))
typedef struct {
    volatile uint32_t sr, dr, brr, cr1, cr2, cr3, gtpr;
} usart_regs_t;
#define USART1_REG ((usart_regs_t *)0x40011000u)
#define USART6_REG ((usart_regs_t *)0x40011400u)

void board_serial_init(bool servo);
void board_bus_init(bool i2c);
bool compass_write(uint8_t reg, uint8_t value);
bool compass_read(uint8_t reg, uint8_t *data, size_t n);
void board_sensors_init(void);
void board_link_fault_cutoff(void);

#endif
