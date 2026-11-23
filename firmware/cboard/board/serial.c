#include "rescue/board.h"
#include "registers.h"

enum { UART_RXNE = 5, UART_TC = 6, UART_TXE = 7, UART_RE = 2, UART_TE = 3 };
typedef struct {
    uint8_t bytes[256];
    volatile uint8_t put, take; /* One producer/consumer per ring, modulo 256. */
} byte_queue_t;
static byte_queue_t cam_rx, cam_tx, servo_rx;
static volatile uint32_t cam_drops, servo_drops;
static bool servo_ready;

static int pop(byte_queue_t *queue)
{
    uint8_t at = queue->take;
    if (at == queue->put)
        return -1;
    __asm volatile("" ::: "memory");
    int value = queue->bytes[at];
    queue->take = (uint8_t)(at + 1u);
    return value;
}

static bool push(byte_queue_t *queue, uint8_t value)
{
    uint8_t at = queue->put;
    uint8_t next = (uint8_t)(at + 1u);
    if (next == queue->take)
        return false;
    queue->bytes[at] = value;
    __asm volatile("" ::: "memory");
    queue->put = next;
    return true;
}

static void nvic_enable(unsigned irq, uint8_t priority)
{
    *(volatile uint8_t *)(uintptr_t)(0xe000e400u + irq) = priority;
    REG32(0xe000e100u + 4u * (irq / 32u)) = BIT(irq % 32u);
}
static void uart_init(usart_regs_t *u, uint32_t baud)
{
    u->brr = (CORE_HZ + baud / 2u) / baud;
    u->cr1 = BIT(13) | BIT(UART_TE) | BIT(UART_RE) | BIT(UART_RXNE);
}

void board_serial_init(bool servo)
{
    gpio_config(PG, 14, ALTERNATE, 8, PULL_UP, false);
    gpio_config(PG, 9, ALTERNATE, 8, PULL_UP, false);
    uart_init(USART6_REG, 115200);
    nvic_enable(71, 0x60);
    servo_ready = servo;
    if (servo) {
        gpio_set(PE, 0, false); /* External half-duplex line driver, active-high TE. */
        gpio_config(PE, 0, OUTPUT, 0, PULL_DOWN, false);
        gpio_config(PE, 1, INPUT, 0, PULL_UP, false);
        gpio_config(PA, 9, ALTERNATE, 7, PULL_UP, false);
        gpio_config(PB, 7, ALTERNATE, 7, PULL_UP, false);
        uart_init(USART1_REG, 1000000u);
        nvic_enable(37, 0x40);
    }
}

static bool received(usart_regs_t *u, uint32_t sr, byte_queue_t *rx)
{
    if (!(sr & (BIT(UART_RXNE) | 15u)))
        return true;
    /* SR followed by DR clears RXNE, ORE, NE, FE and PE. */
    uint8_t value = (uint8_t)u->dr;
    return !(sr & 15u) && push(rx, value);
}
void USART6_IRQHandler(void)
{
    uint32_t sr = USART6_REG->sr;
    if (!received(USART6_REG, sr, &cam_rx)) {
        ++cam_drops;
        board_link_fault_cutoff();
    }
    if ((sr & BIT(UART_TXE)) && (USART6_REG->cr1 & BIT(UART_TXE))) {
        int next = pop(&cam_tx);
        if (next < 0)
            USART6_REG->cr1 &= ~BIT(UART_TXE);
        else
            USART6_REG->dr = (unsigned)next;
    }
}
void USART1_IRQHandler(void)
{
    if (!received(USART1_REG, USART1_REG->sr, &servo_rx))
        ++servo_drops;
}
int board_link_read(void)
{
    return pop(&cam_rx);
}
uint32_t board_link_errors(void)
{
    return cam_drops;
}
bool board_link_write(const uint8_t *p, size_t n)
{
    if (p == NULL || n == 0 || n > (uint8_t)(cam_tx.take - cam_tx.put - 1u))
        return false;
    /* Publish once. RX and safety interrupts remain enabled during copying. */
    uint8_t at = cam_tx.put;
    for (size_t i = 0; i < n; ++i)
        cam_tx.bytes[at++] = p[i];
    uint32_t mask = irq_lock();
    cam_tx.put = at;
    USART6_REG->cr1 |= BIT(UART_TXE);
    irq_restore(mask);
    return true;
}
bool board_servo_write(const uint8_t *p, size_t n)
{
    if (!servo_ready || p == NULL || n == 0 || n > 32)
        return false;
    uint32_t start = cycles();
    USART1_REG->cr1 &= ~BIT(UART_RE);
    gpio_set(PE, 0, true);
    bool sent = true;
    for (size_t i = 0; i < n; ++i) {
        while (!(USART1_REG->sr & BIT(UART_TXE)) && !after_us(start, 600)) {
        }
        if (after_us(start, 600)) {
            sent = false;
            break;
        }
        USART1_REG->dr = p[i];
    }
    while (!(USART1_REG->sr & BIT(UART_TC)) && !after_us(start, 600)) {
    }
    sent = sent && (USART1_REG->sr & BIT(UART_TC));
    gpio_set(PE, 0, false);
    USART1_REG->cr1 |= BIT(UART_RE);
    if (!sent)
        ++servo_drops;
    return sent;
}
int board_servo_read(void)
{
    return servo_ready ? pop(&servo_rx) : -1;
}
uint32_t board_servo_errors(void)
{
    return servo_drops;
}
bool board_home_active(void)
{
    return servo_ready && !gpio_level(PE, 1);
}
