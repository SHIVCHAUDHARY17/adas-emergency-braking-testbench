#include "board.h"

#define REG(address) (*(volatile uint32_t *)(address))

/* Clock control */
#define RCC 0x58024400u
#define RCC_CR REG(RCC + 0x00u)
#define RCC_AHB4ENR REG(RCC + 0xE0u)
#define RCC_APB1LENR REG(RCC + 0xE8u)
#define RCC_APB1HENR REG(RCC + 0xECu)

/* Pins: PD0/PD1 CAN, PD8/PD9 serial port */
#define GPIOD 0x58020C00u

/* Serial port 3, for text messages */
#define USART3 0x40004800u

/* Interrupts and the millisecond timer inside the processor */
#define SYST_CSR REG(0xE000E010u)
#define SYST_RVR REG(0xE000E014u)
#define SYST_CVR REG(0xE000E018u)
#define NVIC_ISER0 REG(0xE000E100u)
#define FDCAN1_IRQ 19u

/* Independent watchdog */
#define IWDG 0x58004800u

/* CAN controller and its message memory */
#define FDCAN1 0x4000A000u
#define CCCR REG(FDCAN1 + 0x18u)
#define NBTP REG(FDCAN1 + 0x1Cu)
#define IR REG(FDCAN1 + 0x50u)
#define IE REG(FDCAN1 + 0x54u)
#define ILE REG(FDCAN1 + 0x5Cu)
#define GFC REG(FDCAN1 + 0x80u)
#define RXF0C REG(FDCAN1 + 0xA0u)
#define RXF0S REG(FDCAN1 + 0xA4u)
#define RXF0A REG(FDCAN1 + 0xA8u)
#define RXESC REG(FDCAN1 + 0xBCu)
#define TXBC REG(FDCAN1 + 0xC0u)
#define TXFQS REG(FDCAN1 + 0xC4u)
#define TXESC REG(FDCAN1 + 0xC8u)
#define TXBAR REG(FDCAN1 + 0xD0u)
#define MESSAGE_RAM 0x4000AC00u
#define ELEMENT_BYTES 16u /* 8 header + 8 data */
#define RX_COUNT 32u
#define TX_COUNT 8u
#define TX_OFFSET (RX_COUNT * ELEMENT_BYTES)

#define CORE_HZ 64000000u /* internal clock after reset */

static volatile uint32_t now_ms;
static volatile uint32_t lost;

/* Survives a restart, but is random after power-on. The second value proves that it is valid. */
__attribute__((section(".keep"))) static uint32_t restarts, restarts_inverted;

void systick_handler(void) { now_ms++; }

void fdcan1_handler(void)
{
    if (IR & (1u << 3)) lost++; /* receive buffer was full */
    IR = IR;                    /* writing a 1 clears the flag */
}

uint32_t board_millis(void) { return now_ms; }
uint32_t can_lost(void) { return lost; }
uint32_t board_restarts(void) { return restarts; }
void sleep_until_interrupt(void) { __asm volatile("wfi"); }

static void pin_function(uint32_t port, uint32_t pin, uint32_t function)
{
    volatile uint32_t *mode = &REG(port + 0x00u);
    volatile uint32_t *alternate = &REG(port + (pin < 8u ? 0x20u : 0x24u));
    uint32_t shift = (pin % 8u) * 4u;
    *mode = (*mode & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
    *alternate = (*alternate & ~(0xFu << shift)) | (function << shift);
}

static void can_init(void)
{
    CCCR |= 1u;                /* INIT: stop and configure */
    while (!(CCCR & 1u)) { }
    CCCR |= 2u;                /* CCE: allow changes */
    /* 500 kbit/s from an 8 MHz crystal: 16 time steps per bit, sampled at 87.5 %. */
    NBTP = (0u << 25) | (0u << 16) | (12u << 8) | 1u;
    GFC = 0u;                  /* accept all normal messages into receive buffer 0 */
    RXESC = 0u;                /* 8 data bytes per element */
    TXESC = 0u;
    RXF0C = (RX_COUNT << 16) | 0u;
    TXBC = (TX_COUNT << 24) | TX_OFFSET; /* the start address counts in 4-byte words, bits 15..2 */
    IE = (1u << 0) | (1u << 3);          /* new message, message lost */
    ILE = 1u;
    NVIC_ISER0 = 1u << FDCAN1_IRQ;
    CCCR &= ~1u;               /* go */
}

void board_init(void)
{
    restarts = restarts == ~restarts_inverted ? restarts + 1u : 0u;
    restarts_inverted = ~restarts;
    RCC_CR |= (1u << 18) | (1u << 16);    /* external 8 MHz clock, needed for exact CAN timing */
    RCC_AHB4ENR |= 1u << 3;               /* pins D */
    RCC_APB1LENR |= 1u << 18;             /* serial port 3 */
    RCC_APB1HENR |= 1u << 8;              /* CAN */
    pin_function(GPIOD, 0u, 9u);
    pin_function(GPIOD, 1u, 9u);
    pin_function(GPIOD, 8u, 7u);
    pin_function(GPIOD, 9u, 7u);

    REG(USART3 + 0x0Cu) = CORE_HZ / 115200u;
    REG(USART3 + 0x00u) = (1u << 3) | 1u; /* send, on */

    SYST_RVR = CORE_HZ / 1000u - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 7u;

    can_init();

    REG(IWDG + 0x00u) = 0xCCCCu;          /* start */
    REG(IWDG + 0x00u) = 0x5555u;          /* unlock */
    REG(IWDG + 0x04u) = 2u;               /* 32 kHz / 16 = 2 kHz */
    REG(IWDG + 0x08u) = 100u;             /* 50 ms without a sign of life restarts the chip */
    watchdog_feed();
}

void watchdog_feed(void) { REG(IWDG + 0x00u) = 0xAAAAu; }

bool can_read(aeb_frame_t *frame)
{
    uint32_t state = RXF0S;
    if ((state & 0x7Fu) == 0u) return false;
    uint32_t index = (state >> 8) & 0x3Fu;
    const volatile uint32_t *element = &REG(MESSAGE_RAM + index * ELEMENT_BYTES);
    const uint32_t words[2] = {element[2], element[3]};
    frame->id = (element[0] >> 18) & 0x7FFu;
    frame->dlc = (uint8_t)((element[1] >> 16) & 0xFu);
    for (uint32_t i = 0; i < 8u; i++) frame->data[i] = (uint8_t)(words[i / 4u] >> (8u * (i % 4u)));
    RXF0A = index; /* free this place */
    return true;
}

bool can_send(const aeb_frame_t *frame)
{
    uint32_t state = TXFQS;
    if (state & (1u << 21)) return false; /* full */
    uint32_t index = (state >> 16) & 0x1Fu;
    volatile uint32_t *element = &REG(MESSAGE_RAM + TX_OFFSET + index * ELEMENT_BYTES);
    uint32_t words[2] = {0u, 0u};
    for (uint32_t i = 0; i < 8u; i++) words[i / 4u] |= (uint32_t)frame->data[i] << (8u * (i % 4u));
    element[0] = frame->id << 18;
    element[1] = (uint32_t)frame->dlc << 16;
    element[2] = words[0];
    element[3] = words[1];
    TXBAR = 1u << index;
    return true;
}

uint32_t can_free(void) { return TXFQS & 0x3Fu; }

static void uart_char(char c)
{
    while (!(REG(USART3 + 0x1Cu) & (1u << 7))) { }
    REG(USART3 + 0x28u) = (uint8_t)c;
}

void uart_text(const char *text)
{
    while (*text) uart_char(*text++);
}

void uart_number(uint32_t value)
{
    char digits[10];
    int n = 0;
    do { digits[n++] = (char)('0' + value % 10u); value /= 10u; } while (value);
    while (n) uart_char(digits[--n]);
}
