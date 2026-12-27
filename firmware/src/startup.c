/* First code after power-on: prepare memory and the floating point unit, then call main. */
#include <stdint.h>

extern uint32_t stack_top, data_load, data_start, data_end, bss_start, bss_end;
int main(void);
void systick_handler(void);
void fdcan1_handler(void);

#define CPACR (*(volatile uint32_t *)0xE000ED88u)

__attribute__((noreturn)) static void stop_here(void)
{
    for (;;) { } /* The watchdog restarts the chip. */
}

__attribute__((noreturn)) void reset_handler(void)
{
    CPACR |= 0xFu << 20; /* floating point unit on */
    __asm volatile("dsb\n isb");
    const uint32_t *from = &data_load;
    for (uint32_t *to = &data_start; to < &data_end;) *to++ = *from++;
    for (uint32_t *at = &bss_start; at < &bss_end;) *at++ = 0;
    (void)main();
    stop_here();
}

typedef void (*handler_t)(void);
__attribute__((section(".vectors"), used)) static const handler_t vectors[16 + 32] = {
    [0] = (handler_t)&stack_top,
    [1] = reset_handler,
    [2] = stop_here, [3] = stop_here, [4] = stop_here, [5] = stop_here, [6] = stop_here,
    [11] = stop_here, [12] = stop_here, [14] = stop_here,
    [15] = systick_handler,
    [16 + 19] = fdcan1_handler,
};
