/* Hardware access for the STM32H753. Register names and addresses follow ST's RM0433 manual. */
#ifndef BOARD_H
#define BOARD_H
#include <stdbool.h>
#include <stdint.h>
#include "aeb.h"

void board_init(void);
uint32_t board_millis(void);
bool can_read(aeb_frame_t *frame);          /* false if nothing was received */
bool can_send(const aeb_frame_t *frame);    /* false if all send buffers are busy */
uint32_t can_free(void);                    /* free send buffers */
uint32_t can_lost(void);                    /* received messages that did not fit */
void watchdog_feed(void);
uint32_t board_restarts(void);              /* restarts since power-on, for example by the watchdog */
void uart_text(const char *text);
void uart_number(uint32_t value);
void sleep_until_interrupt(void);
#endif
