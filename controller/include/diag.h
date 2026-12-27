/* Fault memory and diagnostics over CAN (UDS, ISO 14229, with ISO-TP transport, ISO 15765-2).
 * A tester asks on ID 0x7E0, we answer on 0x7E8. Plain C99, like aeb.h. */
#ifndef DIAG_H
#define DIAG_H

#include <stdbool.h>
#include <stdint.h>
#include "aeb.h"

#define DIAG_ID_REQUEST 0x7E0u
#define DIAG_ID_ANSWER 0x7E8u
#define DIAG_FAULTS 7u
#define DIAG_BUFFER 64u

/* What was going on when a fault was stored for the first time. */
typedef struct {
    uint32_t time_ms;
    uint16_t speed_cms; /* own speed, cm/s */
    uint16_t gap_cm;    /* last distance to the vehicle ahead */
} diag_snapshot_t;

typedef struct {
    bool failing;           /* fault is present now */
    bool stored;            /* fault was present long enough */
    bool counted;           /* this occurrence is already in the count */
    uint32_t since_ms;
    uint8_t count;          /* how often it lasted long enough, at most 255 */
    diag_snapshot_t snapshot;
} diag_fault_t;

typedef struct {
    diag_fault_t fault[DIAG_FAULTS];
    uint8_t session;
    uint32_t last_request_ms;
    /* answer in progress */
    uint8_t answer[DIAG_BUFFER];
    uint16_t length, sent;
    uint8_t sequence, block_left;
    bool waiting_for_flow, block_limited;
    uint32_t gap_ms, next_ms, wait_since_ms;
} diag_t;

uint32_t diag_size(void);
void diag_init(diag_t *d);

/* Call after every aeb_step with the fault byte of the status message. */
void diag_update(diag_t *d, uint8_t faults, const diag_snapshot_t *now);

/* Give every message with ID 0x7E0 to this function. */
void diag_on_frame(diag_t *d, const aeb_frame_t *f, uint32_t now_ms);

/* Call often. Returns true if `out` must be sent. */
bool diag_poll(diag_t *d, uint32_t now_ms, aeb_frame_t *out);

/* Fault code (3 bytes) of a fault bit. Our own numbers, see diag.c. */
uint32_t diag_code(uint32_t index);

#endif
