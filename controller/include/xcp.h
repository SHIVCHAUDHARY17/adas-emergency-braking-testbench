/* Measuring and tuning over CAN: XCP (ASAM MCD-1), the protocol behind tools such as CANape.
 * A tool asks on ID 0x7F0, we answer on 0x7F1. Plain C99, like aeb.h.
 *
 * The tool never sees real memory addresses. It sees two small tables:
 *   0x1000 + 4 * i   limits of the function, can be changed (order of aeb_config_t)
 *   0x2000 + 4 * i   measured values, read only (order of the list below)
 *
 * Safety rules:
 * - A limit can only be changed after unlocking, and only inside its allowed range.
 * - Page 0 holds the original limits and never changes. New limits go to page 1.
 * - The function changes to another page, or takes a new limit, only while the car stands still.
 * - Page 1 is refused if its values do not fit together. */
#ifndef XCP_H
#define XCP_H

#include <stdbool.h>
#include <stdint.h>
#include "aeb.h"

#define XCP_ID_REQUEST 0x7F0u
#define XCP_ID_ANSWER 0x7F1u
#define XCP_LIMITS 16u /* 8 numbers with fraction, then 8 whole numbers, as in aeb_config_t */
#define XCP_LISTS 2u
#define XCP_PARTS 8u   /* messages with measured values, for all lists together */
#define XCP_ENTRIES 7u /* measured pieces per message */

enum {
    XCP_TIME_MS, XCP_SPEED, XCP_ACCELERATION, XCP_ROAD_GRIP, XCP_GAP, XCP_CLOSING_SPEED, XCP_DECISION, XCP_MODE,
    XCP_FAULTS, XCP_BRAKE_REQUEST, XCP_NEEDED_DECEL, XCP_DISAGREE_MS, XCP_SKIPPED, XCP_VALUES
};

typedef struct { uint16_t offset; uint8_t size; } xcp_entry_t; /* place in the table of measured values */
typedef struct { uint8_t entries, filled; xcp_entry_t entry[XCP_ENTRIES]; } xcp_part_t;
typedef struct { uint8_t first, parts; bool selected, running; uint16_t prescaler, wait; } xcp_list_t;

typedef struct {
    bool connected, unlocked;
    bool tuned;     /* the function uses page 1 */
    bool tool_page; /* the tool reads and writes page 1 */
    uint32_t seed;
    bool seed_sent;
    uint32_t pointer; /* address for the next upload or download */
    uint8_t reference[4u * XCP_LIMITS], working[4u * XCP_LIMITS];
    uint8_t measured[4u * XCP_VALUES], sampled[4u * XCP_VALUES];
    xcp_list_t list[XCP_LISTS];
    xcp_part_t part[XCP_PARTS];
    uint8_t lists, parts;
    uint8_t set_list, set_part, set_entry; /* where the next entry is written */
    bool set_valid;
    uint32_t pending; /* one bit for every message that still has to be sent */
    uint32_t skipped; /* samples that were left out because the bus was too slow */
    aeb_frame_t answer;
    bool has_answer;
} xcp_t;

uint32_t xcp_size(void);
void xcp_init(xcp_t *x, const aeb_config_t *limits);

/* Give every message with ID 0x7F0 to this function. It may change the limits of `a`. */
void xcp_on_frame(xcp_t *x, const aeb_frame_t *f, aeb_t *a, uint32_t now_ms);

/* Call after every aeb_step with the status message. Takes one sample of all values. */
void xcp_sample(xcp_t *x, const aeb_t *a, const aeb_frame_t *status, uint32_t now_ms);

/* Call until it returns false. Returns true if `out` must be sent. */
bool xcp_poll(xcp_t *x, aeb_frame_t *out);

/* Allowed range of a limit. Returns false if this limit does not exist. */
bool xcp_range(uint32_t index, float *low, float *high);

/* The answer that unlocks tuning. Our own simple rule: it stops mistakes, not attackers. */
uint32_t xcp_key(uint32_t seed);

#endif
