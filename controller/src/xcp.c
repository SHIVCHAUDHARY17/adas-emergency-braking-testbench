#include "xcp.h"

#include <stddef.h>
#include <string.h>

#define LIMITS_AT 0x1000u
#define VALUES_AT 0x2000u
#define NAME_AT 0x3000u
#define FLOATS 8u /* the first 8 limits have a fraction */
#define STANDSTILL 0.1f

/* The limits are copied as plain bytes, so their order must be exactly 16 times 4 bytes. */
typedef char check_layout[(sizeof(aeb_config_t) == 4u * XCP_LIMITS &&
                           offsetof(aeb_config_t, confirm_frames) == 4u * FLOATS) ? 1 : -1];

enum {
    OK = 0xFF, PROBLEM = 0xFE,
    E_SYNCH = 0x00, E_DAQ_ACTIVE = 0x11, E_UNKNOWN = 0x20, E_SYNTAX = 0x21, E_RANGE = 0x22, E_WRITE_PROTECTED = 0x23,
    E_DENIED = 0x24, E_LOCKED = 0x25, E_PAGE = 0x26, E_MODE = 0x27, E_SEGMENT = 0x28, E_SEQUENCE = 0x29,
    E_DAQ_CONFIG = 0x2A, E_MEMORY = 0x30
};

static const char name[] = "brakeguard"; /* name of the A2L file */

/* Same order as aeb_config_t. Outside of these ranges the function could become dangerous. */
static const float range[XCP_LIMITS][2] = {
    {3.0f, 8.5f},   /* brake_threshold */
    {3.0f, 9.5f},   /* max_brake */
    {0.05f, 1.0f},  /* brake_delay_s */
    {0.3f, 2.5f},   /* warn_lead_s */
    {0.5f, 5.0f},   /* standstill_gap_m */
    {1.0f, 10.0f},  /* min_ego_speed */
    {0.3f, 5.0f},   /* min_closing */
    {10.0f, 100.0f},/* blind_max_gap_m */
    {1.0f, 5.0f},   /* confirm_frames */
    {3.0f, 20.0f},  /* frozen_frames */
    {100.0f, 500.0f}, {100.0f, 500.0f}, {40.0f, 300.0f}, /* timeouts: radar, camera, vehicle */
    {100.0f, 2000.0f}, {200.0f, 5000.0f}, {250.0f, 3000.0f} /* warn_hold, fault_hold, blind */
};

uint32_t xcp_size(void) { return (uint32_t)sizeof(xcp_t); }
uint32_t xcp_key(uint32_t seed) { return (seed ^ 0x5AC3E10Fu) * 2654435761u; }

bool xcp_range(uint32_t index, float *low, float *high)
{
    if (index >= XCP_LIMITS) { return false; }
    *low = range[index][0];
    *high = range[index][1];
    return true;
}

void xcp_init(xcp_t *x, const aeb_config_t *limits)
{
    (void)memset(x, 0, sizeof(*x));
    (void)memcpy(x->reference, limits, sizeof(x->reference));
    (void)memcpy(x->working, limits, sizeof(x->working));
    x->seed = 0x1D872B41u;
}

static uint32_t get(const uint8_t *p, uint32_t bytes)
{
    uint32_t v = 0u;
    for (uint32_t left = bytes; left > 0u; left--) { v = (v << 8) | p[left - 1u]; }
    return v;
}

static void answer(xcp_t *x, const uint8_t *data, uint32_t length)
{
    (void)memset(&x->answer, 0, sizeof(x->answer));
    x->answer.id = XCP_ID_ANSWER;
    x->answer.dlc = 8u;
    x->answer.data[0] = OK;
    for (uint32_t i = 0; i < length; i++) { x->answer.data[1u + i] = data[i]; }
    x->has_answer = true;
}

static void refuse(xcp_t *x, uint8_t reason)
{
    answer(x, &reason, 1u);
    x->answer.data[0] = PROBLEM;
}

/* --- Reading and tuning --------------------------------------------------------------------- */

static const uint8_t *find(const xcp_t *x, uint32_t address, uint32_t bytes)
{
    const struct { uint32_t at, size; const uint8_t *data; } area[] = {
        {LIMITS_AT, sizeof(x->working), x->tool_page ? x->working : x->reference},
        {VALUES_AT, sizeof(x->measured), x->measured},
        {NAME_AT, sizeof(name) - 1u, (const uint8_t *)name}};
    for (uint32_t i = 0; i < 3u; i++) {
        if ((address >= area[i].at) && ((address - area[i].at) < area[i].size) &&
            (bytes <= (area[i].size - (address - area[i].at)))) { return &area[i].data[address - area[i].at]; }
    }
    return NULL;
}

static void upload(xcp_t *x, uint32_t bytes)
{
    const uint8_t *data = find(x, x->pointer, bytes);
    if ((bytes == 0u) || (bytes > 7u)) { refuse(x, E_RANGE); return; }
    if (!data) { refuse(x, E_DENIED); return; }
    answer(x, data, bytes);
    x->pointer += bytes;
}

static bool in_range(uint32_t index, const uint8_t *data)
{
    float value;
    if (index < FLOATS) {
        (void)memcpy(&value, data, 4u);
    } else {
        value = (float)get(data, 4u);
    }
    return (value >= range[index][0]) && (value <= range[index][1]); /* also false if it is not a number */
}

/* Never change a running function: only while the car stands still, and never during braking. */
static bool may_change(const aeb_t *a) { return (a->ego_speed < STANDSTILL) && (a->decision == AEB_NONE); }

static void use(aeb_t *a, const uint8_t *page) { (void)memcpy(&a->cfg, page, sizeof(a->cfg)); }

/* The brakes must be able to do more than the limit asks for. Otherwise we always brake too late. */
static bool fits_together(const uint8_t *page)
{
    aeb_config_t c;
    (void)memcpy(&c, page, sizeof(c));
    return c.brake_threshold <= (c.max_brake - 0.5f);
}

static void download(xcp_t *x, const uint8_t *data, uint32_t bytes, aeb_t *a)
{
    uint32_t offset = x->pointer - LIMITS_AT;
    if ((x->pointer < LIMITS_AT) || (offset >= sizeof(x->working)) || !x->tool_page) { refuse(x, E_WRITE_PROTECTED); return; }
    if ((bytes != 4u) || ((offset % 4u) != 0u)) { refuse(x, E_DENIED); return; } /* only whole values */
    if (!x->unlocked) { refuse(x, E_LOCKED); return; }
    if (!in_range(offset / 4u, data)) { refuse(x, E_RANGE); return; }
    uint8_t changed[4u * XCP_LIMITS];
    (void)memcpy(changed, x->working, sizeof(changed));
    (void)memcpy(&changed[offset], data, 4u);
    if (x->tuned && (!may_change(a) || !fits_together(changed))) { refuse(x, E_DENIED); return; }
    (void)memcpy(x->working, changed, sizeof(changed));
    if (x->tuned) { use(a, x->working); }
    x->pointer += 4u;
    answer(x, NULL, 0u);
}

/* q[1]: 0x01 switches the function, 0x02 the tool. There is only one segment. */
static void set_page(xcp_t *x, const uint8_t *q, aeb_t *a)
{
    bool page = q[3] == 1u;
    if ((q[1] & 0x03u) == 0u) { refuse(x, E_MODE); return; }
    if ((q[2] != 0u) && !(q[1] & 0x80u)) { refuse(x, E_SEGMENT); return; }
    if (q[3] > 1u) { refuse(x, E_PAGE); return; }
    if ((q[1] & 0x01u) != 0u) {
        if (!x->unlocked) { refuse(x, E_LOCKED); return; }
        if (!may_change(a)) { refuse(x, E_DENIED); return; }
        if (page && !fits_together(x->working)) { refuse(x, E_PAGE); return; }
        x->tuned = page;
        use(a, page ? x->working : x->reference);
    }
    if ((q[1] & 0x02u) != 0u) { x->tool_page = page; }
    answer(x, NULL, 0u);
}

static void unlock(xcp_t *x, const uint8_t *q)
{
    if (!x->seed_sent) { refuse(x, E_SEQUENCE); return; }
    x->seed_sent = false;
    if ((q[1] != 4u) || (get(&q[2], 4u) != xcp_key(x->seed))) {
        refuse(x, E_LOCKED);
        x->connected = false; /* as the standard demands */
        return;
    }
    x->unlocked = true;
    answer(x, (const uint8_t[]){0u}, 1u); /* nothing is locked any more */
}

/* --- Measuring: the tool chooses values, we send them every 10 ms ---------------------------- */

static bool measuring(const xcp_t *x)
{
    for (uint32_t i = 0; i < x->lists; i++) { if (x->list[i].running) { return true; } }
    return false;
}

static void free_lists(xcp_t *x)
{
    (void)memset(x->list, 0, sizeof(x->list));
    (void)memset(x->part, 0, sizeof(x->part));
    x->parts = 0u;
    x->lists = 0u;
    x->pending = 0u;
    x->set_valid = false;
}

static void start(xcp_list_t *l)
{
    l->running = true;
    l->wait = 0u;
}

static void stop(xcp_t *x, xcp_list_t *l)
{
    l->running = false;
    for (uint32_t i = l->first; i < ((uint32_t)l->first + l->parts); i++) { x->pending &= ~(1u << i); }
}

static bool complete(const xcp_t *x, const xcp_list_t *l)
{
    for (uint32_t i = l->first; i < ((uint32_t)l->first + l->parts); i++) {
        if ((x->part[i].filled != (uint8_t)((1u << x->part[i].entries) - 1u)) || (x->part[i].entries == 0u)) { return false; }
    }
    return l->parts != 0u;
}

static void write_entry(xcp_t *x, const uint8_t *q)
{
    uint32_t size = q[2], address = get(&q[4], 4u), offset = address - VALUES_AT, used = 0u;
    if (!x->set_valid) { refuse(x, E_SEQUENCE); return; }
    xcp_part_t *p = &x->part[x->list[x->set_list].first + x->set_part];
    if ((q[1] != 0xFFu) || (size == 0u) || (size > 4u)) { refuse(x, E_RANGE); return; }
    if ((address < VALUES_AT) || !find(x, address, size) || (offset >= sizeof(x->measured))) { refuse(x, E_DENIED); return; }
    for (uint32_t i = 0; i < p->entries; i++) { if (i != x->set_entry) { used += p->entry[i].size; } }
    if ((used + size) > 7u) { refuse(x, E_DAQ_CONFIG); return; } /* the first byte is the number of the message */
    p->entry[x->set_entry].offset = (uint16_t)offset;
    p->entry[x->set_entry].size = (uint8_t)size;
    p->filled |= (uint8_t)(1u << x->set_entry);
    x->set_entry++;
    x->set_valid = x->set_entry < p->entries;
    answer(x, NULL, 0u);
}

static bool measure_command(xcp_t *x, const uint8_t *q)
{
    uint32_t number = get(&q[2], 2u); /* most commands name a list here */
    bool configures = ((q[0] >= 0xD3u) && (q[0] <= 0xD6u)) || ((q[0] >= 0xE0u) && (q[0] <= 0xE3u));
    if (configures && measuring(x)) { refuse(x, E_DAQ_ACTIVE); return true; }
    xcp_list_t *l = (number < x->lists) ? &x->list[number] : NULL;
    switch (q[0]) {
    case 0xDAu: /* what can you do? dynamic lists with a prescaler, one event */
        answer(x, (const uint8_t[]){0x03u, XCP_LISTS, 0u, 1u, 0u, 0u, 0u}, 7u);
        return true;
    case 0xD9u: /* pieces of 1 to 4 bytes, no time stamp */
        answer(x, (const uint8_t[]){1u, 4u, 1u, 0u, 0u, 0u, 0u}, 7u);
        return true;
    case 0xD7u: /* event 0: every 10 ms (unit 6: 1 ms) */
        if (number != 0u) { refuse(x, E_RANGE); return true; }
        answer(x, (const uint8_t[]){0x04u, XCP_LISTS, 0u, 10u, 6u, 0u, 0u}, 7u);
        return true;
    case 0xD6u:
        free_lists(x);
        answer(x, NULL, 0u);
        return true;
    case 0xD5u: /* how many lists */
        if (x->lists != 0u) { refuse(x, E_SEQUENCE); return true; }
        if (number > XCP_LISTS) { refuse(x, E_MEMORY); return true; }
        x->lists = (uint8_t)number;
        answer(x, NULL, 0u);
        return true;
    case 0xD4u: /* how many messages in this list */
        if (!l) { refuse(x, E_RANGE); return true; }
        if (l->parts != 0u) { refuse(x, E_SEQUENCE); return true; }
        if (q[4] > (XCP_PARTS - x->parts)) { refuse(x, E_MEMORY); return true; }
        l->first = x->parts;
        l->parts = q[4];
        x->parts = (uint8_t)(x->parts + q[4]);
        answer(x, NULL, 0u);
        return true;
    case 0xD3u: /* how many pieces in this message */
        if (!l || (q[4] >= l->parts)) { refuse(x, E_RANGE); return true; }
        if ((q[5] == 0u) || (q[5] > XCP_ENTRIES)) { refuse(x, E_MEMORY); return true; }
        x->part[l->first + q[4]].entries = q[5];
        x->part[l->first + q[4]].filled = 0u;
        answer(x, NULL, 0u);
        return true;
    case 0xE3u: /* clear one list */
        if (!l) { refuse(x, E_RANGE); return true; }
        for (uint32_t i = 0; i < l->parts; i++) { x->part[l->first + i].filled = 0u; }
        answer(x, NULL, 0u);
        return true;
    case 0xE2u: /* where the next piece goes */
        x->set_valid = l && (q[4] < l->parts) && (q[5] < x->part[l->first + q[4]].entries);
        if (!x->set_valid) { refuse(x, E_RANGE); return true; }
        x->set_list = (uint8_t)number; x->set_part = q[4]; x->set_entry = q[5];
        answer(x, NULL, 0u);
        return true;
    case 0xE1u:
        write_entry(x, q);
        return true;
    case 0xE0u: /* only sending, no time stamp, event 0 */
        if (!l || (get(&q[4], 2u) != 0u) || (q[6] == 0u)) { refuse(x, E_RANGE); return true; }
        if ((q[1] & 0x33u) != 0u) { refuse(x, E_MODE); return true; }
        l->prescaler = q[6];
        answer(x, NULL, 0u);
        return true;
    case 0xDEu: /* one list: 0 stop, 1 start, 2 select */
        if (!l) { refuse(x, E_RANGE); return true; }
        if (q[1] > 2u) { refuse(x, E_MODE); return true; }
        if ((q[1] != 0u) && !complete(x, l)) { refuse(x, E_DAQ_CONFIG); return true; }
        if (q[1] == 0u) { stop(x, l);
        } else if (q[1] == 1u) { start(l);
        } else { l->selected = true;
}
        answer(x, &l->first, 1u);
        return true;
    case 0xDDu: /* all lists: 0 stop all, 1 start selected, 2 stop selected */
        if (q[1] > 2u) { refuse(x, E_MODE); return true; }
        for (uint32_t i = 0; i < x->lists; i++) {
            if ((q[1] == 0u) || ((q[1] == 2u) && x->list[i].selected)) { stop(x, &x->list[i]); }
            if ((q[1] == 1u) && x->list[i].selected) { start(&x->list[i]); }
            x->list[i].selected = false;
        }
        answer(x, NULL, 0u);
        return true;
    default:
        return false;
    }
}

/* --- Commands ------------------------------------------------------------------------------- */

void xcp_on_frame(xcp_t *x, const aeb_frame_t *f, aeb_t *a, uint32_t now_ms)
{
    if ((f->id != XCP_ID_REQUEST) || (f->dlc == 0u) || (f->dlc > 8u)) { return; }
    uint8_t q[8] = {0}; /* bytes that are not sent count as 0 */
    (void)memcpy(q, f->data, f->dlc);
    if (q[0] == 0xFFu) { /* connect: tuning and measuring, 8 bytes per message, version 1 */
        x->connected = true;
        x->tool_page = false;
        x->seed_sent = false;
        x->unlocked = false;
        free_lists(x);
        answer(x, (const uint8_t[]){0x05u, 0x00u, 8u, 8u, 0u, 1u, 1u}, 7u);
        return;
    }
    if (!x->connected) { return; }

    switch (q[0]) {
    case 0xFEu: /* disconnect. The chosen page stays. */
        free_lists(x);
        x->unlocked = false;
        x->connected = false;
        answer(x, NULL, 0u);
        break;
    case 0xFDu: /* status: running measurement, locked resources */
        answer(x, (const uint8_t[]){measuring(x) ? 0x40u : 0u, x->unlocked ? 0u : 1u, 0u, 0u, 0u}, 5u);
        break;
    case 0xFCu: refuse(x, E_SYNCH); break;
    case 0xFAu: /* name of the A2L file, read it with upload */
        if (q[1] > 1u) { answer(x, (const uint8_t[]){0u, 0u, 0u, 0u, 0u, 0u, 0u}, 7u); break; }
        x->pointer = NAME_AT;
        answer(x, (const uint8_t[]){0u, 0u, 0u, sizeof(name) - 1u, 0u, 0u, 0u}, 7u);
        break;
    case 0xF8u: { /* seed for unlocking */
        if ((q[1] != 0u) || (q[2] != 1u)) { refuse(x, E_RANGE); break; }
        if (x->unlocked) { answer(x, (const uint8_t[]){0u}, 1u); break; }
        x->seed = (x->seed * 1664525u) + 1013904223u + now_ms;
        x->seed_sent = true;
        answer(x, (const uint8_t[]){4u, (uint8_t)x->seed, (uint8_t)(x->seed >> 8), (uint8_t)(x->seed >> 16),
                                    (uint8_t)(x->seed >> 24)}, 5u);
        break;
    }
    case 0xF7u: unlock(x, q); break;
    case 0xF6u:
        x->pointer = get(&q[4], 4u);
        answer(x, NULL, 0u);
        break;
    case 0xF5u: upload(x, q[1]); break;
    case 0xF4u:
        x->pointer = get(&q[4], 4u);
        upload(x, q[1]);
        break;
    case 0xF0u: download(x, &q[2], q[1], a); break;
    case 0xEBu: set_page(x, q, a); break;
    case 0xEAu:
        if (q[2] != 0u) { refuse(x, E_SEGMENT); break; }
        if ((q[1] != 1u) && (q[1] != 2u)) { refuse(x, E_MODE); break; }
        answer(x, (const uint8_t[]){0u, 0u, ((q[1] == 1u) ? x->tuned : x->tool_page) ? 1u : 0u}, 3u);
        break;
    default:
        if (!measure_command(x, q)) { refuse(x, E_UNKNOWN); }
        break;
    }
}

void xcp_sample(xcp_t *x, const aeb_t *a, const aeb_frame_t *status, uint32_t now_ms)
{
    const float number[XCP_VALUES] = {
        [XCP_SPEED] = a->ego_speed, [XCP_ACCELERATION] = a->ego_accel, [XCP_ROAD_GRIP] = a->road_grip,
        [XCP_GAP] = a->gap, [XCP_CLOSING_SPEED] = a->closing,
        [XCP_BRAKE_REQUEST] = (float)get(&status->data[2], 2u) * 0.01f,
        [XCP_NEEDED_DECEL] = a->target_valid
            ? aeb_needed_decel(a->gap, a->closing, a->cfg.brake_delay_s, a->cfg.standstill_gap_m) : 0.0f};
    const uint32_t whole[XCP_VALUES] = {
        [XCP_TIME_MS] = now_ms, [XCP_DECISION] = status->data[0] & 3u, [XCP_MODE] = (status->data[0] >> 2) & 3u,
        [XCP_FAULTS] = status->data[1], [XCP_DISAGREE_MS] = a->disagree_ms, [XCP_SKIPPED] = x->skipped};
    static const bool is_whole[XCP_VALUES] = {[XCP_TIME_MS] = true, [XCP_DECISION] = true, [XCP_MODE] = true,
                                              [XCP_FAULTS] = true, [XCP_DISAGREE_MS] = true, [XCP_SKIPPED] = true};
    for (uint32_t i = 0; i < XCP_VALUES; i++) {
        (void)memcpy(&x->measured[4u * i], is_whole[i] ? (const void *)&whole[i] : (const void *)&number[i], 4u);
    }
    if (!measuring(x)) { return; }
    if (x->pending != 0u) { x->skipped++; return; } /* never mix two samples */
    (void)memcpy(x->sampled, x->measured, sizeof(x->sampled));
    for (uint32_t i = 0; i < x->lists; i++) {
        if (!x->list[i].running) { continue; }
        xcp_list_t *l = &x->list[i];
        if (l->wait == 0u) {
            for (uint32_t k = 0; k < l->parts; k++) { x->pending |= 1u << (l->first + k); }
            l->wait = l->prescaler ? l->prescaler : 1u;
        }
        l->wait--;
    }
}

bool xcp_poll(xcp_t *x, aeb_frame_t *out)
{
    if (x->has_answer) {
        *out = x->answer;
        x->has_answer = false;
        return true;
    }
    for (uint32_t i = 0; i < XCP_PARTS; i++) {
        if (!(x->pending & (1u << i))) { continue; }
        const xcp_part_t *p = &x->part[i];
        uint32_t at = 1u;
        (void)memset(out, 0, sizeof(*out));
        out->id = XCP_ID_ANSWER;
        out->data[0] = (uint8_t)i;
        for (uint32_t k = 0; k < p->entries; k++) {
            (void)memcpy(&out->data[at], &x->sampled[p->entry[k].offset], p->entry[k].size);
            at += p->entry[k].size;
        }
        out->dlc = (uint8_t)at;
        x->pending &= ~(1u << i);
        return true;
    }
    return false;
}
