#include "diag.h"

#include <string.h>

#define START_QUIET_MS 1000u /* sensors need time to start: no fault codes before */
#define STORE_AFTER_MS 500u  /* a fault must last this long to be stored */
#define SESSION_TIMEOUT_MS 5000u
#define FLOW_TIMEOUT_MS 1000u
#define STATUS_FAILING 0x01u
#define STATUS_STORED 0x08u
#define STATUS_SUPPORTED (STATUS_FAILING | STATUS_STORED)

enum { TOO_LONG_OR_SHORT = 0x13, UNKNOWN_SERVICE = 0x11, UNKNOWN_FUNCTION = 0x12, OUT_OF_RANGE = 0x31 };

/* Same order as the fault bits in aeb.h. Last byte: 87 missing message, 83 wrong checksum,
 * 82 wrong counter, 2A signal stuck, 64 does not fit to other signals. The first two bytes are our own numbers. */
static const uint32_t codes[DIAG_FAULTS] = {0xD00187u, 0xD00287u, 0xD00387u, 0xD00083u,
                                             0xD00082u, 0xD0012Au, 0xD00164u};

uint32_t diag_size(void) { return (uint32_t)sizeof(diag_t); }
uint32_t diag_code(uint32_t index) { return (index < DIAG_FAULTS) ? codes[index] : 0u; }

void diag_init(diag_t *d)
{
    (void)memset(d, 0, sizeof(*d));
    d->session = 1u;
}

void diag_update(diag_t *d, uint8_t faults, const diag_snapshot_t *now)
{
    if (now->time_ms < START_QUIET_MS) { return; }
    for (uint32_t i = 0; i < DIAG_FAULTS; i++) {
        diag_fault_t *f = &d->fault[i];
        bool present = (faults & (1u << i)) != 0u;
        if (present && !f->failing) { f->since_ms = now->time_ms; }
        if (present && f->failing && !f->counted && ((now->time_ms - f->since_ms) >= STORE_AFTER_MS)) {
            if (!f->stored) { f->snapshot = *now; } /* keep the first one */
            f->stored = true;
            f->counted = true;
            if (f->count < 255u) { f->count++; }
        }
        f->failing = present;
        if (!present) { f->counted = false; }
    }
}

static uint8_t status_of(const diag_fault_t *f)
{
    return (uint8_t)((f->failing ? STATUS_FAILING : 0u) | (f->stored ? STATUS_STORED : 0u));
}

static void begin(diag_t *d, uint8_t service)
{
    d->answer[0] = (uint8_t)(service + 0x40u);
    d->length = 1u;
}

static void add(diag_t *d, uint32_t value, uint32_t bytes)
{
    for (uint32_t left = bytes; (left > 0u) && (d->length < DIAG_BUFFER); left--) {
        d->answer[d->length] = (uint8_t)(value >> (8u * (left - 1u)));
        d->length++;
    }
}

static void reject(diag_t *d, uint8_t service, uint8_t reason)
{
    d->answer[0] = 0x7Fu;
    d->answer[1] = service;
    d->answer[2] = reason;
    d->length = 3u;
}

static void read_faults(diag_t *d, const uint8_t *q, uint8_t n)
{
    if (n < 2u) { reject(d, q[0], TOO_LONG_OR_SHORT); return; }
    uint8_t function = q[1] & 0x7Fu;
    if ((function == 0x01u) || (function == 0x02u)) { /* number of faults, list of faults, by status */
        if (n != 3u) { reject(d, q[0], TOO_LONG_OR_SHORT); return; }
        uint32_t found = 0u;
        begin(d, q[0]);
        add(d, function, 1u);
        add(d, STATUS_SUPPORTED, 1u);
        for (uint32_t i = 0; i < DIAG_FAULTS; i++) {
            if (!(status_of(&d->fault[i]) & q[2])) { continue; }
            found++;
            if (function == 0x02u) { add(d, codes[i], 3u); add(d, status_of(&d->fault[i]), 1u); }
        }
        if (function == 0x01u) { add(d, 0x01u, 1u); add(d, found, 2u); } /* 0x01: ISO 14229-1 code format */
    } else if ((function == 0x04u) || (function == 0x06u)) { /* snapshot or number of occurrences of one fault */
        if (n != 6u) { reject(d, q[0], TOO_LONG_OR_SHORT); return; }
        uint32_t code = ((uint32_t)q[2] << 16) | ((uint32_t)q[3] << 8) | q[4];
        for (uint32_t i = 0; i < DIAG_FAULTS; i++) {
            if (codes[i] != code) { continue; }
            const diag_fault_t *f = &d->fault[i];
            begin(d, q[0]);
            add(d, function, 1u);
            add(d, code, 3u);
            add(d, status_of(f), 1u);
            if (!f->stored) { return; }
            add(d, 0x01u, 1u);      /* record number */
            if (function == 0x06u) { add(d, f->count, 1u); return; }
            add(d, 3u, 1u);         /* three values, each with its own number */
            add(d, 0xD010u, 2u); add(d, f->snapshot.time_ms, 4u);
            add(d, 0xD011u, 2u); add(d, f->snapshot.speed_cms, 2u);
            add(d, 0xD012u, 2u); add(d, f->snapshot.gap_cm, 2u);
            return;
        }
        reject(d, q[0], OUT_OF_RANGE);
    } else {
        reject(d, q[0], UNKNOWN_FUNCTION);
    }
}

static void handle(diag_t *d, const uint8_t *q, uint8_t n)
{
    static const char version[] = "brake-guard 1.0";
    switch (q[0]) {
    case 0x10u: /* session: 1 normal, 3 extended */
        if (n != 2u) { reject(d, q[0], TOO_LONG_OR_SHORT); break; }
        if (((q[1] & 0x7Fu) != 1u) && ((q[1] & 0x7Fu) != 3u)) { reject(d, q[0], UNKNOWN_FUNCTION); break; }
        d->session = q[1] & 0x7Fu;
        begin(d, q[0]);
        add(d, d->session, 1u);
        add(d, 50u, 2u);   /* we answer within 50 ms */
        add(d, 500u, 2u);  /* or 5000 ms in long operations, unit 10 ms */
        break;
    case 0x3Eu: /* tester is still there */
        if (n != 2u) { reject(d, q[0], TOO_LONG_OR_SHORT); break; }
        if ((q[1] & 0x7Fu) != 0u) { reject(d, q[0], UNKNOWN_FUNCTION); break; }
        begin(d, q[0]);
        add(d, 0u, 1u);
        break;
    case 0x22u: { /* read a value */
        if (n != 3u) { reject(d, q[0], TOO_LONG_OR_SHORT); break; }
        uint32_t number = ((uint32_t)q[1] << 8) | q[2];
        if ((number != 0xF186u) && (number != 0xF189u)) { reject(d, q[0], OUT_OF_RANGE); break; }
        begin(d, q[0]);
        add(d, number, 2u);
        if (number == 0xF186u) { add(d, d->session, 1u); break; }
        for (const char *c = version; *c; c++) { add(d, (uint8_t)*c, 1u); } /* 0xF189: software version */
        break;
    }
    case 0x19u: read_faults(d, q, n); break;
    case 0x14u: /* clear the fault memory */
        if (n != 4u) { reject(d, q[0], TOO_LONG_OR_SHORT); break; }
        if ((q[1] != 0xFFu) || (q[2] != 0xFFu) || (q[3] != 0xFFu)) { reject(d, q[0], OUT_OF_RANGE); break; }
        for (uint32_t i = 0; i < DIAG_FAULTS; i++) { (void)memset(&d->fault[i], 0, sizeof(d->fault[i])); }
        begin(d, q[0]);
        break;
    default: reject(d, q[0], UNKNOWN_SERVICE); break;
    }
    /* Bit 7 of the second byte means: do not answer if everything is fine. */
    bool has_function = (q[0] == 0x10u) || (q[0] == 0x3Eu) || (q[0] == 0x19u);
    if (has_function && (n >= 2u) && (q[1] & 0x80u) && (d->answer[0] != 0x7Fu)) { d->length = 0u; }
}

void diag_on_frame(diag_t *d, const aeb_frame_t *f, uint32_t now_ms)
{
    if ((f->id != DIAG_ID_REQUEST) || (f->dlc < 1u)) { return; }
    uint8_t type = f->data[0] >> 4, n = f->data[0] & 0x0Fu;
    if (type == 0u) { /* complete request in one message */
        if ((n == 0u) || (n > 7u) || (f->dlc < (n + 1u))) { return; }
        d->last_request_ms = now_ms;
        d->sent = 0u;
        d->length = 0u;
        d->waiting_for_flow = false;
        handle(d, &f->data[1], n);
        d->next_ms = now_ms;
    } else if ((type == 3u) && d->waiting_for_flow && (f->dlc >= 3u)) { /* tester allows us to go on */
        if (n == 1u) { d->wait_since_ms = now_ms; return; } /* wait */
        d->waiting_for_flow = false;
        if (n != 0u) { d->length = 0u; return; }            /* tester cannot take it */
        d->block_left = f->data[1];
        d->block_limited = f->data[1] != 0u;
        /* Shortest pause between two messages. 0xF1 to 0xF9 mean parts of a millisecond. */
        d->gap_ms = (f->data[2] <= 0x7Fu) ? f->data[2] : (((f->data[2] >= 0xF1u) && (f->data[2] <= 0xF9u)) ? 1u : 127u);
        d->next_ms = now_ms;
    } else {
        /* Longer requests do not exist in our services, so other types are ignored. */
    }
}

bool diag_poll(diag_t *d, uint32_t now_ms, aeb_frame_t *out)
{
    if ((d->session != 1u) && ((now_ms - d->last_request_ms) > SESSION_TIMEOUT_MS)) { d->session = 1u; }
    if (d->waiting_for_flow && ((now_ms - d->wait_since_ms) > FLOW_TIMEOUT_MS)) {
        d->waiting_for_flow = false;
        d->length = 0u;
    }
    uint32_t passed_ms = now_ms - d->next_ms; /* as a signed number, it is negative before that time */
    if ((d->sent >= d->length) || d->waiting_for_flow || ((int32_t)passed_ms < 0)) { return false; }

    (void)memset(out, 0, sizeof(*out));
    out->id = DIAG_ID_ANSWER;
    out->dlc = 8u;
    uint32_t start, room;
    if ((d->sent == 0u) && (d->length <= 7u)) {        /* fits into one message */
        out->data[0] = (uint8_t)d->length;
        start = 1u; room = 7u;
    } else if (d->sent == 0u) {                    /* first of several */
        out->data[0] = (uint8_t)(0x10u | (d->length >> 8));
        out->data[1] = (uint8_t)(d->length & 0xFFu);
        start = 2u; room = 6u;
        d->sequence = 1u;
        d->waiting_for_flow = true;
        d->wait_since_ms = now_ms;
    } else {
        out->data[0] = (uint8_t)(0x20u | d->sequence);
        d->sequence = (uint8_t)((d->sequence + 1u) & 0x0Fu);
        start = 1u; room = 7u;
        if (d->block_limited) {
            d->block_left--;
            if (d->block_left == 0u) {
                d->waiting_for_flow = true;
                d->wait_since_ms = now_ms;
            }
        }
        d->next_ms = now_ms + d->gap_ms;
    }
    for (uint32_t i = 0; (i < room) && (d->sent < d->length); i++) {
        out->data[start + i] = d->answer[d->sent];
        d->sent++;
    }
    if (d->sent >= d->length) { d->waiting_for_flow = false; }
    return true;
}
