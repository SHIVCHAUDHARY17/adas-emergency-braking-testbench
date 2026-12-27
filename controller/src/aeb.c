#include "aeb.h"

#include <string.h>

#define CANNOT_STOP 99.0f /* no distance left: any limit is exceeded */
#define TTC_NONE_RAW 0xFFFFu
#define FORGET 10u /* a disagreement is forgotten this many times slower than it grows */

uint32_t aeb_size(void) { return (uint32_t)sizeof(aeb_t); }

/* CRC-8 SAE J1850 over the message ID and the first 7 bytes. The ID is included so
 * that a message sent under the wrong ID is rejected too. */
uint8_t aeb_checksum(uint32_t id, const uint8_t data[8])
{
    uint8_t bytes[9];
    uint8_t crc = 0xFFu;
    bytes[0] = (uint8_t)(id & 0xFFu);
    bytes[1] = (uint8_t)((id >> 8) & 0xFFu);
    (void)memcpy(&bytes[2], data, 7);
    for (int i = 0; i < 9; i++) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x1Du) : (uint8_t)(crc << 1);
        }
    }
    return crc ^ 0xFFu;
}

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

static int16_t get_i16(const uint8_t *p)
{
    int32_t v = get_u16(p);
    return (int16_t)((v >= 32768) ? (v - 65536) : v);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

/* Rounded to steps of 0.01, as in the CAN messages. */
static uint16_t hundredths(float value)
{
    float steps = (value * 100.0f) + 0.5f;
    return (uint16_t)steps;
}

/* Constant deceleration that just avoids the collision: v^2 / (2 * distance).
 * The distance is what is left after the delay and the standstill gap. */
float aeb_needed_decel(float gap, float closing, float delay_s, float standstill_gap)
{
    if (closing <= 0.0f) {
        return 0.0f;
    }
    float room = gap - standstill_gap - (closing * delay_s);
    if (room <= 0.0f) {
        return CANNOT_STOP;
    }
    float need = (closing * closing) / (2.0f * room);
    return (need > CANNOT_STOP) ? CANNOT_STOP : need;
}

void aeb_init(aeb_t *a, const aeb_config_t *cfg)
{
    (void)memset(a, 0, sizeof(*a));
    a->cfg = *cfg;
}

static bool counter_ok(aeb_link_t *link, uint8_t counter)
{
    uint8_t step = (uint8_t)((counter - link->counter) & 0x0Fu);
    if (!link->seen) {
        link->seen = true;
        link->counter = counter;
        return true;
    }
    if (step == 0u) {
        return false; /* frozen: the sender repeats an old message */
    }
    link->counter = counter;
    return step <= 3u; /* up to two lost messages are tolerated */
}

/* While we drive, distance and closing speed change and carry small errors. Exactly the
 * same values several times in a row mean that the sensor is stuck. Checksum and counter
 * cannot show this, because they only protect the transport. */
static void check_frozen(aeb_t *a, const uint8_t *data, uint32_t now_ms)
{
    uint16_t gap_raw = get_u16(&data[0]);
    uint16_t closing_raw = get_u16(&data[2]);
    bool same = (gap_raw == a->gap_raw) && (closing_raw == a->closing_raw);
    bool target = (data[4] & 1u) != 0u;
    if (!target || (a->ego_speed < a->cfg.min_ego_speed)) {
        a->identical = 0;
    } else if (same && (a->identical > 0u)) {
        if (a->identical < a->cfg.frozen_frames) { a->identical++; }
    } else {
        a->identical = 1;
    }
    a->gap_raw = gap_raw;
    a->closing_raw = closing_raw;
    if (a->identical >= a->cfg.frozen_frames) {
        a->frozen_seen = true;
        a->frozen_fault_ms = now_ms;
    }
}

/* Is this time now or in the past? Also right when the counter of milliseconds starts again at 0. */
static bool reached(uint32_t now_ms, uint32_t time_ms)
{
    uint32_t passed_ms = now_ms - time_ms;
    return (int32_t)passed_ms >= 0;
}

static bool fresh(const aeb_link_t *link, uint32_t now_ms, uint32_t timeout_ms)
{
    return link->seen && ((now_ms - link->last_ok_ms) <= timeout_ms);
}

/* A dirty radar can send correct messages that say "no target" for ever. The camera shows the
 * mistake: a vehicle close ahead that the radar does not see. The camera sometimes loses the
 * vehicle for a moment, so we collect the time and forget it only slowly. */
static void check_blind(aeb_t *a, uint8_t camera_gap_m, uint32_t elapsed_ms, uint32_t now_ms)
{
    bool near = (camera_gap_m != 0u) && ((float)camera_gap_m <= a->cfg.blind_max_gap_m);
    if (a->target_valid || (a->ego_speed < a->cfg.min_ego_speed)) { return; }
    if (!fresh(&a->radar, now_ms, a->cfg.radar_timeout_ms)) { return; }
    if (near) {
        a->disagree_ms += elapsed_ms;
    } else {
        uint32_t forget = elapsed_ms / FORGET;
        a->disagree_ms = (a->disagree_ms > forget) ? (a->disagree_ms - forget) : 0u;
    }
    if (a->disagree_ms >= a->cfg.blind_ms) {
        a->disagree_ms = a->cfg.blind_ms;
        a->radar_blind = true; /* until the radar sees something again */
    }
}

bool aeb_on_frame(aeb_t *a, const aeb_frame_t *f, uint32_t now_ms)
{
    aeb_link_t *link;
    switch (f->id) {
    case AEB_ID_EGO: link = &a->ego; break;
    case AEB_ID_RADAR: link = &a->radar; break;
    case AEB_ID_CAMERA: link = &a->camera; break;
    default: return false; /* not for us */
    }
    if ((f->dlc != 8u) || (f->data[7] != aeb_checksum(f->id, f->data))) {
        a->checksum_seen = true;
        a->checksum_fault_ms = now_ms;
        return false;
    }
    bool first = !link->seen;
    if (!counter_ok(link, f->data[6] & 0x0Fu)) {
        a->counter_seen = true;
        a->counter_fault_ms = now_ms;
        return false;
    }
    uint32_t elapsed_ms = now_ms - link->last_ok_ms;
    if (first || (elapsed_ms > a->cfg.camera_timeout_ms)) { elapsed_ms = 0u; } /* only used for the camera */
    link->last_ok_ms = now_ms;

    if (f->id == AEB_ID_EGO) {
        a->ego_speed = (float)get_u16(&f->data[0]) * 0.01f;
        a->ego_accel = (float)get_i16(&f->data[2]) * 0.01f;
        a->road_grip = (float)f->data[4] * 0.1f;
    } else if (f->id == AEB_ID_RADAR) {
        check_frozen(a, f->data, now_ms);
        a->gap = (float)get_u16(&f->data[0]) * 0.01f;
        a->closing = (float)get_i16(&f->data[2]) * 0.01f;
        a->target_valid = (f->data[4] & 1u) != 0u;
        a->new_radar = true;
        if (a->target_valid) {
            a->disagree_ms = 0u;
            a->radar_blind = false;
        }
    } else {
        a->camera_confirms = (f->data[0] & 1u) != 0u;
        check_blind(a, f->data[1], elapsed_ms, now_ms);
    }
    return true;
}

static uint8_t find_faults(aeb_t *a, uint32_t now_ms)
{
    uint8_t faults = 0;
    if (!fresh(&a->radar, now_ms, a->cfg.radar_timeout_ms)) { faults |= AEB_FAULT_RADAR_TIMEOUT; }
    if (!fresh(&a->camera, now_ms, a->cfg.camera_timeout_ms)) { faults |= AEB_FAULT_CAMERA_TIMEOUT; }
    if (!fresh(&a->ego, now_ms, a->cfg.ego_timeout_ms)) { faults |= AEB_FAULT_EGO_TIMEOUT; }
    if (a->checksum_seen && ((now_ms - a->checksum_fault_ms) <= a->cfg.fault_hold_ms)) { faults |= AEB_FAULT_CHECKSUM; }
    if (a->counter_seen && ((now_ms - a->counter_fault_ms) <= a->cfg.fault_hold_ms)) { faults |= AEB_FAULT_COUNTER; }
    if (a->frozen_seen && ((now_ms - a->frozen_fault_ms) <= a->cfg.fault_hold_ms)) { faults |= AEB_FAULT_RADAR_FROZEN; }
    if (a->radar_blind) { faults |= AEB_FAULT_RADAR_BLIND; }
    return faults;
}

static aeb_mode_t find_mode(uint8_t faults)
{
    uint32_t off = AEB_FAULT_RADAR_TIMEOUT | AEB_FAULT_EGO_TIMEOUT | AEB_FAULT_RADAR_FROZEN | AEB_FAULT_RADAR_BLIND;
    if ((faults & off) != 0u) { return AEB_MODE_OFF; }
    if ((faults & (uint8_t)AEB_FAULT_CAMERA_TIMEOUT) != 0u) { return AEB_MODE_WARN_ONLY; }
    return AEB_MODE_FULL;
}

/* On a slippery road we must brake earlier. The limit shrinks in the same ratio as the braking
 * that is possible. An unknown or very high value never makes us brake later than on a dry road. */
static float brake_limit(const aeb_t *a)
{
    const aeb_config_t *c = &a->cfg;
    if ((a->road_grip <= 0.0f) || (a->road_grip >= c->max_brake)) { return c->brake_threshold; }
    return (c->brake_threshold * a->road_grip) / c->max_brake;
}

static void decide(aeb_t *a, aeb_mode_t mode, float gap_now, uint32_t now_ms)
{
    const aeb_config_t *c = &a->cfg;
    bool tracking = (mode != AEB_MODE_OFF) && a->target_valid;

    if (a->decision == AEB_BRAKE) {
        /* Keep braking until the danger is over. A lost camera does not release the brake. */
        if (tracking && (a->closing > 0.0f) && (a->ego_speed > 0.1f)) { return; }
        a->decision = AEB_NONE;
        a->brake_votes = 0;
        a->warn_votes = 0;
        a->warn_until_ms = now_ms;
        return;
    }

    float limit = brake_limit(a);
    bool relevant = tracking && (a->ego_speed >= c->min_ego_speed) && (a->closing >= c->min_closing);
    float need_brake = aeb_needed_decel(gap_now, a->closing, c->brake_delay_s, c->standstill_gap_m);
    float need_warn = aeb_needed_decel(gap_now, a->closing, c->brake_delay_s + c->warn_lead_s, c->standstill_gap_m);
    float need_now = aeb_needed_decel(gap_now, a->closing, 0.0f, c->standstill_gap_m);
    /* No warning if the driver already brakes hard enough. */
    bool driver_acts = (a->ego_accel < -1.0f) && (-a->ego_accel >= need_now);

    if (!relevant) {
        a->brake_votes = 0;
        a->warn_votes = 0;
    } else if (a->new_radar) {
        /* Count only new radar messages, so one bad value cannot vote twice. */
        a->brake_votes = (need_brake >= limit) ? (a->brake_votes + 1u) : 0u;
        a->warn_votes = ((need_warn >= limit) && !driver_acts) ? (a->warn_votes + 1u) : 0u;
    } else {
        /* relevant, but no new radar message: keep the votes */
    }
    a->new_radar = false;

    /* During a warning the danger is already confirmed. Then we do not wait for the next radar
     * message, but use the distance that we moved along with time. A lost message costs nothing. */
    bool confirmed = (a->brake_votes >= c->confirm_frames) ||
                     (relevant && (a->decision == AEB_WARN) && (need_brake >= limit));
    if ((mode == AEB_MODE_FULL) && a->camera_confirms && confirmed) {
        a->decision = AEB_BRAKE;
        return;
    }
    if (a->warn_votes >= c->confirm_frames) {
        a->decision = AEB_WARN;
        a->warn_until_ms = now_ms + c->warn_hold_ms;
    } else if ((a->decision == AEB_WARN) && reached(now_ms, a->warn_until_ms)) {
        a->decision = AEB_NONE;
    } else {
        /* no warning needed, or the last one is still held */
    }
    if (mode == AEB_MODE_OFF) { a->decision = AEB_NONE; }
}

aeb_decision_t aeb_step(aeb_t *a, uint32_t now_ms, aeb_frame_t *status)
{
    uint8_t faults = find_faults(a, now_ms);
    aeb_mode_t mode = find_mode(faults);

    /* The car keeps moving between two radar messages, so move the gap along. */
    uint32_t age_ms = now_ms - a->radar.last_ok_ms;
    float age_s = (float)age_ms * 0.001f;
    float gap_now = a->gap - (a->closing * age_s);
    if (gap_now < 0.0f) { gap_now = 0.0f; }

    decide(a, mode, gap_now, now_ms);

    uint16_t ttc_raw = TTC_NONE_RAW;
    if ((mode != AEB_MODE_OFF) && a->target_valid && (a->closing > 0.01f)) {
        float ttc = gap_now / a->closing;
        if (ttc < 655.0f) { ttc_raw = hundredths(ttc); }
    }
    float request = (a->decision == AEB_BRAKE) ? a->cfg.max_brake : 0.0f;

    (void)memset(status, 0, sizeof(*status));
    status->id = AEB_ID_STATUS;
    status->dlc = 8;
    status->data[0] = (uint8_t)((unsigned)a->decision | ((unsigned)mode << 2));
    status->data[1] = faults;
    put_u16(&status->data[2], hundredths(request));
    put_u16(&status->data[4], ttc_raw);
    status->data[6] = a->tx_counter;
    status->data[7] = aeb_checksum(status->id, status->data);
    a->tx_counter = (uint8_t)((a->tx_counter + 1u) & 0x0Fu);
    return a->decision;
}
