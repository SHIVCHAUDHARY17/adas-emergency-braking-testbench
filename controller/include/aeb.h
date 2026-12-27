/* Emergency braking decision logic.
 *
 * Plain C99: no malloc, no files, no operating system calls. The caller owns the
 * memory and passes in the time, so the same files can run on a PC or on a
 * microcontroller. Message layout: can/brakeguard.dbc.
 */
#ifndef AEB_H
#define AEB_H

#include <stdbool.h>
#include <stdint.h>

#define AEB_ID_EGO 0x100u
#define AEB_ID_RADAR 0x200u
#define AEB_ID_CAMERA 0x210u
#define AEB_ID_STATUS 0x300u

typedef enum { AEB_NONE = 0, AEB_WARN = 1, AEB_BRAKE = 2 } aeb_decision_t;

/* What the function can still do with the sensors it has. */
typedef enum {
    AEB_MODE_OFF = 0,       /* radar or vehicle speed missing, frozen or blind: no warning, no braking */
    AEB_MODE_WARN_ONLY = 1, /* camera missing: warn, but start no braking */
    AEB_MODE_FULL = 2
} aeb_mode_t;

enum {
    AEB_FAULT_RADAR_TIMEOUT = 1u << 0,
    AEB_FAULT_CAMERA_TIMEOUT = 1u << 1,
    AEB_FAULT_EGO_TIMEOUT = 1u << 2,
    AEB_FAULT_CHECKSUM = 1u << 3,
    AEB_FAULT_COUNTER = 1u << 4,
    AEB_FAULT_RADAR_FROZEN = 1u << 5,
    AEB_FAULT_RADAR_BLIND = 1u << 6 /* the camera sees a vehicle, the radar does not */
};

typedef struct {
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
} aeb_frame_t;

/* All values come from configs/controller.yaml. */
typedef struct {
    float brake_threshold;  /* m/s2: brake when at least this deceleration is needed */
    float max_brake;        /* m/s2: deceleration we request */
    float brake_delay_s;    /* time until the brakes really work */
    float warn_lead_s;      /* how much earlier than braking we want to warn */
    float standstill_gap_m; /* distance we want to keep when stopped */
    float min_ego_speed;    /* m/s: do not start below this speed */
    float min_closing;      /* m/s: ignore slower approaches */
    float blind_max_gap_m;  /* the radar must see what the camera sees up to this distance */
    uint32_t confirm_frames; /* radar messages in a row that must agree */
    uint32_t frozen_frames;  /* identical radar messages in a row that mean "frozen" */
    uint32_t radar_timeout_ms;
    uint32_t camera_timeout_ms;
    uint32_t ego_timeout_ms;
    uint32_t warn_hold_ms;
    uint32_t fault_hold_ms; /* how long a checksum or counter fault stays visible */
    uint32_t blind_ms;      /* camera and radar may disagree this long */
} aeb_config_t;

typedef struct {
    bool seen;
    uint8_t counter;
    uint32_t last_ok_ms;
} aeb_link_t;

typedef struct {
    aeb_config_t cfg;
    aeb_link_t ego, radar, camera;
    float ego_speed, ego_accel;
    float road_grip;         /* m/s2 the road allows, 0 = unknown */
    float gap, closing;
    bool target_valid, camera_confirms;
    bool new_radar;
    uint16_t gap_raw, closing_raw;
    uint32_t identical; /* radar messages in a row with the same values */
    uint32_t frozen_fault_ms;
    bool frozen_seen;
    uint32_t brake_votes, warn_votes;
    uint32_t warn_until_ms;
    uint32_t checksum_fault_ms, counter_fault_ms;
    bool checksum_seen, counter_seen;
    uint32_t disagree_ms; /* how long the camera sees a vehicle that the radar does not see */
    bool radar_blind;
    aeb_decision_t decision;
    uint8_t tx_counter;
} aeb_t;

uint32_t aeb_size(void);
void aeb_init(aeb_t *a, const aeb_config_t *cfg);

/* Give every received message to the controller. Returns false if it was rejected. */
bool aeb_on_frame(aeb_t *a, const aeb_frame_t *f, uint32_t now_ms);

/* Call at a fixed rate (10 ms). Writes the status message. */
aeb_decision_t aeb_step(aeb_t *a, uint32_t now_ms, aeb_frame_t *status);

/* Exposed for tests. */
uint8_t aeb_checksum(uint32_t id, const uint8_t data[8]);
float aeb_needed_decel(float gap, float closing, float delay_s, float standstill_gap);

#endif
