/* Small neural network: is this radar point on a vehicle?
 *
 * One point says little. So the network also looks at all points within 2.5 m, from the
 * last four measurements. No memory allocation, fixed sizes, fixed running time.
 */
#ifndef RADAR_NET_H
#define RADAR_NET_H

#include <stdint.h>

#define RN_POINTS 125      /* most points in one radar measurement */
/* The next four can be changed from outside, to compare other shapes: scripts/compare_radar_nets.py */
#ifndef RN_SWEEPS
#define RN_SWEEPS 4        /* this measurement and three older ones */
#endif
#ifndef RN_NEIGHBOURS
#define RN_NEIGHBOURS 24   /* most neighbours per point, newest first */
#endif
#ifndef RN_RADIUS_M
#define RN_RADIUS_M 2.5f
#endif
#ifndef RN_HIDDEN
#define RN_HIDDEN 32
#endif
#define RN_MAX_SIDE_M 12.0f /* same as in perception/radar_tracks.py */
#define RN_KINDS 8         /* moving, standing, oncoming, ... as the radar reports it */
#define RN_OWN (5 + RN_KINDS)
#define RN_NEAR (7 + RN_KINDS)
#define RN_WEIGHTS ((RN_NEAR + 1) * RN_HIDDEN + (RN_HIDDEN + 1) * RN_HIDDEN \
                    + (RN_OWN + RN_HIDDEN + 1) * RN_HIDDEN + RN_HIDDEN + 1)

typedef struct {
    float x, y;        /* m forward, m left, seen from the radar */
    float rcs;         /* how strongly it reflects, dBsm */
    float vx, vy;      /* m/s over ground, own motion already removed */
    float kind;        /* 0 to 7 */
} rn_point_t;

typedef struct {
    rn_point_t point[RN_SWEEPS][RN_POINTS];
    float age_s[RN_SWEEPS];
    uint32_t count[RN_SWEEPS];
    uint32_t newest;
} rn_state_t;

uint32_t rn_state_size(void);
void rn_init(rn_state_t *s);

/* Add a measurement. dt_s: time since the last one. speed, turn_rate: own motion in this time. */
void rn_add(rn_state_t *s, const rn_point_t *points, uint32_t count, float dt_s, float speed, float turn_rate);

/* Can point i of the newest measurement become a target? Points far beside the road cannot. They still count as neighbours. */
int rn_matters(const rn_state_t *s, uint32_t i);

/* Input numbers for point i of the newest measurement. Returns the number of neighbours (at least 1, itself). */
uint32_t rn_inputs(const rn_state_t *s, uint32_t i, float own[RN_OWN], float near[RN_NEIGHBOURS][RN_NEAR]);

/* Above 0: vehicle. The larger, the more certain. weights: RN_WEIGHTS numbers from the training. */
float rn_score(const rn_state_t *s, const float *weights, uint32_t i);

#endif
