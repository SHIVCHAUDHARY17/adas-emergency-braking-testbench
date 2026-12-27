/* The radar network with 8-bit whole numbers. Same structure as radar_net.h, a third of the memory.
 *
 * A step says how much "1" means: 0.02 as step and 50 as whole number are 1.0.
 */
#ifndef RADAR_NET8_H
#define RADAR_NET8_H

#include "radar_net.h"

typedef struct {
    float near_steps[RN_NEAR];     /* input number times this = whole number */
    float own_steps[RN_OWN];
    float score_step;              /* whole number of the answer times this = answer of the float version */
    int32_t offset1[RN_HIDDEN], factor1[RN_HIDDEN];   /* factor: scaled by 2^31 */
    int32_t offset2[RN_HIDDEN], factor2[RN_HIDDEN];
    int32_t offset3[RN_HIDDEN], factor3[RN_HIDDEN];
    int32_t offset4;
    int8_t weight1[RN_HIDDEN][RN_NEAR];
    int8_t weight2[RN_HIDDEN][RN_HIDDEN];
    int8_t weight3[RN_HIDDEN][RN_OWN + RN_HIDDEN];
    int8_t weight4[RN_HIDDEN];
} rn8_t;

/* Above 0: vehicle. */
int32_t rn8_score(const rn_state_t *s, const rn8_t *net, uint32_t i);

#endif
