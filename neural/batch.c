/* Only for the PC: all points of one measurement in one call. */
#include <stddef.h>

#include "radar_net8.h"

void rn_all_inputs(const rn_state_t *s, float *own, float *near, int64_t *found)
{
    for (uint32_t i = 0; i < s->count[s->newest]; i++) {
        found[i] = rn_inputs(s, i, own + i * RN_OWN,
                             (float(*)[RN_NEAR])(near + (size_t)i * RN_NEIGHBOURS * RN_NEAR));
    }
}

void rn_scores(const rn_state_t *s, const float *weights, float *out)
{
    for (uint32_t i = 0; i < s->count[s->newest]; i++) {
        out[i] = rn_score(s, weights, i);
    }
}

void rn8_scores(const rn_state_t *s, const rn8_t *net, float *out)
{
    for (uint32_t i = 0; i < s->count[s->newest]; i++) {
        out[i] = (float)rn8_score(s, net, i) * net->score_step;
    }
}

uint32_t rn8_size(void)
{
    return (uint32_t)sizeof(rn8_t);
}

void rn8_whole_scores(const rn_state_t *s, const rn8_t *net, int32_t *out)
{
    for (uint32_t i = 0; i < s->count[s->newest]; i++) {
        out[i] = rn8_score(s, net, i);
    }
}
