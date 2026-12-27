#include "radar_net8.h"

#include <string.h>

static int8_t whole(float value, float steps)
{
    const float v = value * steps;
    if (v >= 127.0f) return 127;
    if (v <= -127.0f) return -127;
    return (int8_t)(v + (v < 0.0f ? -0.5f : 0.5f));
}

#if defined(__ARM_FEATURE_DSP) && !defined(RN8_PLAIN_C)
#include <arm_acle.h>
/* The chip can multiply two pairs of numbers and add both results in one instruction (SMLAD).
 * Four numbers at a time: a0 a1 a2 a3 become the pairs (a0, a2) and (a1, a3). */
static int32_t weighted_sum(const int8_t *w, const int8_t *in, int inputs, int32_t offset)
{
    int32_t sum = offset;
    int i = 0;
    for (; i + 4 <= inputs; i += 4) {
        uint32_t a, b;
        __builtin_memcpy(&a, w + i, 4);
        __builtin_memcpy(&b, in + i, 4);
        sum = __smlad(__sxtb16(a), __sxtb16(b), sum);
        sum = __smlad(__sxtb16(__ror(a, 8)), __sxtb16(__ror(b, 8)), sum);
    }
    for (; i < inputs; i++) {
        sum += (int32_t)w[i] * in[i];
    }
    return sum;
}
#else
static int32_t weighted_sum(const int8_t *w, const int8_t *in, int inputs, int32_t offset)
{
    int32_t sum = offset;
    for (int i = 0; i < inputs; i++) {
        sum += (int32_t)w[i] * in[i];
    }
    return sum;
}
#endif

/* Back to 0..127. Negative sums become 0, as in the float version. */
static int8_t scaled(int32_t sum, int32_t factor)
{
    if (sum <= 0) return 0;
    const int64_t v = ((int64_t)sum * factor + (1ll << 30)) >> 31;
    return v > 127 ? 127 : (int8_t)v;
}

int32_t rn8_score(const rn_state_t *s, const rn8_t *net, uint32_t i)
{
    float own[RN_OWN], near[RN_NEIGHBOURS][RN_NEAR];
    int8_t in[RN_OWN + RN_HIDDEN], a[RN_HIDDEN];
    int8_t *largest = &in[RN_OWN];
    const uint32_t found = rn_inputs(s, i, own, near);

    memset(largest, 0, RN_HIDDEN);
    for (uint32_t j = 0; j < found; j++) {
        int8_t point[RN_NEAR];
        for (int k = 0; k < RN_NEAR; k++) {
            point[k] = whole(near[j][k], net->near_steps[k]);
        }
        for (int o = 0; o < RN_HIDDEN; o++) {
            a[o] = scaled(weighted_sum(net->weight1[o], point, RN_NEAR, net->offset1[o]), net->factor1[o]);
        }
        for (int o = 0; o < RN_HIDDEN; o++) {
            const int8_t b = scaled(weighted_sum(net->weight2[o], a, RN_HIDDEN, net->offset2[o]), net->factor2[o]);
            largest[o] = b > largest[o] ? b : largest[o];
        }
    }
    for (int k = 0; k < RN_OWN; k++) {
        in[k] = whole(own[k], net->own_steps[k]);
    }
    for (int o = 0; o < RN_HIDDEN; o++) {
        a[o] = scaled(weighted_sum(net->weight3[o], in, RN_OWN + RN_HIDDEN, net->offset3[o]), net->factor3[o]);
    }
    return weighted_sum(net->weight4, a, RN_HIDDEN, net->offset4);
}
