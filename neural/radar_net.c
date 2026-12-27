#include "radar_net.h"

#include <string.h>

uint32_t rn_state_size(void)
{
    return (uint32_t)sizeof(rn_state_t);
}

void rn_init(rn_state_t *s)
{
    memset(s, 0, sizeof *s);
}

/* Good for the small turns between two measurements (below 0.5 rad), and the same on every computer. */
static float small_sin(float a)
{
    const float q = a * a;
    return a * (1.0f - q / 6.0f * (1.0f - q / 20.0f));
}

static float small_cos(float a)
{
    const float q = a * a;
    return 1.0f - q / 2.0f * (1.0f - q / 12.0f * (1.0f - q / 30.0f));
}

void rn_add(rn_state_t *s, const rn_point_t *points, uint32_t count, float dt_s, float speed, float turn_rate)
{
    /* Our car moved, so all older points moved in the other direction. */
    const float angle = turn_rate * dt_s;
    const float c = small_cos(angle), n = small_sin(angle);
    const float ahead = speed * dt_s * small_cos(0.5f * angle), aside = speed * dt_s * small_sin(0.5f * angle);
    for (uint32_t k = 0; k < RN_SWEEPS; k++) {
        s->age_s[k] += dt_s;
        for (uint32_t i = 0; i < s->count[k]; i++) {
            rn_point_t *p = &s->point[k][i];
            const float x = p->x - ahead, y = p->y - aside, vx = p->vx, vy = p->vy;
            p->x = c * x + n * y;
            p->y = c * y - n * x;
            p->vx = c * vx + n * vy;
            p->vy = c * vy - n * vx;
        }
    }
    s->newest = (s->newest + 1u) % RN_SWEEPS;
    if (count > RN_POINTS) {
        count = RN_POINTS;
    }
    memcpy(s->point[s->newest], points, count * sizeof *points);
    s->count[s->newest] = count;
    s->age_s[s->newest] = 0.0f;
}

int rn_matters(const rn_state_t *s, uint32_t i)
{
    const float y = s->point[s->newest][i].y;
    return y < RN_MAX_SIDE_M && y > -RN_MAX_SIDE_M;
}

static void set_kind(float *out, float kind)
{
    for (int k = 0; k < RN_KINDS; k++) {
        out[k] = kind == (float)k ? 1.0f : 0.0f;
    }
}

uint32_t rn_inputs(const rn_state_t *s, uint32_t i, float own[RN_OWN], float near[RN_NEIGHBOURS][RN_NEAR])
{
    const rn_point_t *me = &s->point[s->newest][i];
    own[0] = me->x / 50.0f;
    own[1] = me->y / 10.0f;
    own[2] = me->rcs / 20.0f;
    own[3] = me->vx / 10.0f;
    own[4] = me->vy / 10.0f;
    set_kind(&own[5], me->kind);

    uint32_t found = 0;
    for (uint32_t back = 0; back < RN_SWEEPS; back++) {
        const uint32_t k = (s->newest + RN_SWEEPS - back) % RN_SWEEPS;
        for (uint32_t j = 0; j < s->count[k] && found < RN_NEIGHBOURS; j++) {
            const rn_point_t *p = &s->point[k][j];
            const float dx = p->x - me->x, dy = p->y - me->y;
            if (dx * dx + dy * dy <= RN_RADIUS_M * RN_RADIUS_M) {
                float *out = near[found++];
                out[0] = dx / RN_RADIUS_M;
                out[1] = dy / RN_RADIUS_M;
                out[2] = s->age_s[k] / 0.25f;
                out[3] = p->rcs / 20.0f;
                out[4] = p->vx / 10.0f;
                out[5] = p->vy / 10.0f;
                out[6] = (p->vx - me->vx) / 2.0f;
                set_kind(&out[7], p->kind);
            }
        }
    }
    return found;
}

/* One layer: every output is a weighted sum of all inputs. Returns the place after its weights. */
static const float *layer(const float *w, const float *in, int inputs, float *out, int outputs, int cut)
{
    for (int o = 0; o < outputs; o++, w += inputs + 1) {
        float sum = w[inputs];
        for (int i = 0; i < inputs; i++) {
            sum += w[i] * in[i];
        }
        out[o] = cut && sum < 0.0f ? 0.0f : sum;
    }
    return w;
}

float rn_score(const rn_state_t *s, const float *weights, uint32_t i)
{
    float own[RN_OWN + RN_HIDDEN], near[RN_NEIGHBOURS][RN_NEAR];
    float a[RN_HIDDEN], b[RN_HIDDEN], score;
    float *largest = &own[RN_OWN];
    const uint32_t found = rn_inputs(s, i, own, near);
    const float *w = weights;

    memset(largest, 0, sizeof(float) * RN_HIDDEN);
    for (uint32_t j = 0; j < found; j++) {
        w = layer(weights, near[j], RN_NEAR, a, RN_HIDDEN, 1);
        w = layer(w, a, RN_HIDDEN, b, RN_HIDDEN, 1);
        for (int h = 0; h < RN_HIDDEN; h++) {
            largest[h] = b[h] > largest[h] ? b[h] : largest[h];
        }
    }
    w = layer(w, own, RN_OWN + RN_HIDDEN, a, RN_HIDDEN, 1);
    (void)layer(w, a, RN_HIDDEN, &score, 1, 0);
    return score;
}
