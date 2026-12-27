/* Runs the radar network on the chip with recorded radar measurements, to compare it with the PC.
 * The measurements and weights are not in the program. The simulator puts them at DATA, see
 * bench/chip_network.py for the format. */
#include "board.h"
#include "radar_net8.h"

#define DATA 0x08100000u          /* second half of the flash */
#define SYST_CVR (*(volatile uint32_t *)0xE000E018u)
#define TICKS_PER_MS 64000u

enum { ONLY_INPUTS = 0, FLOAT = 1, WHOLE_NUMBERS = 2 };

typedef struct {
    uint32_t version;
    uint32_t measurements;
    uint32_t all_points;     /* 1: also the points far beside the road */
    float weights[RN_WEIGHTS];
    rn8_t small;
} data_t;

typedef struct {
    uint32_t count;
    float dt_s, speed, turn_rate;
    rn_point_t point[];
} measurement_t;

static uint32_t ticks(void)
{
    uint32_t ms, down;
    do {
        ms = board_millis();
        down = SYST_CVR;
    } while (ms != board_millis());
    return ms * TICKS_PER_MS + (TICKS_PER_MS - 1u - down);
}

/* FNV-1a: one number that changes if any bit of any score changes. */
static uint32_t mixed(uint32_t sum, uint32_t value)
{
    for (int i = 0; i < 4; i++, value >>= 8) {
        sum = (sum ^ (value & 0xFFu)) * 16777619u;
    }
    return sum;
}

int main(void)
{
    static rn_state_t state;
    const data_t *data = (const data_t *)DATA;
    const uint8_t *at = (const uint8_t *)(data + 1);

    board_init();
    rn_init(&state);
    for (uint32_t m = 0; m < data->measurements; m++) {
        const measurement_t *now = (const measurement_t *)at;
        uint32_t sum = 2166136261u;
        const uint32_t start = ticks();
        rn_add(&state, now->point, now->count, now->dt_s, now->speed, now->turn_rate);
        for (uint32_t i = 0; i < state.count[state.newest]; i++) {
            if (!data->all_points && !rn_matters(&state, i)) {
                continue;
            }
            union { float f; int32_t i; uint32_t u; } score = {0};
            if (data->version == FLOAT) {
                score.f = rn_score(&state, data->weights, i);
            } else if (data->version == WHOLE_NUMBERS) {
                score.i = rn8_score(&state, &data->small, i);
            } else {
                float own[RN_OWN], near[RN_NEIGHBOURS][RN_NEAR];
                score.u = rn_inputs(&state, i, own, near);
            }
            sum = mixed(sum, score.u);
            watchdog_feed();
        }
        const uint32_t needed = ticks() - start;
        uart_number(sum);
        uart_text(" ");
        uart_number(needed);
        uart_text("\r\n");
        at += sizeof *now + now->count * sizeof now->point[0];
    }
    uart_text("done\r\n");
    for (;;) {
        watchdog_feed();
        sleep_until_interrupt();
    }
}
