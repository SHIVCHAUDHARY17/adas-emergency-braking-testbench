/* Thin layer so that a web page can call the unchanged C controller. No logic in here. */
#include "../controller/include/aeb.h"

static aeb_t state;
static aeb_config_t config;
static aeb_frame_t input, output;

float *web_floats(void) { return &config.brake_threshold; }  /* 8 floats, order as in aeb.h */
uint32_t *web_counts(void) { return &config.confirm_frames; } /* 8 whole numbers, order as in aeb.h */
uint8_t *web_input(void) { return input.data; }
uint8_t *web_output(void) { return output.data; }
void web_init(void) { aeb_init(&state, &config); }
int web_receive(uint32_t id, uint32_t now_ms)
{
    input.id = id;
    input.dlc = 8;
    return aeb_on_frame(&state, &input, now_ms) ? 1 : 0;
}
int web_step(uint32_t now_ms) { return (int)aeb_step(&state, now_ms, &output); }
uint32_t web_checksum(uint32_t id) { return aeb_checksum(id, input.data); }
