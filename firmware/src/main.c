/* The braking function as a control unit: receive, decide every 10 ms, send.
 * The decision itself is controller/src/aeb.c, the same file as on the PC and in the browser. */
#include "board.h"
#include "diag.h"
#include "xcp.h"
#include "limits.h" /* made from configs/controller.yaml by scripts/build_firmware.py */

#define STEP_MS 10u

int main(void)
{
    static const aeb_config_t limits = AEB_LIMITS;
    static aeb_t function;
    static diag_t diagnostics;
    static xcp_t tuning;
    aeb_frame_t frame, status;
    aeb_decision_t last = AEB_NONE;

    board_init();
    aeb_init(&function, &limits);
    diag_init(&diagnostics);
    xcp_init(&tuning, &limits);
    uart_text("brake-guard started, restarts: ");
    uart_number(board_restarts());
    uart_text("\r\n");

    uint32_t next = board_millis() + STEP_MS;
    for (;;) {
        while (can_read(&frame)) {
            if (frame.id == DIAG_ID_REQUEST) diag_on_frame(&diagnostics, &frame, board_millis());
            else if (frame.id == XCP_ID_REQUEST) xcp_on_frame(&tuning, &frame, &function, board_millis());
            else aeb_on_frame(&function, &frame, board_millis());
        }
        if ((int32_t)(board_millis() - next) >= 0) {
            aeb_decision_t decision = aeb_step(&function, next, &status);
            (void)can_send(&status);
            diag_snapshot_t now = {next, (uint16_t)(function.ego_speed * 100.0f), (uint16_t)(function.gap * 100.0f)};
            diag_update(&diagnostics, status.data[1], &now);
            xcp_sample(&tuning, &function, &status, next);
            if (decision != last) {
                uart_number(next);
                uart_text(decision == AEB_BRAKE ? " ms: BRAKE\r\n" : decision == AEB_WARN ? " ms: warning\r\n" : " ms: ok\r\n");
                last = decision;
            }
            next += STEP_MS;
            watchdog_feed();
        }
        if (diag_poll(&diagnostics, board_millis(), &frame)) (void)can_send(&frame);
        while (can_free() > 2u && xcp_poll(&tuning, &frame)) (void)can_send(&frame); /* the function always comes first */
#ifdef TEST_HANG_AT_MS
        /* Only for the watchdog test: the software gets stuck once. */
        while (board_restarts() == 0u && board_millis() >= TEST_HANG_AT_MS) { }
#endif
        sleep_until_interrupt();
    }
}
