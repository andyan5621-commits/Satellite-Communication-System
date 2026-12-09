/*
 * Decoding Module (receiver)
 * ==========================
 *
 * Free-space optical receiver. The optical receiver circuit's output is
 * fed straight into a UART RX pin, so the UART peripheral performs bit timing
 * and demodulation of the on-off-keyed laser signal. This module reassembles
 * the received bytes into newline-terminated messages and prints them.
 *
 *   receiver circuit --> UART0 RX (IO_AR0) [ decoder ] --> stdout
 *
 * - '\r' is ignored, '\n' terminates a message.
 * - Messages longer than the buffer are truncated and flagged, and the rest of
 *   the line is discarded so the next message starts cleanly.
 *
 * Target: PYNQ-Z2 (Zynq-7000) running libpynq.
 */

#include <libpynq.h>
#include <stdint.h>
#include <stdio.h>

#define UART_DEC          UART0
#define UART_DEC_RX_PIN   IO_AR0   /* connect to the receiver circuit output */

#define MSG_BUF_SIZE      128      /* max message length (including '\0') */

int main(void) {
    pynq_init();

    uart_init(UART_DEC);
    switchbox_set_pin(UART_DEC_RX_PIN, SWB_UART0_RX);

    printf("Laser decoder: listening on UART0 RX (IO_AR0)\n");
    printf("Messages are printed line-by-line (terminated by '\\n').\n");

    char   msg_buf[MSG_BUF_SIZE];
    size_t msg_len = 0;
    int    overflow = 0;   /* set if the current message got too long */

    while (1) {
        while (uart_has_data(UART_DEC)) {
            uint8_t b = uart_recv(UART_DEC);

            if (b == '\r') {
                continue;
            }

            if (b == '\n') {
                /* End of one complete message */
                msg_buf[msg_len] = '\0';

                if (!overflow) {
                    printf("Received message: \"%s\"\n", msg_buf);
                } else {
                    printf("Received message (TRUNCATED): \"%s\"\n", msg_buf);
                }

                msg_len = 0;
                overflow = 0;
            } else if (msg_len < MSG_BUF_SIZE - 1) {
                msg_buf[msg_len++] = (char)b;
            } else {
                /* Buffer full: keep discarding until '\n' */
                overflow = 1;
            }
        }
    }

    /* unreachable */
    pynq_destroy();
    return 0;
}
