/*
 * Message module with link diagnostics
 * ====================================
 *
 * Same JSON framing, parsing and fan-out as firmware/message_module, plus
 * detailed link statistics. Whenever the input UART has been idle for
 * UART_IDLE_TIMEOUT_MS, it prints a report covering:
 *
 *   - framing: complete objects, overflow drops, partial objects discarded
 *   - parsing: coordinates / payload / both OK vs FAIL
 *   - TX actions: tracking frames sent, payloads forwarded
 *   - the last complete JSON object and the fields parsed from it
 *
 * Each counter is kept both "since last report" and "total". This version was
 * used to commission the mainframe link; the final firmware replaced it with
 * lighter per-frame debug output.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <stdint.h>
#include <libpynq.h>

#define RX_BUF_SIZE 256
#define UART_IDLE_TIMEOUT_MS 2000

void construct(uint8_t *dst, float v);
uint8_t checksum8(const uint8_t *buf, size_t n);

static inline uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

int parse_coordinates(const char *json, float *x, float *y) {
    const char *p = strstr(json, "\"coordinates\"");
    if (!p) return 0;

    const char *px = strstr(p, "\"X\"");
    if (!px) return 0;
    const char *cx = strchr(px, ':');
    if (!cx) return 0;
    if (sscanf(cx + 1, "%f", x) != 1) return 0;

    const char *py = strstr(p, "\"Y\"");
    if (!py) return 0;
    const char *cy = strchr(py, ':');
    if (!cy) return 0;
    if (sscanf(cy + 1, "%f", y) != 1) return 0;

    return 1;
}

int parse_message(const char *json, char *out, size_t out_size) {
    const char *p = strstr(json, "\"payload\"");
    if (!p) return 0;

    const char *start = strchr(p, ':');
    if (!start) return 0;

    start = strchr(start, '\"');
    if (!start) return 0;

    start++; // skip opening quote
    const char *end = strchr(start, '\"');
    if (!end) return 0;

    size_t len = (size_t)(end - start);
    if (len >= out_size) len = out_size - 1;

    memcpy(out, start, len);
    out[len] = '\0';
    return 1;
}

static void print_debug_summary(
    // framing counters
    int since_framed,   int total_framed,
    int since_overflow, int total_overflow,
    int since_partial,  int total_partial,

    // parse counters
    int since_coords_ok, int total_coords_ok,
    int since_coords_fail, int total_coords_fail,
    int since_msg_ok, int total_msg_ok,
    int since_msg_fail, int total_msg_fail,
    int since_both_ok, int total_both_ok,

    // send counters (best-effort; no delivery confirmation)
    int since_frames_sent, int total_frames_sent,
    int since_payloads_fwd, int total_payloads_fwd,

    // last-values snapshot
    const char *latest_json,
    int last_coords_ok, float last_x, float last_y,
    int last_msg_ok, const char *last_msg
) {
    printf("\n===== UART0 JSON DEBUG (idle >= %d ms) =====\n", UART_IDLE_TIMEOUT_MS);

    printf("Framed complete JSON: %d (since idle), %d (total)\n", since_framed, total_framed);
    printf("RX overflow drops:    %d (since idle), %d (total)\n", since_overflow, total_overflow);
    printf("Partial discarded:    %d (since idle), %d (total)\n", since_partial, total_partial);

    printf("\nParse results (counts across ALL framed JSONs):\n");
    printf("  coords OK:          %d (since idle), %d (total)\n", since_coords_ok, total_coords_ok);
    printf("  coords FAIL:        %d (since idle), %d (total)\n", since_coords_fail, total_coords_fail);
    printf("  payload OK:         %d (since idle), %d (total)\n", since_msg_ok, total_msg_ok);
    printf("  payload FAIL:       %d (since idle), %d (total)\n", since_msg_fail, total_msg_fail);
    printf("  BOTH OK:            %d (since idle), %d (total)\n", since_both_ok, total_both_ok);

    printf("\nTX actions (not a delivery guarantee):\n");
    printf("  tracking frames sent (UART0): %d (since idle), %d (total)\n", since_frames_sent, total_frames_sent);
    printf("  payloads forwarded (UART1):   %d (since idle), %d (total)\n", since_payloads_fwd, total_payloads_fwd);

    if (total_framed > 0) {
        printf("\nLast complete JSON:\n%s\n", latest_json);

        printf("\nParsed fields from LAST JSON:\n");
        printf("  coordinates: %s\n", last_coords_ok ? "OK" : "MISSING/INVALID");
        if (last_coords_ok) {
            printf("    X = %.6f\n", last_x);
            printf("    Y = %.6f\n", last_y);
        }
        printf("  payload:     %s\n", last_msg_ok ? "OK" : "MISSING/INVALID");
        if (last_msg_ok) {
            printf("    message = \"%s\"\n", last_msg);
        }
    } else {
        printf("\nNo complete JSON framed yet.\n");
    }

    printf("============================================\n");
}

int main(void) {
    pynq_init();
    uart_init(UART0);
    uart_init(UART1);

    switchbox_set_pin(IO_AR1, SWB_UART0_TX); //coordinate
    switchbox_set_pin(IO_AR0, SWB_UART0_RX);
    switchbox_set_pin(IO_AR3, SWB_UART1_TX); //message
    switchbox_set_pin(IO_AR2, SWB_UART1_RX);

    uint8_t rx_buf[RX_BUF_SIZE];
    size_t  rx_len = 0;

    char latest_json[RX_BUF_SIZE] = {0};
    int  latest_valid = 0;

    int depth     = 0;
    int in_string = 0;
    int escape    = 0;

    // totals
    int total_framed = 0, total_overflow = 0, total_partial_discard = 0;
    int total_coords_ok = 0, total_coords_fail = 0;
    int total_msg_ok = 0, total_msg_fail = 0;
    int total_both_ok = 0;
    int total_frames_sent = 0;
    int total_payloads_fwd = 0;

    // since last idle report
    int since_framed = 0, since_overflow = 0, since_partial_discard = 0;
    int since_coords_ok = 0, since_coords_fail = 0;
    int since_msg_ok = 0, since_msg_fail = 0;
    int since_both_ok = 0;
    int since_frames_sent = 0;
    int since_payloads_fwd = 0;

    // last snapshot
    int   last_coords_ok = 0;
    int   last_msg_ok = 0;
    float last_x = 0.0f, last_y = 0.0f;
    char  last_msg[128] = {0};

    int saw_any_byte_since_report = 0;
    uint64_t last_rx_ms = now_ms();

    while (1) {
        int received_this_iter = 0;

        // RX + framing
        while (uart_has_data(UART0)) {
            uint8_t b = uart_recv(UART0);

            received_this_iter = 1;
            saw_any_byte_since_report = 1;
            last_rx_ms = now_ms();

            if (depth == 0) {
                if (b == '{') {
                    depth     = 1;
                    in_string = 0;
                    escape    = 0;
                    rx_len    = 0;
                    rx_buf[rx_len++] = b;
                }
            } else {
                if (rx_len < RX_BUF_SIZE - 1) {
                    rx_buf[rx_len++] = b;
                } else {
                    total_overflow++; since_overflow++;
                    depth = 0; rx_len = 0; in_string = 0; escape = 0;
                    continue;
                }

                if (escape) {
                    escape = 0;
                } else if (b == '\\') {
                    if (in_string) escape = 1;
                } else if (b == '"') {
                    in_string = !in_string;
                } else if (!in_string) {
                    if (b == '{') depth++;
                    else if (b == '}') {
                        depth--;
                        if (depth == 0) {
                            rx_buf[rx_len] = '\0';
                            memcpy(latest_json, rx_buf, rx_len + 1);

                            latest_valid = 1;
                            total_framed++; since_framed++;

                            rx_len = 0; in_string = 0; escape = 0;
                        }
                    }
                }
            }
        }

        // Process latest JSON
        if (latest_valid) {
            latest_valid = 0;

            float x, y;
            char  message[128];

            last_coords_ok = parse_coordinates(latest_json, &x, &y);
            if (last_coords_ok) {
                last_x = x; last_y = y;
                total_coords_ok++; since_coords_ok++;

                uint8_t frame[10];
                frame[0] = 0xAA;
                construct(&frame[1], x);
                construct(&frame[5], y);
                frame[9] = checksum8(frame, 9);

                for (int i = 0; i < 10; i++)
                    uart_send(UART0, frame[i]);

                total_frames_sent++; since_frames_sent++;
            } else {
                total_coords_fail++; since_coords_fail++;
            }

            last_msg_ok = parse_message(latest_json, message, sizeof(message));
            if (last_msg_ok) {
                strncpy(last_msg, message, sizeof(last_msg) - 1);
                last_msg[sizeof(last_msg) - 1] = '\0';
                total_msg_ok++; since_msg_ok++;

                for (size_t i = 0; i < strlen(message); i++)
                    uart_send(UART1, (uint8_t)message[i]);
                uart_send(UART1, '\n');

                total_payloads_fwd++; since_payloads_fwd++;
            } else {
                last_msg[0] = '\0';
                total_msg_fail++; since_msg_fail++;
            }

            if (last_coords_ok && last_msg_ok) {
                total_both_ok++; since_both_ok++;
            }
        }

        // Idle-triggered debug (only after there was activity)
        if (saw_any_byte_since_report) {
            uint64_t idle_ms = now_ms() - last_rx_ms;
            if (!received_this_iter && idle_ms >= UART_IDLE_TIMEOUT_MS) {
                if (depth > 0) {
                    total_partial_discard++; since_partial_discard++;
                    depth = 0; rx_len = 0; in_string = 0; escape = 0;
                }

                print_debug_summary(
                    since_framed, total_framed,
                    since_overflow, total_overflow,
                    since_partial_discard, total_partial_discard,

                    since_coords_ok, total_coords_ok,
                    since_coords_fail, total_coords_fail,
                    since_msg_ok, total_msg_ok,
                    since_msg_fail, total_msg_fail,
                    since_both_ok, total_both_ok,

                    since_frames_sent, total_frames_sent,
                    since_payloads_fwd, total_payloads_fwd,

                    latest_json,
                    last_coords_ok, last_x, last_y,
                    last_msg_ok, last_msg
                );

                // reset since- counters
                since_framed = since_overflow = since_partial_discard = 0;
                since_coords_ok = since_coords_fail = 0;
                since_msg_ok = since_msg_fail = 0;
                since_both_ok = 0;
                since_frames_sent = 0;
                since_payloads_fwd = 0;

                saw_any_byte_since_report = 0;
                last_rx_ms = now_ms();
            }
        }

        
    }

    return 0;
}

void construct(uint8_t *dst, float v) {
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    dst[0] = (uint8_t)(u & 0xFF);
    dst[1] = (uint8_t)((u >> 8) & 0xFF);
    dst[2] = (uint8_t)((u >> 16) & 0xFF);
    dst[3] = (uint8_t)((u >> 24) & 0xFF);
}

uint8_t checksum8(const uint8_t *buf, size_t n) {
    uint32_t s = 0;
    for (size_t i = 0; i < n; ++i) s += buf[i];
    return (uint8_t)(s % 256);
}
