/*
 * Message Module
 * ==============
 *
 * Gateway between the ground-station "mainframe" and the two downstream
 * subsystems (tracking + laser communication).
 *
 *   mainframe --JSON/UART0 RX--> [ message module ] --binary frame/UART0 TX--> tracking module
 *                                                    --text line/UART1 TX-----> laser module
 *
 * Input (UART0 RX, IO_AR0): a stream of JSON objects, e.g.
 *     {"coordinates": {"X": 120.5, "Y": 42.0}, "payload": "HELLO"}
 *
 * The byte stream is framed into complete JSON objects with a small state
 * machine that tracks brace depth, string literals and escape sequences, so
 * braces inside strings do not break framing and partial/garbage input is
 * skipped until the next '{'.
 *
 * Outputs:
 *   - UART0 TX (IO_AR1): 10-byte tracking frame
 *         [0xAA][float X, LE][float Y, LE][checksum8 of bytes 0..8]
 *   - UART1 TX (IO_AR3): payload string terminated by '\n'
 *
 * See docs/protocol.md for the full wire format.
 *
 * Target: PYNQ-Z2 (Zynq-7000) running libpynq.
 */

#include <libpynq.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define RX_BUF_SIZE 256

/* ================= DEBUG CONTROL ================= */
#define DEBUG_ENABLE     1  /* 1 = ON, 0 = OFF                          */
#define DEBUG_PRINT_JSON 1  /* 1 = print full JSON for each framed object */
/* ================================================= */

#define TRACK_FRAME_SIZE  10
#define TRACK_FRAME_START 0xAA

static void pack_float_le(uint8_t *dst, float v);
static uint8_t checksum8(const uint8_t *buf, size_t n);

/* Extract "coordinates": {"X": <float>, "Y": <float>} from a JSON object. */
static int parse_coordinates(const char *json, float *x, float *y) {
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

/* Extract "payload": "<string>" from a JSON object into out (truncated if needed). */
static int parse_message(const char *json, char *out, size_t out_size) {
    const char *p = strstr(json, "\"payload\"");
    if (!p) return 0;

    const char *start = strchr(p, ':');
    if (!start) return 0;

    start = strchr(start, '\"');
    if (!start) return 0;

    start++; /* skip opening quote */
    const char *end = strchr(start, '\"');
    if (!end) return 0;

    size_t len = (size_t)(end - start);
    if (len >= out_size) len = out_size - 1;

    memcpy(out, start, len);
    out[len] = '\0';
    return 1;
}

#if DEBUG_ENABLE
static int dbg_reported_rx = 0;

static void dbg_on_first_rx(void) {
    if (!dbg_reported_rx) {
        dbg_reported_rx = 1;
        printf("\n[DEBUG] Incoming UART0 activity detected (bytes are arriving).\n");
        fflush(stdout);
    }
}

static void dbg_print_frame(const char *json,
                            int coords_ok, float x, float y,
                            int msg_ok, const char *msg) {
    printf("\n[DEBUG] ===== New UART0 JSON Frame =====\n");
#if DEBUG_PRINT_JSON
    printf("[DEBUG] Raw JSON:\n%s\n", json);
#endif
    printf("[DEBUG] Parsed coordinates: %s\n", coords_ok ? "OK" : "MISSING/INVALID");
    if (coords_ok) {
        printf("[DEBUG]   X = %.6f\n", x);
        printf("[DEBUG]   Y = %.6f\n", y);
    }
    printf("[DEBUG] Parsed payload:     %s\n", msg_ok ? "OK" : "MISSING/INVALID");
    if (msg_ok) {
        printf("[DEBUG]   message = \"%s\"\n", msg);
    }
    printf("[DEBUG] ================================\n");
    fflush(stdout);
}
#endif

int main(void) {
    pynq_init();
    uart_init(UART0);
    uart_init(UART1);

    switchbox_set_pin(IO_AR1, SWB_UART0_TX); /* coordinate out (tracking frames) */
    switchbox_set_pin(IO_AR0, SWB_UART0_RX); /* JSON in from mainframe           */
    switchbox_set_pin(IO_AR3, SWB_UART1_TX); /* message out to laser module      */
    switchbox_set_pin(IO_AR2, SWB_UART1_RX);

    uint8_t rx_buf[RX_BUF_SIZE];
    size_t  rx_len = 0;

    char latest_json[RX_BUF_SIZE] = {0};
    int  latest_valid = 0;

    /* JSON framing state */
    int depth     = 0;
    int in_string = 0;
    int escape    = 0;

    /* Snapshot of the last parsed object (for debug output) */
    int   last_coords_ok = 0;
    int   last_msg_ok = 0;
    float last_x = 0.0f, last_y = 0.0f;
    char  last_msg[128] = {0};

    /* Statistics */
    int total_framed = 0, total_overflow = 0;

    printf("Message module running.\n");
#if DEBUG_ENABLE
    printf("DEBUG_ENABLE=1: will print when first UART0 byte arrives, then each framed JSON + parsed fields.\n");
#else
    printf("DEBUG_ENABLE=0: no debug prints.\n");
#endif

    while (1) {
        /* ---------------- RX + framing (UART0) ---------------- */
        while (uart_has_data(UART0)) {
            uint8_t b = uart_recv(UART0);

#if DEBUG_ENABLE
            dbg_on_first_rx();
#endif

            if (depth == 0) {
                /* Idle: discard bytes until an object starts */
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
                    /* Overflow -> drop the current object and resynchronise */
                    total_overflow++;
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
                    if (b == '{') {
                        depth++;
                    } else if (b == '}') {
                        depth--;
                        if (depth == 0) {
                            /* Complete top-level object received */
                            rx_buf[rx_len] = '\0';
                            memcpy(latest_json, rx_buf, rx_len + 1);
                            latest_valid = 1;
                            total_framed++;
                            rx_len = 0; in_string = 0; escape = 0;
                        }
                    }
                }
            }
        }

        /* ---------------- Process latest JSON (if any) ---------------- */
        if (latest_valid) {
            latest_valid = 0;

            float x = 0.0f, y = 0.0f;
            char  message[128] = {0};

            /* Coordinates -> binary tracking frame on UART0 */
            last_coords_ok = parse_coordinates(latest_json, &x, &y);
            if (last_coords_ok) {
                last_x = x;
                last_y = y;

                uint8_t frame[TRACK_FRAME_SIZE];
                frame[0] = TRACK_FRAME_START;
                pack_float_le(&frame[1], x);
                pack_float_le(&frame[5], y);
                frame[9] = checksum8(frame, TRACK_FRAME_SIZE - 1);

                for (int i = 0; i < TRACK_FRAME_SIZE; i++)
                    uart_send(UART0, frame[i]);
            }

            /* Payload -> newline-terminated text on UART1 (laser module) */
            last_msg_ok = parse_message(latest_json, message, sizeof(message));
            if (last_msg_ok) {
                strncpy(last_msg, message, sizeof(last_msg) - 1);
                last_msg[sizeof(last_msg) - 1] = '\0';

                for (size_t i = 0; i < strlen(message); i++)
                    uart_send(UART1, (uint8_t)message[i]);
                uart_send(UART1, '\n');
            } else {
                last_msg[0] = '\0';
            }

#if DEBUG_ENABLE
            dbg_print_frame(latest_json,
                            last_coords_ok, last_x, last_y,
                            last_msg_ok, last_msg);
#endif
        }
    }

    /* unreachable */
    (void)total_framed;
    (void)total_overflow;
    return 0;
}

/* Serialise an IEEE-754 float as 4 little-endian bytes (endianness-independent). */
static void pack_float_le(uint8_t *dst, float v) {
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    dst[0] = (uint8_t)(u & 0xFF);
    dst[1] = (uint8_t)((u >> 8) & 0xFF);
    dst[2] = (uint8_t)((u >> 16) & 0xFF);
    dst[3] = (uint8_t)((u >> 24) & 0xFF);
}

/* 8-bit additive checksum: sum of bytes modulo 256. */
static uint8_t checksum8(const uint8_t *buf, size_t n) {
    uint32_t s = 0;
    for (size_t i = 0; i < n; ++i) s += buf[i];
    return (uint8_t)(s % 256);
}
