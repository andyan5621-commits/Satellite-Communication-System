/*
 * Tracking Module
 * ===============
 *
 * Receives satellite coordinates from the message module over UART and steers
 * the laser beam onto the satellite with two servo-driven mirrors (X and Y).
 *
 *   message module --10-byte frame/UART0 RX (IO_AR0)--> [ tracking ] --PWM0 (IO_AR4)--> X-mirror servo
 *                                                                    --PWM1 (IO_AR5)--> Y-mirror servo
 *
 * Frame format: [0xAA][float X, LE][float Y, LE][checksum8 of bytes 0..8]
 *
 * Coordinate -> servo mapping
 * ---------------------------
 * The two-mirror optics are not orthogonal (the beam path to the X mirror
 * depends on the Y deflection, and mounting is imperfect), so a single linear
 * map per axis is not accurate. Instead the laser is calibrated at the four corners of the target
 * area (see tools/servo_calibration) and the duty cycle for each servo is
 * obtained by bilinear interpolation between those 8 values:
 *
 *     duty(u,v) = lerp( lerp(c00, c10, u), lerp(c01, c11, u), v )
 *
 * with u, v the normalised target coordinates in [0, 1]. The result is then
 * clamped to a safe duty band so a corrupt coordinate can never drive the
 * mirror servos into their mechanical end stops.
 *
 * See docs/calibration.md for details.
 *
 * Target: PYNQ-Z2 (Zynq-7000) running libpynq.
 */

#include <libpynq.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ======================================================================
 *                            CONFIGURATION
 * ====================================================================== */

/* ---- PWM hardware ---- */
#define PWM_PERIOD_NS        20000000U    /* 20 ms servo frame (50 Hz) */
#define SERVO_X_PWM_CH       PWM0
#define SERVO_Y_PWM_CH       PWM1
#define SERVO_X_PIN          IO_AR4
#define SERVO_Y_PIN          IO_AR5

/* ---- UART from Message Module ---- */
#define UART_PORT            UART0
#define UART_RX_PIN          IO_AR0

/* Frame: 0xAA + 4B float X + 4B float Y + 1B checksum */
#define FRAME_SIZE           10
#define FRAME_START_BYTE     0xAA

/* ---- Coordinate system ----
 * Home is top-left (0,0). Y increases DOWN. */
#define X_MIN_UNITS          0.0f
#define Y_MIN_UNITS          0.0f
#define X_MAX_UNITS          200.0f
#define Y_MAX_UNITS          200.0f

/* ---- 4-corner (8-value) calibration ----
 * Duty fractions (0.0-1.0) of the PWM period, measured with
 * tools/servo_calibration:
 *
 *   X00/Y00: top-left     (0,0)
 *   X10/Y10: top-right    (Xmax,0)
 *   X01/Y01: bottom-left  (0,Ymax)
 *   X11/Y11: bottom-right (Xmax,Ymax)
 */
#define X00_DUTY 0.9420f
#define X10_DUTY 0.9200f
#define X01_DUTY 0.9410f
#define X11_DUTY 0.9190f

#define Y00_DUTY 0.9420f
#define Y10_DUTY 0.9410f
#define Y01_DUTY 0.9200f
#define Y11_DUTY 0.9190f

/* ---- Safety clamp for duties (keep within mechanical working band) ---- */
#define SERVO_X_DUTY_MIN     0.905f
#define SERVO_X_DUTY_MAX     0.955f
#define SERVO_Y_DUTY_MIN     0.905f
#define SERVO_Y_DUTY_MAX     0.955f

/* ---- Output polarity switch ----
 * 0 = normal:   ticks = duty * period
 * 1 = inverted: ticks = period - (duty * period)
 * Must match the setting used during calibration. */
#define SERVO_INVERT_OUTPUT  0

/* ======================================================================
 *                              UTILITIES
 * ====================================================================== */

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static float lerp(float a, float b, float t) {
    return a + (b - a) * t;
}

/* Bilinear interpolation over the unit square:
 * c(u,v) from corners c00 (0,0), c10 (1,0), c01 (0,1), c11 (1,1). */
static float bilerp(float c00, float c10, float c01, float c11, float u, float v) {
    float top = lerp(c00, c10, u);  /* along top edge as u goes 0->1 */
    float bot = lerp(c01, c11, u);  /* along bottom edge             */
    return lerp(top, bot, v);       /* between top and bottom        */
}

/* 8-bit additive checksum: sum of bytes modulo 256. */
static uint8_t checksum8(const uint8_t *buf, size_t n) {
    uint32_t s = 0;
    for (size_t i = 0; i < n; ++i) s += buf[i];
    return (uint8_t)(s & 0xFFu);
}

/* Assemble an IEEE-754 float from 4 little-endian bytes. */
static float assemble_float_le(const uint8_t *buf) {
    uint32_t u = 0;
    u |= (uint32_t)buf[0];
    u |= ((uint32_t)buf[1] << 8);
    u |= ((uint32_t)buf[2] << 16);
    u |= ((uint32_t)buf[3] << 24);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

/* Convert a duty fraction (0.0-1.0) to PWM ticks, with optional inversion. */
static uint32_t duty_to_ticks(float duty_frac) {
    duty_frac = clampf(duty_frac, 0.0f, 1.0f);
    uint32_t ticks = (uint32_t)llroundf(duty_frac * (float)PWM_PERIOD_NS);
#if SERVO_INVERT_OUTPUT
    if (ticks > PWM_PERIOD_NS) ticks = PWM_PERIOD_NS;
    ticks = PWM_PERIOD_NS - ticks;
#endif
    return ticks;
}

/* Map (x_units, y_units) to (duty_x, duty_y) using the 4-corner bilinear map. */
static void map_coords_to_duties(float x_units, float y_units,
                                 float *duty_x, float *duty_y) {
    /* Clamp coordinates inside the physical target area */
    x_units = clampf(x_units, X_MIN_UNITS, X_MAX_UNITS);
    y_units = clampf(y_units, Y_MIN_UNITS, Y_MAX_UNITS);

    /* Normalised coordinates u,v in [0,1] */
    float u = (x_units - X_MIN_UNITS) / (X_MAX_UNITS - X_MIN_UNITS);  /* 0=left, 1=right  */
    float v = (y_units - Y_MIN_UNITS) / (Y_MAX_UNITS - Y_MIN_UNITS);  /* 0=top,  1=bottom */

    /* Bilinear interpolation for each servo */
    float x_duty = bilerp(X00_DUTY, X10_DUTY, X01_DUTY, X11_DUTY, u, v);
    float y_duty = bilerp(Y00_DUTY, Y10_DUTY, Y01_DUTY, Y11_DUTY, u, v);

    /* Clamp to safety band */
    *duty_x = clampf(x_duty, SERVO_X_DUTY_MIN, SERVO_X_DUTY_MAX);
    *duty_y = clampf(y_duty, SERVO_Y_DUTY_MIN, SERVO_Y_DUTY_MAX);
}

/* Blocking receive of a single valid frame.
 *
 * Byte-level state machine: hunt for the start byte, collect FRAME_SIZE bytes,
 * verify the checksum. A start byte seen mid-frame triggers a resync, and a
 * frame with a bad checksum is silently dropped. */
static void recv_frame_blocking(float *x, float *y) {
    static uint8_t frame[FRAME_SIZE];
    static int state = 0;  /* 0 = waiting for start, 1 = receiving rest */
    static int idx   = 0;

    while (1) {
        while (!uart_has_data(UART_PORT)) {
            /* busy-wait for the next byte */
        }
        uint8_t b = uart_recv(UART_PORT);

        if (state == 0) {
            if (b == FRAME_START_BYTE) {
                frame[0] = b;
                idx = 1;
                state = 1;
            }
        } else {
            /* New start byte mid-frame -> resynchronise */
            if (b == FRAME_START_BYTE && idx < FRAME_SIZE) {
                frame[0] = b;
                idx = 1;
                continue;
            }

            frame[idx++] = b;

            if (idx == FRAME_SIZE) {
                uint8_t expected = checksum8(frame, FRAME_SIZE - 1);
                uint8_t got      = frame[FRAME_SIZE - 1];

                state = 0;
                idx   = 0;

                if (expected == got) {
                    *x = assemble_float_le(&frame[1]);
                    *y = assemble_float_le(&frame[5]);
                    return;
                }
                /* bad checksum -> drop frame and keep listening */
            }
        }
    }
}

/* ======================================================================
 *                                MAIN
 * ====================================================================== */

int main(void) {
    pynq_init();

    /* UART from message module */
    uart_init(UART_PORT);
    switchbox_set_pin(UART_RX_PIN, SWB_UART0_RX);

    /* PWM channels and pin routing */
    pwm_init(SERVO_X_PWM_CH, PWM_PERIOD_NS);
    pwm_init(SERVO_Y_PWM_CH, PWM_PERIOD_NS);
    switchbox_set_pin(SERVO_X_PIN, SWB_PWM0);
    switchbox_set_pin(SERVO_Y_PIN, SWB_PWM1);

    /* Move to home (top-left) at startup */
    float duty_x_home, duty_y_home;
    map_coords_to_duties(X_MIN_UNITS, Y_MIN_UNITS, &duty_x_home, &duty_y_home);
    pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(duty_x_home));
    pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(duty_y_home));

    printf("Tracking started. Waiting for coordinates...\n");

    while (1) {
        float x_units, y_units;
        float duty_x, duty_y;

        /* 1) Receive one valid (X,Y) frame from the message module */
        recv_frame_blocking(&x_units, &y_units);

        /* 2) Map coordinates to duty cycles using the calibration */
        map_coords_to_duties(x_units, y_units, &duty_x, &duty_y);

        /* 3) Update servos */
        pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(duty_x));
        pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(duty_y));

        /* printf("X=%.2f Y=%.2f  dutyX=%.6f dutyY=%.6f\n", x_units, y_units, duty_x, duty_y); */
    }

    /* unreachable */
    pynq_destroy();
    return 0;
}
