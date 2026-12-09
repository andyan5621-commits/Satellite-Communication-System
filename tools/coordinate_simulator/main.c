/*
 * Coordinate Simulator
 * ====================
 *
 * Test-pattern generator that stands in for the message module, so the
 * tracking module can be exercised end-to-end without the mainframe.
 * It streams 10-byte tracking frames at UPDATE_HZ over UART TX, cycling
 * through four motion patterns:
 *
 *   left-right sweep -> up-down sweep -> diagonal sweep -> circle
 *
 * with a short hold at the centre between patterns. Sweeps use a cosine
 * profile so the motion decelerates smoothly at the ends instead of
 * snapping the servos.
 *
 *   [ simulator ] UART0 TX (IO_AR1) --> tracking module UART0 RX (IO_AR0)
 *
 * The output range defaults to the tracking module's coordinate box
 * (0..COORD_MAX on both axes); keep COORD_MAX equal to X_MAX_UNITS /
 * Y_MAX_UNITS in firmware/tracking_module.
 *
 * Target: PYNQ-Z2 (Zynq-7000) running libpynq.
 */

#include <libpynq.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ======================================================================
 *                          CONFIG
 * ====================================================================== */

/* --- UART --- */
#define UART_PORT            UART0
#define UART_TX_PIN          IO_AR1

/* Update rate (Hz) and derived period */
#define UPDATE_HZ            50
#define UPDATE_PERIOD_MS     (1000 / UPDATE_HZ)

/* --- Output coordinate range ---
 * Must match the receiver's coordinate box (tracking module X/Y_MAX_UNITS). */
#define COORD_MAX            200.0f
#define OUT_MIN              0.0f
#define OUT_MAX              COORD_MAX
#define OUT_CENTER           (0.5f * COORD_MAX)

/* Motion amplitude as a fraction of the range (0.45 -> 5%..95%) */
#define AMP                  (0.45f * COORD_MAX)

/* Pattern durations (seconds) */
#define SEC_LEFT_RIGHT       5
#define SEC_UP_DOWN          5
#define SEC_DIAGONAL         5
#define SEC_CIRCLE           8

/* Circle settings */
#define CIRCLE_R             (0.45f * COORD_MAX)
#define CIRCLE_CCW           1       /* 1 = counterclockwise, 0 = clockwise */

/* Hold at centre between patterns (ms) */
#define HOLD_BETWEEN_MS      500

/* ======================================================================
 *                     Frame format (must match RX)
 *   [0]   = 0xAA
 *   [1:4] = float x  (little-endian)
 *   [5:8] = float y  (little-endian)
 *   [9]   = checksum8 over bytes [0..8] (sum mod 256)
 * ====================================================================== */

_Static_assert(sizeof(float) == 4, "This code requires 32-bit float.");

static inline uint8_t checksum8(const uint8_t *buf, size_t n) {
  uint32_t s = 0;
  for (size_t i = 0; i < n; ++i) s += buf[i];
  return (uint8_t)(s & 0xFFu);
}

static inline float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static void build_frame(uint8_t frame[10], float x, float y) {
  frame[0] = 0xAA;

  /* clamp to valid range */
  x = clampf(x, OUT_MIN, OUT_MAX);
  y = clampf(y, OUT_MIN, OUT_MAX);

  /* pack floats as little-endian bytes (Zynq ARM is little-endian) */
  memcpy(&frame[1], &x, 4);
  memcpy(&frame[5], &y, 4);

  frame[9] = checksum8(frame, 9);
}

static void uart_send_frame(const uint8_t frame[10]) {
  for (int i = 0; i < 10; ++i) {
    uart_send(UART_PORT, frame[i]);
  }
}

static void send_xy(float x, float y) {
  uint8_t frame[10];
  build_frame(frame, x, y);
  uart_send_frame(frame);
}

/* Run a pattern for N seconds at UPDATE_HZ; fn receives normalised time t in [0,1]. */
typedef void (*pattern_fn)(float t_norm);

static void run_pattern_seconds(int seconds, pattern_fn fn) {
  const int total_steps = seconds * UPDATE_HZ;
  for (int k = 0; k < total_steps; ++k) {
    float t = (total_steps <= 1) ? 0.0f : ((float)k / (float)(total_steps - 1));
    fn(t);
    sleep_msec(UPDATE_PERIOD_MS);
  }
}

static void hold_center_ms(int ms) {
  const int steps = (ms + UPDATE_PERIOD_MS - 1) / UPDATE_PERIOD_MS;
  for (int i = 0; i < steps; ++i) {
    send_xy(OUT_CENTER, OUT_CENTER);
    sleep_msec(UPDATE_PERIOD_MS);
  }
}

/* ======================================================================
 *                           Patterns
 * ====================================================================== */

static void pat_left_right(float t) {
  float x = OUT_CENTER + AMP * cosf(2.0f * (float)M_PI * t);
  send_xy(x, OUT_CENTER);
}

static void pat_up_down(float t) {
  float y = OUT_CENTER + AMP * cosf(2.0f * (float)M_PI * t);
  send_xy(OUT_CENTER, y);
}

static void pat_diagonal(float t) {
  float v = OUT_CENTER + AMP * cosf(2.0f * (float)M_PI * t);
  send_xy(v, v);
}

static void pat_circle(float t) {
  float ang = 2.0f * (float)M_PI * t;
  float s = sinf(ang);
  float c = cosf(ang);
  if (!CIRCLE_CCW) s = -s;

  send_xy(OUT_CENTER + CIRCLE_R * c, OUT_CENTER + CIRCLE_R * s);
}

/* ======================================================================
 *                                MAIN
 * ====================================================================== */

int main(void) {
  pynq_init();

  uart_init(UART_PORT);
  switchbox_set_pin(UART_TX_PIN, SWB_UART0_TX);

  /* Hold centre briefly so the receiver synchronises */
  hold_center_ms(500);

  while (1) {
    run_pattern_seconds(SEC_LEFT_RIGHT, pat_left_right);
    hold_center_ms(HOLD_BETWEEN_MS);

    run_pattern_seconds(SEC_UP_DOWN, pat_up_down);
    hold_center_ms(HOLD_BETWEEN_MS);

    run_pattern_seconds(SEC_DIAGONAL, pat_diagonal);
    hold_center_ms(HOLD_BETWEEN_MS);

    run_pattern_seconds(SEC_CIRCLE, pat_circle);
    hold_center_ms(HOLD_BETWEEN_MS);
  }

  /* unreachable */
  pynq_destroy();
  return 0;
}
