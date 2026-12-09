/*
 * Tracking algorithm: configurable mapping with smoothing and auto-ranging
 * ========================================================================
 *
 * Intermediate tracker between the geometric model and the final firmware.
 * Features, all selected at compile time:
 *
 *   USE_BILINEAR = 0  linear per-axis map from 4 edge duties
 *                      (X: left/right, Y: top/bottom)
 *   USE_BILINEAR = 1  bilinear map from 8 corner duties (handles X/Y coupling;
 *                      this is what the final firmware uses)
 *
 *   Deadband + slew-rate limiting of the commanded duty (smooth motion,
 *   no jitter on small coordinate noise).
 *
 *   LEARN_MAX_MODE = 1  servos are not driven; the program records the
 *                       largest X/Y received so the coordinate range of the
 *                       mainframe can be measured and pasted into
 *                       X_MAX_UNITS / Y_MAX_UNITS.
 *
 *   Frame resync on a start byte mid-frame, and idle-time RX statistics
 *   (ok / bad checksum / partial frames).
 *
 * Frame format and pins are identical to firmware/tracking_module.
 */

#include <libpynq.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <inttypes.h>

// ======================================================================
//                      CONFIG YOU MEASURE (ONLY EDIT HERE)
// ======================================================================

// ---- PWM hardware ----
#define PWM_PERIOD_NS        20000000U    // 20ms servo frame
#define SERVO_X_PWM_CH       PWM0
#define SERVO_Y_PWM_CH       PWM1
#define SERVO_X_PIN          IO_AR4
#define SERVO_Y_PIN          IO_AR5

// ---- UART from Message Module ----
#define UART_PORT            UART0
#define UART_RX_PIN          IO_AR0

// Message Module -> Tracking frame format
#define FRAME_SIZE           10
#define FRAME_START_BYTE     0xAA

// Idle debug print
#define UART_IDLE_TIMEOUT_MS 2000

// ---- Coordinate system ----
// Home is top-left = (0,0). Coords are positive. Y increases DOWN.
#define X_HOME_UNITS         0.0f
#define Y_HOME_UNITS         0.0f

// Coordinate span of the satellite plane (must be > 0 for tracking mode;
// LEARN_MAX_MODE can measure it)
#define X_MAX_UNITS          300.0f
#define Y_MAX_UNITS          200.0f

// ---- Mapping method ----
// 0 = simplest (4 numbers total): X depends only on X, Y depends only on Y
// 1 = better (8 numbers): bilinear corners (handles X/Y coupling)
#define USE_BILINEAR         0

// ---- Servo duty values (fraction of one PWM period) ----
// These are duty FRACTIONS, e.g. 0.920f means 92.0% of 20ms.
// Put the REAL values that make the laser hit the requested edges/corners.
//
// SIMPLE MODE (USE_BILINEAR=0): you only need these 4
#define X_DUTY_AT_LEFT        0.9420f  // laser at X=0 (left edge)
#define X_DUTY_AT_RIGHT       0.9200f  // laser at X=Xmax (right edge)
#define Y_DUTY_AT_TOP         0.9420f  // laser at Y=0 (top edge)
#define Y_DUTY_AT_BOTTOM      0.9200f  // laser at Y=Ymax (bottom edge)

// BILINEAR MODE (USE_BILINEAR=1): uses these 8
#define X00_DUTY 0.9420f   // (0,0) top-left
#define X10_DUTY 0.9200f   // (Xmax,0) top-right
#define X01_DUTY 0.9410f   // (0,Ymax) bottom-left
#define X11_DUTY 0.9190f   // (Xmax,Ymax) bottom-right
#define Y00_DUTY 0.9420f
#define Y10_DUTY 0.9410f
#define Y01_DUTY 0.9200f
#define Y11_DUTY 0.9190f

// ---- Safety clamp (must lie within the measured working window) ----
#define SERVO_X_DUTY_MIN      0.905f
#define SERVO_X_DUTY_MAX      0.955f
#define SERVO_Y_DUTY_MIN      0.905f
#define SERVO_Y_DUTY_MAX      0.955f

// ---- Output polarity switch ----
// If the servo signal chain is active-low while libpynq sets the HIGH time,
// the output must be inverted; determine this with a single bench test.
// 0 = output ticks = duty * period
// 1 = output ticks = period - (duty * period)
#define SERVO_INVERT_OUTPUT   0

// ---- Smoothness (optional) ----
// To minimise lag, set SLEW_LIMIT_DUTY large (e.g. 1.0f) or 0 to disable.
#define SERVO_DEADBAND_DUTY   0.0002f
#define SERVO_SLEW_LIMIT_DUTY 0.0100f

// ---- Helpful mode: learn max coords automatically ----
// 0 = normal tracking (requires X_MAX_UNITS/Y_MAX_UNITS set)
// 1 = learn mode: prints max seen X/Y so you can paste into defines
#define LEARN_MAX_MODE        0

// ======================================================================
//                             UTILITIES
// ======================================================================

static inline uint64_t now_ms(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static float lerp(float a, float b, float t) {
  return a + (b - a) * t;
}

#if USE_BILINEAR
static float bilerp(float c00, float c10, float c01, float c11, float u, float v) {
  float top = lerp(c00, c10, u);
  float bot = lerp(c01, c11, u);
  return lerp(top, bot, v);
}
#endif

static uint8_t checksum8(const uint8_t *buf, size_t n) {
  uint32_t s = 0;
  for (size_t i = 0; i < n; ++i) s += buf[i];
  return (uint8_t)(s & 0xFFu);
}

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

static uint32_t duty_to_ticks(float duty_frac) {
  duty_frac = clampf(duty_frac, 0.0f, 1.0f);
  uint32_t ticks = (uint32_t)llroundf(duty_frac * (float)PWM_PERIOD_NS);
#if SERVO_INVERT_OUTPUT
  if (ticks > PWM_PERIOD_NS) ticks = PWM_PERIOD_NS;
  ticks = PWM_PERIOD_NS - ticks;
#endif
  return ticks;
}

static float apply_deadband_and_slew(float target, float prev) {
  if (fabsf(target - prev) < SERVO_DEADBAND_DUTY) return prev;

  if (SERVO_SLEW_LIMIT_DUTY > 0.0f) {
    float d = target - prev;
    if (d >  SERVO_SLEW_LIMIT_DUTY) d =  SERVO_SLEW_LIMIT_DUTY;
    if (d < -SERVO_SLEW_LIMIT_DUTY) d = -SERVO_SLEW_LIMIT_DUTY;
    return prev + d;
  }
  return target;
}

// ======================================================================
//                                 MAIN
// ======================================================================

int main(void) {
  pynq_init();
  uart_init(UART_PORT);

  pwm_init(SERVO_X_PWM_CH, PWM_PERIOD_NS);
  pwm_init(SERVO_Y_PWM_CH, PWM_PERIOD_NS);

  switchbox_set_pin(SERVO_X_PIN, SWB_PWM0);
  switchbox_set_pin(SERVO_Y_PIN, SWB_PWM1);
  switchbox_set_pin(UART_RX_PIN, SWB_UART0_RX);

  // Start at "home-ish" command
  float last_x_duty = clampf(X_DUTY_AT_LEFT,  SERVO_X_DUTY_MIN, SERVO_X_DUTY_MAX);
  float last_y_duty = clampf(Y_DUTY_AT_TOP,   SERVO_Y_DUTY_MIN, SERVO_Y_DUTY_MAX);
  pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(last_x_duty));
  pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(last_y_duty));

  // UART frame assembly
  uint8_t frame[FRAME_SIZE];
  int state = 0, idx = 0;

  // Debug + learn
  int total_ok=0,total_bad=0,total_partial=0;
  int since_ok=0,since_bad=0,since_partial=0;

  float max_x_seen = 0.0f, max_y_seen = 0.0f;

  uint64_t last_rx_ms = now_ms();
  int saw_any = 0;

  while (1) {
    int received_this_iter = 0;

    while (uart_has_data(UART_PORT)) {
      received_this_iter = 1;
      saw_any = 1;
      last_rx_ms = now_ms();

      uint8_t b = uart_recv(UART_PORT);

      if (state == 0) {
        if (b == FRAME_START_BYTE) {
          frame[0] = FRAME_START_BYTE;
          idx = 1;
          state = 1;
        }
      } else {
        // robust resync: new start byte mid-frame
        if (b == FRAME_START_BYTE) {
          frame[0] = FRAME_START_BYTE;
          idx = 1;
          continue;
        }

        frame[idx++] = b;

        if (idx == FRAME_SIZE) {
          if (checksum8(frame, FRAME_SIZE - 1) == frame[FRAME_SIZE - 1]) {
            total_ok++; since_ok++;

            float x_units = assemble_float_le(&frame[1]) - X_HOME_UNITS;
            float y_units = assemble_float_le(&frame[5]) - Y_HOME_UNITS;

            // coords are positive; clamp at 0
            if (x_units < 0) x_units = 0;
            if (y_units < 0) y_units = 0;

            if (x_units > max_x_seen) max_x_seen = x_units;
            if (y_units > max_y_seen) max_y_seen = y_units;

#if LEARN_MAX_MODE
            // In learn mode: do NOT command servos, just keep collecting max
            (void)last_x_duty; (void)last_y_duty;
#else
            // Normal mode requires X/Y max
            if (!(X_MAX_UNITS > 0.0f && Y_MAX_UNITS > 0.0f)) {
              // Refuse to move if range not set
              // (still counts frames + prints max seen)
            } else {
              // Clamp into the defined box
              x_units = clampf(x_units, 0.0f, X_MAX_UNITS);
              y_units = clampf(y_units, 0.0f, Y_MAX_UNITS);

              float u = x_units / X_MAX_UNITS;   // 0..1
              float v = y_units / Y_MAX_UNITS;   // 0..1 (down)

              float x_duty, y_duty;

#if USE_BILINEAR
              x_duty = bilerp(X00_DUTY, X10_DUTY, X01_DUTY, X11_DUTY, u, v);
              y_duty = bilerp(Y00_DUTY, Y10_DUTY, Y01_DUTY, Y11_DUTY, u, v);
#else
              x_duty = lerp(X_DUTY_AT_LEFT,  X_DUTY_AT_RIGHT,  u);
              y_duty = lerp(Y_DUTY_AT_TOP,   Y_DUTY_AT_BOTTOM, v);
#endif

              // Safety clamp to known-working band
              x_duty = clampf(x_duty, SERVO_X_DUTY_MIN, SERVO_X_DUTY_MAX);
              y_duty = clampf(y_duty, SERVO_Y_DUTY_MIN, SERVO_Y_DUTY_MAX);

              // optional smoothing
              x_duty = apply_deadband_and_slew(x_duty, last_x_duty);
              y_duty = apply_deadband_and_slew(y_duty, last_y_duty);

              last_x_duty = x_duty;
              last_y_duty = y_duty;

              pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(x_duty));
              pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(y_duty));
            }
#endif

          } else {
            total_bad++; since_bad++;
          }

          state = 0;
          idx = 0;
        }
      }
    }

    // idle summary
    if (saw_any) {
      uint64_t idle_ms = now_ms() - last_rx_ms;
      if (!received_this_iter && idle_ms >= UART_IDLE_TIMEOUT_MS) {
        if (state == 1 && idx > 0) { total_partial++; since_partial++; state = 0; idx = 0; }

        printf("\n=== TRACKING (MAPPING) DEBUG ===\n");
        printf("OK: %d since / %d total\n", since_ok, total_ok);
        printf("BAD: %d since / %d total\n", since_bad, total_bad);
        printf("PARTIAL: %d since / %d total\n", since_partial, total_partial);
        printf("max seen: X=%.3f  Y=%.3f (paste as X_MAX_UNITS/Y_MAX_UNITS if this is the true max)\n",
               max_x_seen, max_y_seen);
#if !LEARN_MAX_MODE
        printf("last duties: X=%.6f  Y=%.6f\n", last_x_duty, last_y_duty);
#endif
        printf("SERVO_INVERT_OUTPUT=%d\n", SERVO_INVERT_OUTPUT);
        printf("================================\n");

        since_ok = since_bad = since_partial = 0;
        saw_any = 0;
        last_rx_ms = now_ms();
      }
    }
  }

  pynq_destroy();
  return 0;
}
