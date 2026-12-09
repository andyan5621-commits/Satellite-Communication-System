/*
 * Tracking algorithm: analytic two-mirror beam-steering model
 * ===========================================================
 *
 * Alternative to the empirically calibrated tracker in firmware/tracking_module.
 * The laser beam is steered by two servo-driven mirrors (X mirror first, then
 * the Y mirror a distance s further along the beam). Instead of interpolating
 * measured corner values,
 * this version computes the required mirror rotation from the optics:
 *
 *     phi_y = 1/2 * atan( y / Dy )
 *     phi_x = 1/2 * atan( x / (s + sqrt(Dy^2 + y^2)) )
 *
 * The factor 1/2 is the mirror half-angle rule: rotating a mirror by phi
 * deflects the reflected beam by 2*phi. The X deflection acts over the lever
 * arm s + sqrt(Dy^2 + y^2) (separation plus the slanted Y-mirror-to-target
 * distance), which couples the axes.
 *
 * Mirror angles are mapped to PWM duty through a per-axis linear calibration
 * (duty window <-> angle endpoints, plus centre trim), then passed through a
 * deadband (suppresses servo buzz) and a slew-rate limiter (limits the step
 * per frame). Configuration is validated at start-up; an invalid config halts
 * the program instead of commanding unsafe PWM. RX statistics (ok / bad
 * checksum / partial frames) and the computed angles are printed whenever
 * the UART goes idle.
 *
 * Geometry constants: s = MIRROR_SEPARATION_CM, Dy = DISTANCE_DY_CM.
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
//                           HARDWARE CONFIG
//      Change ONLY values in this section as hardware stabilizes.
// ======================================================================

// ---------- PWM / Pins ----------
#define PWM_PERIOD_NS        20000000U    // 20 ms (servo frame)
#define SERVO_X_PWM_CH       PWM0
#define SERVO_Y_PWM_CH       PWM1
#define SERVO_X_PIN          IO_AR4
#define SERVO_Y_PIN          IO_AR5

// UART pin the backbone uses to send coordinates into this PYNQ
#define UART_PORT            UART0
#define UART_RX_PIN          IO_AR0

// ---------- Satellite geometry constants (cm) ----------
// From the two-mirror tracking derivation (s, Dy).
#define MIRROR_SEPARATION_CM 15.8f
#define DISTANCE_DY_CM       23.0f

// Convert incoming coordinate "units" into cm (tune this!)
#define COORD_UNITS_TO_CM    0.1f

// Offset of the backbone (x,y) origin from the optical neutral:
#define X_NEUTRAL_UNITS      0.0f
#define Y_NEUTRAL_UNITS      0.0f

// If axis direction is reversed, flip here:
#define X_SIGN               (+1.0f)
#define Y_SIGN               (+1.0f)

// ---------- Servo response window & calibration ----------
// These are the *commanded HIGH duty fractions* that you pass to pwm_set_duty_cycle.
// Example: a servo that only responds between 80 % and 98 % duty.
// Put the REAL measured window here (per axis, because servos differ).
#define SERVO_X_DUTY_MIN     0.80f
#define SERVO_X_DUTY_MAX     0.98f
#define SERVO_Y_DUTY_MIN     0.80f
#define SERVO_Y_DUTY_MAX     0.98f

// Where should "center" be inside that window?
// If physical center is exactly mid-window: set trim = 0.
#define SERVO_X_CENTER_TRIM  0.0000f   // added to center duty (fine trim)
#define SERVO_Y_CENTER_TRIM  0.0000f

// Mirror angle (deg) at each end of the usable duty window.
// This removes ALL ambiguity (active-low/active-high becomes irrelevant once you measure these).
//
// Example: if at SERVO_X_DUTY_MIN the mirror is at -55 degrees,
//          and at SERVO_X_DUTY_MAX it's at +55 degrees,
// put -55 and +55 here. If it moves opposite, swap signs.
#define X_ANGLE_AT_DUTY_MIN_DEG   (-60.0f)
#define X_ANGLE_AT_DUTY_MAX_DEG   (+60.0f)
#define Y_ANGLE_AT_DUTY_MIN_DEG   (-60.0f)
#define Y_ANGLE_AT_DUTY_MAX_DEG   (+60.0f)

// Deadband (duty units). Increase if jitter/buzzing.
#define SERVO_DEADBAND_DUTY  0.0005f   // ~0.05% of period

// Optional slew limit per update (duty units). Helps unstable mechanics.
#define SERVO_SLEW_LIMIT_DUTY 0.010f   // max 1.0% duty change per frame (set large to disable)

// ---------- UART framing ----------
#define FRAME_SIZE           10
#define FRAME_START_BYTE     0xAA
#define UART_IDLE_TIMEOUT_MS 2000

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// ======================================================================
//                              UTILITIES
// ======================================================================

static inline uint64_t now_ms(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static uint8_t checksum8(const uint8_t *buf, size_t n){
  uint32_t s = 0;
  for (size_t i = 0; i < n; ++i) s += buf[i];
  return (uint8_t)(s & 0xFFu);
}

static float assemble_float_le(const uint8_t *buf){
  uint32_t u = 0;
  u |= (uint32_t)buf[0];
  u |= ((uint32_t)buf[1] << 8);
  u |= ((uint32_t)buf[2] << 16);
  u |= ((uint32_t)buf[3] << 24);
  float f;
  memcpy(&f, &u, sizeof(f));
  return f;
}

static float clampf(float x, float lo, float hi){
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

static uint32_t duty_to_ticks(float duty){
  duty = clampf(duty, 0.0f, 1.0f);
  return (uint32_t)llroundf(duty * (float)PWM_PERIOD_NS);
}

static void die_bad_config(const char *msg){
  printf("\nCONFIG ERROR: %s\n", msg);
  printf("Refusing to run to avoid commanding invalid PWM.\n\n");
  while (1) { sleep_msec(1000); }
}

// Map mirror angle (deg) to duty fraction using explicit endpoints.
// Linear, and fully determined by the calibration numbers.
static float map_angle_deg_to_duty(
  float angle_deg,
  float duty_min, float duty_max,
  float angle_at_duty_min_deg, float angle_at_duty_max_deg,
  float center_trim
){
  if (!(duty_min >= 0.0f && duty_min <= 1.0f)) die_bad_config("duty_min not in [0,1]");
  if (!(duty_max >= 0.0f && duty_max <= 1.0f)) die_bad_config("duty_max not in [0,1]");
  if (fabsf(angle_at_duty_max_deg - angle_at_duty_min_deg) < 1e-6f) die_bad_config("angle endpoints equal");

  // Clamp angle into calibrated range
  float a_lo = fminf(angle_at_duty_min_deg, angle_at_duty_max_deg);
  float a_hi = fmaxf(angle_at_duty_min_deg, angle_at_duty_max_deg);
  angle_deg = clampf(angle_deg, a_lo, a_hi);

  // Linear interpolation in "angle space"
  float t = (angle_deg - angle_at_duty_min_deg) / (angle_at_duty_max_deg - angle_at_duty_min_deg);
  float duty = duty_min + t * (duty_max - duty_min);

  // Optional fine trim around the center
  float center = 0.5f * (duty_min + duty_max) + center_trim;
  float halfspan = 0.5f * fabsf(duty_max - duty_min);

  // Apply trim without exceeding window
  duty = clampf(duty, center - halfspan, center + halfspan);
  return duty;
}

static float apply_deadband_and_slew(float target, float prev){
  // deadband
  if (fabsf(target - prev) < SERVO_DEADBAND_DUTY) return prev;

  // slew-limit
  if (SERVO_SLEW_LIMIT_DUTY > 0.0f) {
    float d = target - prev;
    if (d >  SERVO_SLEW_LIMIT_DUTY) d =  SERVO_SLEW_LIMIT_DUTY;
    if (d < -SERVO_SLEW_LIMIT_DUTY) d = -SERVO_SLEW_LIMIT_DUTY;
    return prev + d;
  }
  return target;
}

// ======================================================================
//                         TRACKING GEOMETRY (doc)
// ======================================================================
// φy = 0.5 * atan(yc / Dy)
// φx = 0.5 * atan( xc / (s + sqrt(Dy^2 + yc^2)) )
// (Half-angle rule: mirror rotates half the beam deflection.) 

static float mirror_phi_y_deg(float y_cm){
  float yc = y_cm;
  float phi = 0.5f * atanf(yc / DISTANCE_DY_CM);   // radians
  return (180.0f / (float)M_PI) * phi;
}

static float mirror_phi_x_deg(float x_cm, float y_cm){
  float yc = y_cm;
  float Ly = sqrtf(DISTANCE_DY_CM * DISTANCE_DY_CM + yc * yc);
  float Lx = MIRROR_SEPARATION_CM + Ly;
  float phi = 0.5f * atanf(x_cm / Lx);            // radians
  return (180.0f / (float)M_PI) * phi;
}

// ======================================================================
//                                 MAIN
// ======================================================================

int main(void) {
  // Basic config sanity checks that prevent silent wrong output:
  if (PWM_PERIOD_NS < 1000000U) die_bad_config("PWM_PERIOD_NS too small (should be ~20ms)");

  // Duty window sanity:
  if (SERVO_X_DUTY_MIN == SERVO_X_DUTY_MAX) die_bad_config("SERVO_X_DUTY_MIN == SERVO_X_DUTY_MAX");
  if (SERVO_Y_DUTY_MIN == SERVO_Y_DUTY_MAX) die_bad_config("SERVO_Y_DUTY_MIN == SERVO_Y_DUTY_MAX");

  pynq_init();
  uart_init(UART_PORT);

  pwm_init(SERVO_X_PWM_CH, PWM_PERIOD_NS);
  pwm_init(SERVO_Y_PWM_CH, PWM_PERIOD_NS);

  switchbox_set_pin(SERVO_X_PIN, SWB_PWM0);
  switchbox_set_pin(SERVO_Y_PIN, SWB_PWM1);
  switchbox_set_pin(UART_RX_PIN, SWB_UART0_RX);

  // Center both servos (center of their calibrated window)
  float x_center = 0.5f * (SERVO_X_DUTY_MIN + SERVO_X_DUTY_MAX) + SERVO_X_CENTER_TRIM;
  float y_center = 0.5f * (SERVO_Y_DUTY_MIN + SERVO_Y_DUTY_MAX) + SERVO_Y_CENTER_TRIM;
  x_center = clampf(x_center, fminf(SERVO_X_DUTY_MIN, SERVO_X_DUTY_MAX), fmaxf(SERVO_X_DUTY_MIN, SERVO_X_DUTY_MAX));
  y_center = clampf(y_center, fminf(SERVO_Y_DUTY_MIN, SERVO_Y_DUTY_MAX), fmaxf(SERVO_Y_DUTY_MIN, SERVO_Y_DUTY_MAX));

  float last_x_duty = x_center;
  float last_y_duty = y_center;

  pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(last_x_duty));
  pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(last_y_duty));

  // UART frame assembly
  uint8_t frame[FRAME_SIZE];
  int state = 0, idx = 0;

  // Debug counters
  int total_ok = 0, total_bad = 0, total_partial = 0;
  int since_ok = 0, since_bad = 0, since_partial = 0;

  float last_x_cm = 0.0f, last_y_cm = 0.0f;
  float last_phi_x = 0.0f, last_phi_y = 0.0f;

  uint64_t last_rx_ms = now_ms();
  int saw_any_byte_since_report = 0;

  while (1) {
    int received_this_iter = 0;

    while (uart_has_data(UART_PORT)) {
      received_this_iter = 1;
      saw_any_byte_since_report = 1;
      last_rx_ms = now_ms();

      uint8_t b = uart_recv(UART_PORT);

      if (state == 0) {
        if (b == FRAME_START_BYTE) {
          frame[0] = FRAME_START_BYTE;
          idx = 1;
          state = 1;
        }
      } else {
        frame[idx++] = b;

        if (idx == FRAME_SIZE) {
          if (checksum8(frame, FRAME_SIZE - 1) == frame[FRAME_SIZE - 1]) {
            total_ok++; since_ok++;

            float x_units = assemble_float_le(&frame[1]) - X_NEUTRAL_UNITS;
            float y_units = assemble_float_le(&frame[5]) - Y_NEUTRAL_UNITS;

            float x_cm = X_SIGN * (x_units * COORD_UNITS_TO_CM);
            float y_cm = Y_SIGN * (y_units * COORD_UNITS_TO_CM);

            last_x_cm = x_cm;
            last_y_cm = y_cm;

            // Geometry → mirror rotation angles (deg)
            float phi_x_deg = mirror_phi_x_deg(x_cm, y_cm);
            float phi_y_deg = mirror_phi_y_deg(y_cm);
            last_phi_x = phi_x_deg;
            last_phi_y = phi_y_deg;

            // Map angles → duty (calibrated window)
            float x_duty = map_angle_deg_to_duty(
              phi_x_deg,
              SERVO_X_DUTY_MIN, SERVO_X_DUTY_MAX,
              X_ANGLE_AT_DUTY_MIN_DEG, X_ANGLE_AT_DUTY_MAX_DEG,
              SERVO_X_CENTER_TRIM
            );
            float y_duty = map_angle_deg_to_duty(
              phi_y_deg,
              SERVO_Y_DUTY_MIN, SERVO_Y_DUTY_MAX,
              Y_ANGLE_AT_DUTY_MIN_DEG, Y_ANGLE_AT_DUTY_MAX_DEG,
              SERVO_Y_CENTER_TRIM
            );

            // deadband + slew to stabilize unstable hardware
            x_duty = apply_deadband_and_slew(x_duty, last_x_duty);
            y_duty = apply_deadband_and_slew(y_duty, last_y_duty);

            last_x_duty = x_duty;
            last_y_duty = y_duty;

            pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(x_duty));
            pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(y_duty));

          } else {
            total_bad++; since_bad++;
          }

          state = 0;
          idx = 0;
        }
      }
    }

    // Print summary after idle
    if (saw_any_byte_since_report) {
      uint64_t idle_ms = now_ms() - last_rx_ms;
      if (!received_this_iter && idle_ms >= UART_IDLE_TIMEOUT_MS) {

        if (state == 1 && idx > 0) {
          total_partial++; since_partial++;
          state = 0; idx = 0;
        }

        printf("\n===== RX DEBUG (idle >= %d ms) =====\n", UART_IDLE_TIMEOUT_MS);
        printf("OK: %d (since), %d (total)\n", since_ok, total_ok);
        printf("BAD: %d (since), %d (total)\n", since_bad, total_bad);
        printf("PARTIAL: %d (since), %d (total)\n", since_partial, total_partial);
        printf("x,y (cm): %.3f , %.3f\n", last_x_cm, last_y_cm);
        printf("phi_x,phi_y (deg): %.3f , %.3f\n", last_phi_x, last_phi_y);
        printf("duty_x,duty_y: %.4f , %.4f\n", last_x_duty, last_y_duty);
        printf("ticks_x,ticks_y: %" PRIu32 " , %" PRIu32 "\n",
               duty_to_ticks(last_x_duty), duty_to_ticks(last_y_duty));
        printf("===================================\n");

        since_ok = since_bad = since_partial = 0;
        saw_any_byte_since_report = 0;
        last_rx_ms = now_ms();
      }
    }
  }

  // unreachable
  pynq_destroy();
  return 0;
}
