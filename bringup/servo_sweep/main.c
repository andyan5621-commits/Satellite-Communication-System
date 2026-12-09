/*
 * Bring-up 4: servo sweep / working-band characterisation
 * =======================================================
 *
 * Sweeps servo A through 0..180 "degrees" in 10-degree steps, mapped
 * linearly onto the empirically chosen duty band of 92.0 %..94.2 % of the
 * 20 ms period. The same band underlies the calibration values and safety
 * clamps in the tracking module.
 */

#include <libpynq.h>

#define PWM_PERIOD_NS (uint32_t)20000000
#define PWM_CH_SERVO_A PWM0
#define PWM_CH_SERVO_B PWM1

#define AR_SERVO_A  IO_AR4
#define AR_SERVO_B  IO_AR5

#define SERVO_A     (uint8_t)1
#define SERVO_B     (uint8_t)2

/* Empirically measured working band (duty fraction of the period) */
#define DUTY_LOW    0.92f
#define DUTY_HIGH   0.942f

static void move_servo_deg(int servo, float deg) {
  float steps = deg / 180;                /* 0..1 */
  float ax = steps * (DUTY_HIGH - DUTY_LOW);
  float pwm_calc = (ax + DUTY_LOW) * PWM_PERIOD_NS;
  switch (servo) {
    case SERVO_A:
      pwm_set_duty_cycle(PWM_CH_SERVO_A, (uint32_t)pwm_calc);
      break;
    case SERVO_B:
      pwm_set_duty_cycle(PWM_CH_SERVO_B, (uint32_t)pwm_calc);
      break;
    default:
      break;
  }
}

int main(void) {
  pynq_init();

  pwm_init(PWM_CH_SERVO_A, PWM_PERIOD_NS);
  pwm_init(PWM_CH_SERVO_B, PWM_PERIOD_NS);

  switchbox_set_pin(AR_SERVO_A, SWB_PWM0);
  switchbox_set_pin(AR_SERVO_B, SWB_PWM1);

  pwm_set_duty_cycle(PWM_CH_SERVO_A, 0.9 * PWM_PERIOD_NS);
  pwm_set_duty_cycle(PWM_CH_SERVO_B, 0.9 * PWM_PERIOD_NS);

  while (true) {
    for (uint8_t degree = 0; degree < 180; degree += 10) {
      move_servo_deg(SERVO_A, degree);
      sleep_msec(100);
    }
  }

  /* unreachable */
  pynq_destroy();
  return EXIT_SUCCESS;
}
