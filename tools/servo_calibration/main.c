/*
 * Servo Corner Calibration Tool
 * =============================
 *
 * Interactive jog tool used to calibrate the mirror servos. The operator
 * steps each servo's duty cycle from the keyboard until the laser spot sits on
 * a corner of the target area, saves that corner, repeats for all four
 * corners, and the tool prints ready-to-paste #defines for
 * firmware/tracking_module.
 *
 * Keys (send over the terminal, followed by Enter):
 *   a / d : X duty + / -
 *   w / s : Y duty + / -   (physical direction depends on the mechanics)
 *   1..4  : save corner TL (0,0), TR (Xmax,0), BL (0,Ymax), BR (Xmax,Ymax)
 *   p     : print calibration #defines
 *   q     : quit
 *
 * PWM wiring and polarity MUST match the tracking module.
 *
 * Target: PYNQ-Z2 (Zynq-7000) running libpynq.
 */

#include <libpynq.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>

/* ====================================================
 *                   CONFIGURATION
 * ==================================================== */

#define PWM_PERIOD_NS    20000000U   /* 20 ms */

/* Servo channels and pins (same as tracking module) */
#define SERVO_X_PWM_CH   PWM0
#define SERVO_Y_PWM_CH   PWM1
#define SERVO_X_PIN      IO_AR4
#define SERVO_Y_PIN      IO_AR5

/* Output polarity: MUST MATCH THE TRACKING MODULE
 * 0 = ticks = duty * period
 * 1 = ticks = period - (duty * period) */
#define SERVO_INVERT_OUTPUT  0

/* Start duty (inside the working range so the servo moves) */
#define START_X_DUTY    0.9350f
#define START_Y_DUTY    0.9350f

/* Step size per key press (0.000025 of the period = 0.5 us) */
#define STEP_DUTY       0.000025f

/* Safety clamp (duty fraction) */
#define DUTY_MIN        0.90f
#define DUTY_MAX        0.96f

/* ====================================================
 *                    UTILITIES
 * ==================================================== */

static float clampf(float x, float lo, float hi) {
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static uint32_t duty_to_ticks(float duty) {
    duty = clampf(duty, 0.0f, 1.0f);
    uint32_t ticks = (uint32_t)llroundf(duty * (float)PWM_PERIOD_NS);
#if SERVO_INVERT_OUTPUT
    if (ticks > PWM_PERIOD_NS) ticks = PWM_PERIOD_NS;
    ticks = PWM_PERIOD_NS - ticks;
#endif
    return ticks;
}

static void set_xy(float xd, float yd) {
    pwm_set_duty_cycle(SERVO_X_PWM_CH, duty_to_ticks(xd));
    pwm_set_duty_cycle(SERVO_Y_PWM_CH, duty_to_ticks(yd));
}

/* ====================================================
 *                      MAIN
 * ==================================================== */

int main(void) {
    pynq_init();

    pwm_init(SERVO_X_PWM_CH, PWM_PERIOD_NS);
    pwm_init(SERVO_Y_PWM_CH, PWM_PERIOD_NS);
    switchbox_set_pin(SERVO_X_PIN, SWB_PWM0);
    switchbox_set_pin(SERVO_Y_PIN, SWB_PWM1);

    /* Current duty values */
    float xd = START_X_DUTY;
    float yd = START_Y_DUTY;

    /* Saved corners */
    int   have00 = 0, have10 = 0, have01 = 0, have11 = 0;
    float X00 = 0.0f, X10 = 0.0f, X01 = 0.0f, X11 = 0.0f;
    float Y00 = 0.0f, Y10 = 0.0f, Y01 = 0.0f, Y11 = 0.0f;

    set_xy(xd, yd);

    printf("\n=== SERVO CORNER CALIBRATION ===\n");
    printf("Controls:\n");
    printf("  a / d : X duty + / -\n");
    printf("  w / s : Y duty + / -   (actual direction depends on mechanics)\n\n");

    printf("Save corners when the LASER dot is at:\n");
    printf("  1 : (0,0)    Top-Left\n");
    printf("  2 : (Xmax,0) Top-Right\n");
    printf("  3 : (0,Ymax) Bottom-Left\n");
    printf("  4 : (Xmax,Ymax) Bottom-Right\n\n");

    printf("Other keys:\n");
    printf("  p : print #defines for tracking code\n");
    printf("  q : quit\n");
    printf("=================================\n\n");
    fflush(stdout);

    while (1) {
        int c = getchar();
        if (c == EOF) continue;

        /* Jog servos */
        if (c == 'd') xd -= STEP_DUTY;
        if (c == 'a') xd += STEP_DUTY;
        if (c == 'w') yd += STEP_DUTY;
        if (c == 's') yd -= STEP_DUTY;

        xd = clampf(xd, DUTY_MIN, DUTY_MAX);
        yd = clampf(yd, DUTY_MIN, DUTY_MAX);

        set_xy(xd, yd);

        if (c == 'a' || c == 'd' || c == 'w' || c == 's') {
            printf("Current duty: X=%.6f  Y=%.6f\n", xd, yd);
            fflush(stdout);
        }

        /* Save corners */
        if (c == '1') {
            X00 = xd; Y00 = yd; have00 = 1;
            printf("Saved TL (0,0):       X00=%.6f  Y00=%.6f\n", X00, Y00);
            fflush(stdout);
        }
        if (c == '2') {
            X10 = xd; Y10 = yd; have10 = 1;
            printf("Saved TR (Xmax,0):    X10=%.6f  Y10=%.6f\n", X10, Y10);
            fflush(stdout);
        }
        if (c == '3') {
            X01 = xd; Y01 = yd; have01 = 1;
            printf("Saved BL (0,Ymax):    X01=%.6f  Y01=%.6f\n", X01, Y01);
            fflush(stdout);
        }
        if (c == '4') {
            X11 = xd; Y11 = yd; have11 = 1;
            printf("Saved BR (Xmax,Ymax): X11=%.6f  Y11=%.6f\n", X11, Y11);
            fflush(stdout);
        }

        /* Print defines for the tracking module */
        if (c == 'p') {
            printf("\n--- PASTE THESE INTO TRACKING CODE ---\n");
            if (have00 && have10 && have01 && have11) {
                printf("#define X00_DUTY %.6ff\n", X00);
                printf("#define X10_DUTY %.6ff\n", X10);
                printf("#define X01_DUTY %.6ff\n", X01);
                printf("#define X11_DUTY %.6ff\n", X11);
                printf("#define Y00_DUTY %.6ff\n", Y00);
                printf("#define Y10_DUTY %.6ff\n", Y10);
                printf("#define Y01_DUTY %.6ff\n", Y01);
                printf("#define Y11_DUTY %.6ff\n", Y11);
            } else {
                printf("// Not all corners saved yet. Missing:\n");
                if (!have00) printf("//   top-left (0,0)\n");
                if (!have10) printf("//   top-right (Xmax,0)\n");
                if (!have01) printf("//   bottom-left (0,Ymax)\n");
                if (!have11) printf("//   bottom-right (Xmax,Ymax)\n");
            }
            printf("--------------------------------------\n\n");
            fflush(stdout);
        }

        if (c == 'q') {
            printf("Exiting calibration.\n");
            fflush(stdout);
            break;
        }
    }

    pynq_destroy();
    return 0;
}
