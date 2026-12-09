/*
 * Tracking algorithm v0: geometry -> servo pulse width (first prototype)
 * =====================================================================
 *
 * First working end-to-end tracker. Uses the same two-mirror geometry as
 * algorithms/mirror_geometry_tracking, but converts the mirror angle straight
 * into a standard hobby-servo pulse width:
 *
 *     pulse_us = 1500 + 10 us/deg * phi_deg
 *
 * Coordinates are offset by the laser spot's position at mirror neutral
 * (X/Y_NEUTRAL_UNITS) and scaled to cm. Each received frame is shown on the
 * PYNQ LCD ("x=.. y=..", or "wrong checksum").
 *
 * Note: this prototype assumes 10 ns PWM ticks (period 2,000,000) and a
 * non-inverting servo driver. Later versions moved to a 20,000,000-tick
 * period and compensate for the inverting servo-driver stage; see
 * docs/calibration.md.
 */

#include <libpynq.h>   
#ifndef LIBPYNQ_FONTS
#define LIBPYNQ_FONTS "../../fonts"   /* overridden by the top-level Makefile */
#endif
#include <stdint.h>  
#include <stdio.h> 
#include <stdlib.h>
#include <string.h> 
#include <math.h>
#include <unistd.h>

#define scaling 0.1f //in centimetre
#define seperation 5.0f //in cm (need actual measurement)
#define D_y 26.0f //in cm
#define X_NEUTRAL_UNITS  23.0f   // laser spot when mirrors at neutral
#define Y_NEUTRAL_UNITS -11.0f

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

uint8_t checksum8(const uint8_t *buf, size_t n);
float assemble(uint8_t *buf);
uint32_t pwm_y(float y, float D);
uint32_t pwm_x(float dx_cm, float dy_cm, float Dy_cm, float s_cm);

int main(void) {
  pynq_init();
  uart_init(UART0);
  pwm_init (PWM0, 2000000);
  pwm_init (PWM1, 2000000);
  switchbox_set_pin(IO_AR4, SWB_PWM0); //pwm0 for x (switchbox can change accordingly based on output pin)
  switchbox_set_pin(IO_AR5, SWB_PWM1); //pwm1 for y (switchbox can change accordingly based on output pin)
  switchbox_set_pin(IO_AR0, SWB_UART0_RX); //switchbox can change accordingly based on output pin
  display_t display;
  display_init(&display);
  FontxFile fx[2];
  InitFontx(fx, LIBPYNQ_FONTS "/ILGH24XB.FNT", "");  
  displaySetFontDirection(&display, TEXT_DIRECTION0);
  displayFillScreen(&display, RGB_WHITE);
  uint8_t buffer[10];
  uint8_t b;
  float x = 0;
  float y = 0;
  pwm_set_duty_cycle(PWM0, 150000);
  pwm_set_duty_cycle(PWM1, 150000);

  getchar();

  char line[64];
  while(1){
    do{
      b = uart_recv(UART0);
    }while(b!=0xAA);

    buffer[0] = b;

    for(int i = 1; i<10; i++){ //receiving frame[1-10] where frame[0] already checked previously
      buffer[i] = uart_recv(UART0);
    }
    displayDrawFillRect(&display, 0, 0, DISPLAY_WIDTH - 1, 80, RGB_WHITE);
    if(checksum8(buffer, 9) == buffer[9]){
      x = assemble(&buffer[1]) - X_NEUTRAL_UNITS;
      y = assemble(&buffer[5]) - Y_NEUTRAL_UNITS;

      snprintf(line, sizeof(line), "Received/processed:");
      displayDrawString(&display, fx, 5, 40, (uint8_t*)line, RGB_BLACK);

      snprintf(line, sizeof(line), "x=%.2f  y=%.2f", x, y);
      displayDrawString(&display, fx, 5, 60, (uint8_t*)line, RGB_BLACK);

      pwm_set_duty_cycle(PWM0, pwm_x(x*scaling,y*scaling,D_y,seperation));
      pwm_set_duty_cycle(PWM1, pwm_y(y*scaling,D_y));
    }else{
      snprintf(line, sizeof(line), "wrong checksum");
      displayDrawString(&display, fx, 5, 40, (uint8_t*)line, RGB_BLACK);
    }
  }

  pynq_destroy();
  return EXIT_SUCCESS;
}
uint8_t checksum8(const uint8_t *buf, size_t n){
    uint32_t s = 0;
    for (size_t i = 0; i < n; ++i) s += buf[i];
    return s%256;
}
float assemble(uint8_t *buf){
  uint32_t coord = 0;
  coord = coord | (uint32_t)buf[0];
  coord = coord | ((uint32_t)buf[1]<<8);
  coord = coord | ((uint32_t)buf[2]<<16);
  coord = coord | ((uint32_t)buf[3]<<24);

  float f;
  memcpy(&f,&coord,sizeof(f));
  return f;
}
uint32_t pwm_y(float y, float D){
  return (uint32_t)llround((100*(1500.0f + 10.0f * (180.0f / M_PI) * 0.5f * atanf(y / D))));
}
uint32_t pwm_x(float dx_cm, float dy_cm, float Dy_cm, float s_cm){
    // diagonal distance from Y mirror to target
    float Ly = sqrtf(Dy_cm * Dy_cm + dy_cm * dy_cm);
    // effective path length for X deflection
    float Lx = s_cm + Ly;
    // mirror angle in radians
    float theta_x = 0.5f * atanf(dx_cm / Lx);
    // rad -> deg -> µs -> ticks
    float pwm_us = 1500.0f + 10.0f * (180.0f / M_PI) * theta_x;
    return (uint32_t)llroundf(100.0f * pwm_us);
}
