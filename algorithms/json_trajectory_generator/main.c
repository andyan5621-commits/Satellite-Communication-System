/*
 * JSON trajectory generator / message-path prototype
 * ==================================================
 *
 * First prototype of the message module, built before the mainframe was
 * available. It generates a synthetic elliptical trajectory
 * (x = 50 sin t, y = 30 cos t), serialises each point to JSON, parses it back
 * (testing the parse path), packs it into the binary tracking frame
 * (0xAA | float X | float Y | checksum) and transmits it once per second on
 * UART0 (PMOD A). The current point is shown on the LCD.
 *
 * Useful as a self-contained source of valid tracking frames.
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include <time.h>
#include <libpynq.h>
#ifndef LIBPYNQ_FONTS
#define LIBPYNQ_FONTS "../../fonts"   /* overridden by the top-level Makefile */
#endif
void construct(uint8_t *dst, float v);
uint8_t checksum8(const uint8_t *buf, size_t n);

int main(void) {
    pynq_init();
    uart_init(UART0);
    switchbox_set_pin(IO_PMODA1, SWB_UART0_TX); 
    switchbox_set_pin(IO_PMODA2, SWB_UART0_RX);
    display_t display;
    display_init(&display);

    FontxFile fx[2];
    InitFontx(fx, LIBPYNQ_FONTS "/ILGH24XB.FNT", "");
    displaySetFontDirection(&display, TEXT_DIRECTION0);
    displayFillScreen(&display, RGB_WHITE);

    srand(time(NULL)); //can be removed when live coord
    float t = 0.0f; //can be removed when live coord
    char line[64];

    while (1) {
        float x = 50.0f * sinf(t); //can be removed when live coord
        float y = 30.0f * cosf(t); //can be removed when live coord

        // Store the JSON in a string variable, can be removed when live coord
        char json[64];
        snprintf(json, sizeof(json), "{\"x\": %.2f, \"y\": %.2f}", x, y);

        // Print for debug
        printf("%s\n", json);

        // Now extract numbers back from the string
        float parsed_x, parsed_y;
        if (sscanf(json, " { \"x\" : %f , \"y\" : %f } ", &parsed_x, &parsed_y) == 2) {
            printf("Parsed: x=%.2f, y=%.2f\n", parsed_x, parsed_y);

                // -------- LCD UPDATE HERE --------

        // Clear a small bar at the top so text doesn't smear
        displayDrawFillRect(&display, 0, 0, DISPLAY_WIDTH - 1, 30, RGB_WHITE);

        // Make a text line: show x and y in units
        snprintf(line, sizeof(line), "x=%.1f  y=%.1f", parsed_x, parsed_y);

        // Draw it at (x=5, y=20) in display pixels
        displayDrawString(&display, fx, 5, 20, (uint8_t*)line, RGB_BLACK);
                // ---------------------------------

        } else {
            printf("Parse failed!\n");
        }

        uint8_t frame[10];
        frame[0] = 0xAA;
        construct(&frame[1], parsed_x);
        construct(&frame[5], parsed_y);
        frame[9] = checksum8(frame,9);

        for(int i = 0; i<10; i++){
          uart_send(UART0, frame[i]);
          printf("sent byte: (%d) %d\n", i, frame[i]);
        }

        sleep(1);
        t += 0.2f; //can be removed when live coord
    }
    return 0;
  }

    void construct(uint8_t *dst, float v) {
    // convert float -> uint32 bits
    uint32_t u;
    memcpy(&u, &v, sizeof u);
    dst[0] = (uint8_t)(u & 0xFF);
    dst[1] = (uint8_t)((u >> 8) & 0xFF);
    dst[2] = (uint8_t)((u >> 16) & 0xFF);
    dst[3] = (uint8_t)((u >> 24) & 0xFF);
}

    uint8_t checksum8(const uint8_t *buf, size_t n){
    uint32_t s = 0;
    for (size_t i = 0; i < n; ++i) s += buf[i];
    return s%256;
}
    

