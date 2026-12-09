/*
 * Bring-up 1: UART "Hello World" + LCD
 * ====================================
 *
 * First UART test: routes UART0 to the PMOD A header, transmits a string byte
 * by byte (echoing each byte to the console) and draws it on the LCD.
 */

#include <libpynq.h>
#include <stdio.h>
#include <stdint.h>

#ifndef LIBPYNQ_FONTS
#define LIBPYNQ_FONTS "../../fonts"   /* overridden by the top-level Makefile */
#endif

int main(void) {
    pynq_init();
    switchbox_set_pin(IO_PMODA1, SWB_UART0_TX);
    switchbox_set_pin(IO_PMODA2, SWB_UART0_RX);

    display_t d;
    display_init(&d);
    displayBacklightOn(&d);
    displayFillScreen(&d, RGB_WHITE);

    FontxFile fx[2];
    InitFontx(fx, LIBPYNQ_FONTS "/ILGH24XB.FNT", "");

    uart_init(UART0);

    uint8_t byte[] = "Hello World!!!\n";
    int i = 0;

    while (byte[i] != '\0') {
        uart_send(UART0, byte[i]);
        printf("sent byte %d\n", byte[i]);
        i++;
        displayDrawString(&d, fx, 10, 30, byte, RGB_BLACK);
    }

    display_destroy(&d);
    pynq_destroy();
    return 0;
}
