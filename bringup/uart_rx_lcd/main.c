/*
 * Bring-up: UART line receiver with LCD display ("logic-level receiver")
 * =====================================================================
 *
 * Receiver half of the first board-to-board UART test. Receives bytes on
 * UART0 RX (PMOD A2) until '\n', prints the line to the console and draws it
 * on the LCD. Paired with bringup/uart_hello as the transmitter (PMOD A1 ->
 * PMOD A2, common ground).
 *
 * Verified output:  RX: Hello World!!!
 */

#include <libpynq.h>
#ifndef LIBPYNQ_FONTS
#define LIBPYNQ_FONTS "../../fonts"   /* overridden by the top-level Makefile */
#endif
#include <stdio.h>
#include <stdint.h>

int main(void) {
    pynq_init();
    switchbox_set_pin(IO_PMODA2, SWB_UART0_RX);

    display_t d;
    display_init(&d);
    displayBacklightOn(&d);
    displayFillScreen(&d, RGB_WHITE);

    FontxFile fx[2];
    InitFontx(fx, LIBPYNQ_FONTS "/ILGH24XB.FNT", "");

    uart_init(UART0);

    /* Receive one line (bounded so the terminator always fits) */
    char buf[64];
    size_t n = 0;
    while (n < sizeof(buf) - 1) {
        uint8_t b = uart_recv(UART0);
        buf[n++] = (char)b;
        if (b == '\n') break;
    }
    buf[n] = '\0';

    printf("RX: %s", buf);
    displayDrawString(&d, fx, 10, 30, (uint8_t *)buf, RGB_BLACK);

    display_destroy(&d);
    pynq_destroy();
    return EXIT_SUCCESS;
}
