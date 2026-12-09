/*
 * Bring-up 3: coordinate frame, protocol v0 (loopback test)
 * =========================================================
 *
 * First version of the coordinate link: angles encoded as fixed-point
 * centi-degrees in uint16 (little-endian) behind a 0xAA start byte.
 *
 *   [0xAA][x_lo][x_hi][y_lo][y_hi]     (5 bytes, no integrity check)
 *
 * Test: UART0 TX (PMOD A1) is looped back to UART0 RX (PMOD A2) on the same
 * board. The program sends one frame, resynchronises on 0xAA, reassembles
 * both values and prints them.
 *
 *   sent:     AA 18 2F 4A 23   (120.56 deg -> 12056 = 0x2F18, 90.338 deg -> 9034 = 0x234A)
 *   output:   Received: 120.56, 90.34      (within the 0.01 deg resolution)
 *
 * Limitations addressed by the final protocol (see docs/protocol.md):
 *   - no integrity check, so a corrupted byte becomes a wrong servo command;
 *   - fixed-point degrees tie the link to one angle convention.
 * The final 10-byte frame adds an additive checksum and carries IEEE-754
 * floats so the tracking module can work in target-area units.
 */

#include <libpynq.h>
#include <stdio.h>
#include <math.h>

int main(void) {
    pynq_init();
    uart_init(UART0);
    switchbox_set_pin(IO_PMODA1, SWB_UART0_TX);
    switchbox_set_pin(IO_PMODA2, SWB_UART0_RX);

    float deg_x = 120.56;
    float deg_y = 90.338;

    uint16_t x = (uint16_t)lroundf(deg_x * 100);
    uint16_t y = (uint16_t)lroundf(deg_y * 100);

    uint8_t data[5];
    data[0] = 0xAA;
    data[1] = (uint8_t)(x & 0xFF);
    data[2] = (uint8_t)(x >> 8);
    data[3] = (uint8_t)(y & 0xFF);
    data[4] = (uint8_t)(y >> 8);

    for (int i = 0; i < 5; i++) {
        uart_send(UART0, data[i]);
        printf("sent: %d\r\n", data[i]);
    }

    /* Receiver side (self-looped): resynchronise on the start byte */
    while (uart_recv(UART0) != 0xAA) {
        printf("resyncing\n");
    }

    uint8_t x1 = uart_recv(UART0);
    uint8_t x2 = uart_recv(UART0);
    uint8_t y1 = uart_recv(UART0);
    uint8_t y2 = uart_recv(UART0);

    /* Reassemble little-endian uint16 and convert back to degrees */
    uint16_t X = (uint16_t)(x1 | (x2 << 8));
    uint16_t Y = (uint16_t)(y1 | (y2 << 8));

    printf("Received: %.2f, %.2f\n", X / 100.0f, Y / 100.0f);

    pynq_destroy();
    return EXIT_SUCCESS;
}
