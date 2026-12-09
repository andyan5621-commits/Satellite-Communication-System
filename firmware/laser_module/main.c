/*
 * Laser Module (transmitter)
 * ==========================
 *
 * Free-space optical transmitter. Text payloads from the message module arrive
 * on UART RX and are re-transmitted byte-for-byte on UART TX, whose pin drives
 * the laser-diode driver. The laser is therefore on-off keyed with a standard
 * UART waveform, which lets the receiver use an ordinary UART peripheral as
 * its demodulator.
 *
 *   message module UART1 TX --> UART0 RX (IO_AR0) [ laser ] UART0 TX (IO_AR1) --> laser driver
 *
 * Target: PYNQ-Z2 (Zynq-7000) running libpynq.
 */

#include <libpynq.h>
#include <stdint.h>
#include <stdio.h>

#define UART_LASER          UART0
#define UART_LASER_RX_PIN   IO_AR0   /* wired to message module IO_AR3 (UART1 TX) */
#define UART_LASER_TX_PIN   IO_AR1   /* drives the laser-diode driver            */

int main(void) {
    pynq_init();

    uart_init(UART_LASER);
    switchbox_set_pin(UART_LASER_RX_PIN, SWB_UART0_RX);
    switchbox_set_pin(UART_LASER_TX_PIN, SWB_UART0_TX);

    printf("Laser module: UART0 RX <- msg UART1 TX, UART0 TX -> laser diode\n");

    while (1) {
        if (uart_has_data(UART_LASER)) {
            uint8_t b = uart_recv(UART_LASER);
            uart_send(UART_LASER, b);  /* forward byte to the laser */
        }
    }

    /* unreachable */
    pynq_destroy();
    return 0;
}
