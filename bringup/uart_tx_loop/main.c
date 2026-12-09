/*
 * Bring-up 2: continuous UART transmit
 * ====================================
 *
 * Streams "hello\n" every 10 ms on the Arduino-header UART pin used by the
 * final system. A steady, known text source for checking board-to-board
 * wiring and the newline-terminated message path (e.g. into the decoding
 * module).
 */

#include <libpynq.h>
#include <stdint.h>
#include <string.h>

#define UART_PORT   UART0
#define UART_TX_PIN IO_AR1

int main(void) {
  pynq_init();
  uart_init(UART_PORT);
  switchbox_set_pin(UART_TX_PIN, SWB_UART0_TX);

  const char msg[] = "hello\n";

  while (1) {
    for (size_t i = 0; i < strlen(msg); ++i) {
      uart_send(UART_PORT, (uint8_t)msg[i]);
    }
    sleep_msec(10);
  }

  pynq_destroy();
  return 0;
}
