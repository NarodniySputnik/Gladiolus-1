#ifndef GL_HDLC_H
#define GL_HDLC_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
/* Byte-oriented HDLC-like framing for the RS-485 UART bus (RFC 1662 style):
 *   0x7E <payload with 0x7E/0x7D escaped as 0x7D,b^0x20> 0x7E
 * (bit stuffing is NOT used: the bus is an async UART, not a bit stream). */
#define GL_HDLC_FLAG 0x7Eu
#define GL_HDLC_ESC  0x7Du

/* Returns encoded length, or 0 if `cap` is too small. */
size_t gl_hdlc_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);

typedef struct {
    uint8_t *buf;   size_t cap;   size_t len;
    bool esc, overflow, done, sync;
} gl_hdlc_rx_t;

void gl_hdlc_rx_init(gl_hdlc_rx_t *rx, uint8_t *buf, size_t cap);
/* Feed one received byte (safe to call from a UART ISR / main loop).
 * Returns length of a completed frame (data in rx->buf, valid until the next
 * call), or 0. Bytes before the first flag, overlong, aborted (7D 7E) and empty
 * frames are dropped. */
int gl_hdlc_rx_feed(gl_hdlc_rx_t *rx, uint8_t b);
#endif
