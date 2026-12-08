#include "gl_hdlc.h"
size_t gl_hdlc_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap)
{
    size_t o = 0;
    if (cap < 2) return 0;
    out[o++] = GL_HDLC_FLAG;
    for (size_t i = 0; i < n; i++) {
        uint8_t b = in[i];
        if (b == GL_HDLC_FLAG || b == GL_HDLC_ESC) {
            if (o + 2 > cap) return 0;
            out[o++] = GL_HDLC_ESC; out[o++] = (uint8_t)(b ^ 0x20u);
        } else {
            if (o + 1 > cap) return 0;
            out[o++] = b;
        }
    }
    if (o + 1 > cap) return 0;
    out[o++] = GL_HDLC_FLAG;
    return o;
}
void gl_hdlc_rx_init(gl_hdlc_rx_t *rx, uint8_t *buf, size_t cap)
{
    rx->buf = buf; rx->cap = cap; rx->len = 0; rx->esc = rx->overflow = rx->done = rx->sync = false;
}
int gl_hdlc_rx_feed(gl_hdlc_rx_t *rx, uint8_t b)
{
    if (rx->done) { rx->len = 0; rx->done = false; }
    if (b == GL_HDLC_FLAG) {
        int r = 0;
        if (rx->sync && rx->len > 0 && !rx->overflow && !rx->esc) { r = (int)rx->len; rx->done = true; }
        else rx->len = 0;
        rx->sync = true; rx->esc = false; rx->overflow = false;
        return r;
    }
    if (!rx->sync) return 0;                      /* wait for the first flag */
    if (rx->esc) { b ^= 0x20u; rx->esc = false; }
    else if (b == GL_HDLC_ESC) { rx->esc = true; return 0; }
    if (rx->len < rx->cap) rx->buf[rx->len++] = b; else rx->overflow = true;
    return 0;
}
