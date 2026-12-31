#include "gl_ax25.h"
#include "gl_crc.h"
#include <string.h>

static int enc_addr(const gl_ax25_addr_t *a, uint8_t *o, int last)
{
    size_t n = strlen(a->call);
    if (n < 1 || n > 6 || a->ssid > 15) return -1;
    for (size_t i = 0; i < 6; i++) {
        char c = i < n ? a->call[i] : ' ';
        if (i < n && !((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return -1;
        o[i] = (uint8_t)((uint8_t)c << 1);
    }
    o[6] = (uint8_t)(0x60u | (a->ssid << 1) | (last ? 1u : 0u));
    return 0;
}
static int dec_addr(const uint8_t *p, gl_ax25_addr_t *a, int *last)
{
    size_t n = 0;
    for (size_t i = 0; i < 6; i++) {
        if (p[i] & 1u) return -1;
        char c = (char)(p[i] >> 1);
        if (c == ' ') { for (size_t j = i; j < 6; j++) if ((p[j] >> 1) != ' ') return -1; break; }
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return -1;
        a->call[n++] = c;
    }
    if (n == 0) return -1;
    a->call[n] = 0;
    a->ssid = (p[6] >> 1) & 0x0Fu;
    *last = p[6] & 1;
    return 0;
}
size_t gl_ax25_build(const gl_ax25_frame_t *f, uint8_t *out, size_t cap)
{
    size_t need = 14 + 2 + f->info_len + 2;
    if (cap < need || (f->info_len && !f->info)) return 0;
    if (enc_addr(&f->dst, out, 0) || enc_addr(&f->src, out + 7, 1)) return 0;
    out[14] = f->control; out[15] = f->pid;
    if (f->info_len) memcpy(out + 16, f->info, f->info_len);
    uint16_t fcs = gl_crc16(out, 16 + f->info_len);
    out[16 + f->info_len] = (uint8_t)(fcs & 0xFF);
    out[17 + f->info_len] = (uint8_t)(fcs >> 8);
    return need;
}
int gl_ax25_parse(const uint8_t *raw, size_t len, gl_ax25_frame_t *f)
{
    if (len < 18) return -1;
    uint16_t fcs = gl_crc16(raw, len - 2);
    if (raw[len - 2] != (fcs & 0xFF) || raw[len - 1] != (fcs >> 8)) return -2;
    int l1, l2;
    if (dec_addr(raw, &f->dst, &l1) || dec_addr(raw + 7, &f->src, &l2) || l1 || !l2) return -3;
    f->control = raw[14]; f->pid = raw[15];
    f->info = raw + 16; f->info_len = len - 18;
    return 0;
}
