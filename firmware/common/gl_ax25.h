#ifndef GL_AX25_H
#define GL_AX25_H
#include <stdint.h>
#include <stddef.h>
/* AX.25 UI frames (no digipeaters). "Extended addressing of subsystems"
 * (ТЗ 4.2) is done through the SSID of the satellite callsign. */
enum gl_subsys {
    GL_SS_GROUND = 0, GL_SS_MOTHER = 1, GL_SS_OBC1 = 2, GL_SS_OBC2 = 3,
    GL_SS_MODEM1 = 4, GL_SS_MODEM2 = 5, GL_SS_BROADCAST = 15
};
#define GL_AX25_UI   0x03u
#define GL_AX25_PID  0xF0u   /* no layer 3 */

typedef struct { char call[7]; uint8_t ssid; } gl_ax25_addr_t;   /* call: upper-case, NUL terminated, 1..6 chars */
typedef struct {
    gl_ax25_addr_t dst, src;
    uint8_t control, pid;
    const uint8_t *info; size_t info_len;
} gl_ax25_frame_t;

/* Builds raw frame (addresses, control, pid, info, FCS low byte first).
 * Returns length, 0 on error (bad callsign / small buffer). */
size_t gl_ax25_build(const gl_ax25_frame_t *f, uint8_t *out, size_t cap);
/* 0 = ok; -1 too short; -2 FCS mismatch; -3 bad address field.
 * f->info points into `raw`. */
int gl_ax25_parse(const uint8_t *raw, size_t len, gl_ax25_frame_t *f);
#endif
