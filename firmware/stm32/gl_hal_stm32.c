/* See gl_hal_stm32.h. Storage = FatFs directory GL_IMG_DIR, images are uncompressed 24-bit BMP 320x240. */
#include "gl_hal_stm32.h"
#include "ff.h"
#include <string.h>

#ifndef GL_IMG_DIR
#define GL_IMG_DIR ""                 /* "" = SD root. Use "0:/IMG" etc. if images live in a folder */
#endif
#define TMP_NAME "UPLOAD.TMP"

static const gl_stm32_cfg_t *C;
static gl_hal_t hal;
static FIL wf; static bool w_open; static char w_name[GL_NAME_MAX + 1];
static FIL rf; static bool tx_active; static uint16_t tx_line, tx_h; static bool tx_hdr_sent;
static uint32_t bmp_data_off, bmp_row_bytes; static int32_t bmp_w;

static void path(char *out, const char *name) { strcpy(out, GL_IMG_DIR); if (GL_IMG_DIR[0]) strcat(out, "/"); strcat(out, name); }

/* ---- time ---- */
static uint32_t h_time(void *c) { (void)c; return C->unix_time(); }

/* ---- storage ---- */
static bool is_image(FILINFO *fi, const char *name) { return !(fi->fattrib & AM_DIR) && strcmp(name, TMP_NAME) != 0; }
static const char *fi_name(FILINFO *fi) {
#if defined(_USE_LFN) && _USE_LFN != 0
    return (fi->lfname && fi->lfname[0]) ? fi->lfname : fi->fname;     /* FatFs <= R0.12c */
#else
    return fi->fname;
#endif
}
static gl_err_t walk(uint16_t want, char name[32], uint32_t *size, uint16_t *total)
{
    DIR d; FILINFO fi; uint16_t k = 0; gl_err_t res = GL_ERR_NOFILE;
#if defined(_USE_LFN) && _USE_LFN != 0
    static char lfn[GL_NAME_MAX + 2]; fi.lfname = lfn; fi.lfsize = sizeof lfn;
#endif
    if (f_opendir(&d, GL_IMG_DIR[0] ? GL_IMG_DIR : "/") != FR_OK) { if (total) *total = 0; return GL_ERR_SD_BUSY; }
    while (f_readdir(&d, &fi) == FR_OK && fi.fname[0]) {
        const char *n = fi_name(&fi);
        if (!is_image(&fi, n) || strlen(n) > GL_NAME_MAX) continue;
        if (k == want && name) { strcpy(name, n); *size = fi.fsize; res = GL_OK; if (!total) break; }
        k++;
    }
    f_closedir(&d);
    if (total) *total = k;
    return res;
}
static uint16_t h_count(void *c) { (void)c; uint16_t t = 0; walk(0xFFFF, NULL, NULL, &t); return t; }
static gl_err_t h_list(void *c, uint16_t i, char name[32], uint32_t *size) { (void)c; return walk(i, name, size, NULL); }
static bool h_exists(void *c, const char *n) { (void)c; char p[64]; FILINFO fi; path(p, n); return f_stat(p, &fi) == FR_OK && !(fi.fattrib & AM_DIR); }
static gl_err_t h_remove(void *c, const char *n)
{
    (void)c; char p[64]; path(p, n);
    FRESULT r = f_unlink(p);
    return r == FR_OK ? GL_OK : r == FR_NO_FILE ? GL_ERR_NOFILE : r == FR_DENIED || r == FR_LOCKED ? GL_ERR_LOCKED : GL_ERR_SD_BUSY;
}
static gl_err_t h_wopen(void *c, const char *n, uint32_t size)
{
    (void)c; if (w_open) return GL_ERR_SD_BUSY;
    FATFS *fs; DWORD free_clust;
    if (f_getfree("", &free_clust, &fs) != FR_OK) return GL_ERR_SD_BUSY;
    uint64_t free_bytes = (uint64_t)free_clust * fs->csize * 512u;
    if (size > free_bytes) return GL_ERR_NOSPACE;
    char p[64]; path(p, TMP_NAME);
    if (f_open(&wf, p, FA_WRITE | FA_CREATE_ALWAYS) != FR_OK) return GL_ERR_SD_BUSY;
    strcpy(w_name, n); w_open = true; return GL_OK;
}
static gl_err_t h_write(void *c, const uint8_t *d, uint32_t n)
{
    (void)c; UINT bw; if (!w_open) return GL_ERR_SD_BUSY;
    FRESULT r = f_write(&wf, d, n, &bw);
    return (r == FR_OK && bw == n) ? GL_OK : (bw < n && r == FR_OK) ? GL_ERR_NOSPACE : GL_ERR_SD_BUSY;
}
static gl_err_t h_wclose(void *c, bool commit)
{
    (void)c; char tmp[64], dst[64]; path(tmp, TMP_NAME); path(dst, w_name);
    if (!w_open) return GL_ERR_SD_BUSY;
    FRESULT r = f_close(&wf); w_open = false;
    if (!commit || r != FR_OK) { f_unlink(tmp); return commit ? GL_ERR_SD_BUSY : GL_OK; }
    f_unlink(dst);                                    /* overwrite semantics; failure (no such file) is fine */
    return f_rename(tmp, dst) == FR_OK ? GL_OK : GL_ERR_SD_BUSY;
}

/* ---- SSTV transmitter: header once, then ONE image line per gl_stm32_poll() call ---- */
static bool h_txready(void *c) { (void)c; return C->modem_ready() && !tx_active; }
static bool h_txbusy(void *c) { (void)c; return tx_active; }
static void tx_finish(void) { if (tx_active) { sstv_no_tone(C->sstv); f_close(&rf); tx_active = false; } }
static void h_txabort(void *c) { (void)c; tx_finish(); }
static gl_err_t h_txstart(void *c, const char *n)
{
    (void)c; if (tx_active) return GL_ERR_QUEUE_NOTX;
    uint8_t h[54]; UINT br; char p[64]; path(p, n);
    if (f_open(&rf, p, FA_READ) != FR_OK) return GL_ERR_NOFILE;
    if (f_read(&rf, h, sizeof h, &br) != FR_OK || br != sizeof h || h[0] != 'B' || h[1] != 'M') goto bad;
    bmp_data_off = h[10] | (h[11] << 8) | (h[12] << 16) | ((uint32_t)h[13] << 24);
    bmp_w = (int32_t)(h[18] | (h[19] << 8) | (h[20] << 16) | ((uint32_t)h[21] << 24));
    int32_t bh = (int32_t)(h[22] | (h[23] << 8) | (h[24] << 16) | ((uint32_t)h[25] << 24));
    if (h[28] != 24 || h[30] != 0 || bmp_w != sstv_get_picture_width(C->sstv) || bh != sstv_get_picture_height(C->sstv)) goto bad;
    tx_h = (uint16_t)bh; bmp_row_bytes = ((uint32_t)bmp_w * 3u + 3u) & ~3u;
    tx_line = 0; tx_hdr_sent = false; tx_active = true;
    return GL_OK;
bad:
    f_close(&rf); return GL_ERR_QUEUE_NOTX;             /* not a 24-bit uncompressed BMP of the SSTV mode's size */
}
static void tx_pump(void)
{
    static uint32_t line[320]; uint8_t row[320 * 3]; UINT br;
    if (!tx_active) return;
    if (!tx_hdr_sent) { sstv_send_header(C->sstv); tx_hdr_sent = true; return; }       /* blocks ~1 s */
    if (tx_line >= tx_h) { tx_finish(); return; }
    /* BMP rows are stored bottom-up */
    if (f_lseek(&rf, bmp_data_off + (uint32_t)(tx_h - 1 - tx_line) * bmp_row_bytes) != FR_OK ||
        f_read(&rf, row, (UINT)bmp_w * 3u, &br) != FR_OK || br != (UINT)bmp_w * 3u) { tx_finish(); return; }
    for (int x = 0; x < bmp_w; x++) line[x] = ((uint32_t)row[3*x+2] << 16) | ((uint32_t)row[3*x+1] << 8) | row[3*x];   /* BGR -> 0xRRGGBB */
    sstv_send_line(C->sstv, line);                                                     /* blocks one line time */
    tx_line++;
}
static void h_uart(void *c, const uint8_t *d, size_t n) { (void)c; C->uart_write(d, n); }

void gl_stm32_init(gl_node_t *node, const gl_stm32_cfg_t *cfg, const uint8_t *key, size_t key_len,
                   const char *sat_call, uint8_t ssid)
{
    C = cfg;
    hal = (gl_hal_t){ 0, h_time, h_count, h_list, h_exists, h_remove, h_wopen, h_write, h_wclose,
                      h_txready, h_txstart, h_txbusy, h_txabort, h_uart };
    memset(node, 0, sizeof *node);
    node->hal = &hal; node->key = key; node->key_len = key_len; node->my_ssid = ssid;
    strncpy(node->sat_call, sat_call, 6);
    gl_node_init(node);
}
void gl_stm32_poll(gl_node_t *node)
{
    static uint32_t last_s;
    int b; while ((b = C->uart_read()) >= 0) gl_node_rx_byte(node, (uint8_t)b);
    uint32_t now = C->unix_time();
    if (now != last_s) { last_s = now; gl_node_tick(node); }
    tx_pump();       /* NB: blocks for one SSTV line (~0.3 s in Robot 72): UART RX must be interrupt/DMA + ring buffer */
}
