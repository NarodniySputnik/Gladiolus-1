#include "mock_hal.h"
#include <string.h>
const uint8_t MOCK_KEY[16] = {0x47,0x4c,0x41,0x44,0x49,0x4f,0x4c,0x55,0x53,0x2d,0x54,0x45,0x53,0x54,0x2d,0x31}; /* "GLADIOLUS-TEST-1" */

static mock_file_t *find(mock_t *m, const char *n)
{
    for (int i = 0; i < MOCK_FILES; i++) if (m->files[i].used && !strcmp(m->files[i].name, n)) return &m->files[i];
    return NULL;
}
static uint32_t used_bytes(mock_t *m) { uint32_t s = 0; for (int i = 0; i < MOCK_FILES; i++) if (m->files[i].used) s += m->files[i].size; return s; }
static uint32_t h_time(void *c) { return ((mock_t *)c)->now; }
static uint16_t h_count(void *c) { mock_t *m = c; uint16_t k = 0; for (int i = 0; i < MOCK_FILES; i++) k += m->files[i].used; return k; }
static gl_err_t h_list(void *c, uint16_t idx, char name[32], uint32_t *size)
{
    mock_t *m = c; uint16_t k = 0;
    for (int i = 0; i < MOCK_FILES; i++) if (m->files[i].used) { if (k++ == idx) { strcpy(name, m->files[i].name); *size = m->files[i].size; return GL_OK; } }
    return GL_ERR_NOFILE;
}
static bool h_exists(void *c, const char *n) { return find(c, n) != NULL; }
static gl_err_t h_remove(void *c, const char *n) { mock_file_t *f = find(c, n); if (!f) return GL_ERR_NOFILE; f->used = false; return GL_OK; }
static gl_err_t h_wopen(void *c, const char *n, uint32_t size)
{
    mock_t *m = c;
    if (m->wr_open) return GL_ERR_SD_BUSY;
    mock_file_t *old = find(m, n);
    uint32_t avail = m->capacity - used_bytes(m) + (old ? old->size : 0);
    if (size > avail || size > MOCK_FILE_MAX) return GL_ERR_NOSPACE;
    m->wr_open = true; strcpy(m->wr_name, n); m->wr_size = size; m->wr_len = 0;
    return GL_OK;
}
static gl_err_t h_write(void *c, const uint8_t *d, uint32_t n)
{
    mock_t *m = c;
    if (!m->wr_open || m->wr_len + n > m->wr_size) return GL_ERR_SD_BUSY;
    memcpy(m->wr_buf + m->wr_len, d, n); m->wr_len += n; return GL_OK;
}
static gl_err_t h_wclose(void *c, bool commit)
{
    mock_t *m = c;
    if (!m->wr_open) return GL_ERR_SD_BUSY;
    m->wr_open = false;
    if (!commit) return GL_OK;
    mock_file_t *f = find(m, m->wr_name);
    if (!f) for (int i = 0; i < MOCK_FILES; i++) if (!m->files[i].used) { f = &m->files[i]; break; }
    if (!f) return GL_ERR_NOSPACE;
    f->used = true; strcpy(f->name, m->wr_name); f->size = m->wr_len; memcpy(f->data, m->wr_buf, m->wr_len);
    return GL_OK;
}
static bool h_txready(void *c) { return ((mock_t *)c)->tx_ready_flag; }
static gl_err_t h_txstart(void *c, const char *n)
{
    mock_t *m = c;
    if (!find(m, n)) return GL_ERR_NOFILE;
    if (m->tx_busy_left > 0) return GL_ERR_QUEUE_NOTX;
    m->tx_busy_left = m->tx_duration; strcpy(m->tx_cur, n);
    if (m->tx_log_n < MOCK_TX_LOG) strcpy(m->tx_log[m->tx_log_n++], n);
    return GL_OK;
}
static bool h_txbusy(void *c) { return ((mock_t *)c)->tx_busy_left > 0; }
static void h_txabort(void *c) { mock_t *m = c; m->tx_busy_left = 0; m->tx_aborts++; }
static void h_uart(void *c, const uint8_t *d, size_t n)
{
    mock_t *m = c;
    if (m->uart_len + n <= sizeof m->uart) { memcpy(m->uart + m->uart_len, d, n); m->uart_len += n; }
}
void mock_init(mock_t *m)
{
    memset(m, 0, sizeof *m);
    m->now = 1800000000u; m->capacity = 16384; m->tx_ready_flag = true; m->tx_duration = 2;
    m->hal = (gl_hal_t){ m, h_time, h_count, h_list, h_exists, h_remove, h_wopen, h_write, h_wclose, h_txready, h_txstart, h_txbusy, h_txabort, h_uart };
}
void mock_add_file(mock_t *m, const char *name, uint32_t size)
{
    for (int i = 0; i < MOCK_FILES; i++) if (!m->files[i].used) {
        m->files[i].used = true; strcpy(m->files[i].name, name); m->files[i].size = size;
        for (uint32_t k = 0; k < size && k < MOCK_FILE_MAX; k++) m->files[i].data[k] = (uint8_t)k;
        return;
    }
}
void mock_step(mock_t *m) { if (m->tx_busy_left > 0) m->tx_busy_left--; }
