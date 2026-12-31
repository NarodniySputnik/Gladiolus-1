#include "gl_node.h"
#include "gl_crc.h"
#include "gl_sha256.h"
#include <string.h>

static uint16_t rd16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t rd32(const uint8_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }
static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static void wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

#define H (n->hal)
#define HC (n->hal->ctx)

void gl_node_init(gl_node_t *n)
{
    gl_queue_init(&n->queue);
    memset(&n->tx, 0, sizeof n->tx);
    memset(&n->up, 0, sizeof n->up);
    n->authed = false; n->session_until = 0;
    gl_hdlc_rx_init(&n->rx, n->rxbuf, sizeof n->rxbuf);
}

void gl_auth_mac(const uint8_t *key, size_t klen, uint32_t counter, uint8_t ssid, uint8_t out[8])
{
    uint8_t msg[11] = {'G', 'L', 'A', 'U', 'T', 'H'}, h[32];
    wr32(msg + 6, counter); msg[10] = ssid;
    gl_hmac_sha256(key, klen, msg, sizeof msg, h);
    memcpy(out, h, 8);
}

/* ---------- helpers ---------- */
static bool parse_name(const uint8_t *a, size_t al, char *out, size_t *used)
{
    if (al < 1) return false;
    size_t l = a[0];
    if (l == 0 || l > GL_NAME_MAX || al < 1 + l) return false;
    memcpy(out, a + 1, l); out[l] = 0;
    if (!gl_name_valid(out)) return false;
    *used = 1 + l;
    return true;
}
static bool is_current(const gl_node_t *n, const char *name)
{
    return n->tx.state == GL_TX_ACTIVE && n->tx.current[0] && strcmp(n->tx.current, name) == 0;
}
static void upload_abort(gl_node_t *n)
{
    if (n->up.active) { H->st_write_close(HC, false); n->up.active = false; }
}
static void tx_stop(gl_node_t *n)
{
    if (n->tx.state == GL_TX_ACTIVE) H->tx_abort(HC);
    n->tx.state = GL_TX_IDLE; n->tx.current[0] = 0;
}
/* Start the first startable image at or after idx (wrapping only when looping). */
static bool tx_start_from(gl_node_t *n, uint8_t idx)
{
    uint8_t cnt = n->queue.count;
    for (uint8_t k = 0; k < cnt; k++) {
        uint8_t i = idx + k;
        if (i >= cnt) { if (!n->tx.loop) break; i = (uint8_t)(i - cnt); }
        if (H->tx_start(HC, n->queue.names[i]) == GL_OK) {
            n->tx.cursor = i;
            strcpy(n->tx.current, n->queue.names[i]);
            n->tx.state = GL_TX_ACTIVE;
            return true;
        }
    }
    return false;
}

/* ---------- commands ---------- */
static gl_err_t cmd_auth(gl_node_t *n, const uint8_t *a, size_t al, uint32_t now)
{
    uint8_t mac[8], diff = 0;
    if (al != 12) return GL_ERR_ARG;
    uint32_t ctr = rd32(a);
    if (ctr <= n->auth_counter) return GL_ERR_NOAUTH;          /* replay */
    gl_auth_mac(n->key, n->key_len, ctr, n->my_ssid, mac);
    for (int i = 0; i < 8; i++) diff |= (uint8_t)(mac[i] ^ a[4 + i]);   /* constant time */
    if (diff) return GL_ERR_NOAUTH;
    n->auth_counter = ctr; n->authed = true; n->session_until = now + GL_SESSION_TIMEOUT_S;
    return GL_OK;
}
static gl_err_t cmd_file_list(gl_node_t *n, const uint8_t *a, size_t al, uint8_t *d, size_t dcap, size_t *dl)
{
    if (al != 2) return GL_ERR_ARG;
    if (n->up.active) return GL_ERR_SD_BUSY;
    uint16_t start = rd16(a), total = H->st_count(HC);
    uint8_t cnt = 0; size_t o = 3;
    if (dcap < 3) return GL_ERR_ARG;
    wr16(d, total);
    for (uint16_t i = start; i < total && cnt < 255; i++) {
        char name[32]; uint32_t size;
        if (H->st_list(HC, i, name, &size) != GL_OK) break;
        size_t l = strlen(name);
        if (o + 1 + l + 4 > dcap) break;
        d[o++] = (uint8_t)l; memcpy(d + o, name, l); o += l; wr32(d + o, size); o += 4; cnt++;
    }
    d[2] = cnt; *dl = o;
    return GL_OK;
}
static gl_err_t cmd_upload_begin(gl_node_t *n, const uint8_t *a, size_t al, uint32_t now)
{
    char name[GL_NAME_MAX + 1]; size_t used;
    if (al < 6 || !parse_name(a + 4, al - 4, name, &used) || 4 + used != al) return GL_ERR_ARG;
    uint32_t size = rd32(a);
    if (size == 0) return GL_ERR_ARG;
    if (size > GL_MAX_UPLOAD_BYTES) return GL_ERR_TOO_BIG;
    if (is_current(n, name)) return GL_ERR_LOCKED;
    upload_abort(n);
    gl_err_t e = H->st_write_open(HC, name, size);
    if (e != GL_OK) return e;
    n->up.active = true; strcpy(n->up.name, name);
    n->up.size = size; n->up.received = 0; n->up.crc = GL_CRC32_INIT; n->up.last = now;
    return GL_OK;
}
static gl_err_t cmd_upload_data(gl_node_t *n, const uint8_t *a, size_t al, uint32_t now, uint8_t *d, size_t *dl)
{
    if (!n->up.active) return GL_ERR_UPLOAD_CANCEL;
    if (al < 5) return GL_ERR_ARG;
    uint32_t off = rd32(a); size_t len = al - 4; const uint8_t *p = a + 4;
    if (off < n->up.received && off + len <= n->up.received) {           /* duplicate of an already stored chunk (lost ack) */
        wr32(d, n->up.received); *dl = 4; n->up.last = now; return GL_OK;
    }
    if (off != n->up.received) { upload_abort(n); return GL_ERR_UPLOAD_CANCEL; }
    if ((uint64_t)n->up.received + len > n->up.size) { upload_abort(n); return GL_ERR_TOO_BIG; }
    gl_err_t e = H->st_write(HC, p, (uint32_t)len);
    if (e != GL_OK) { upload_abort(n); return e; }
    n->up.crc = gl_crc32_update(n->up.crc, p, len);
    n->up.received += (uint32_t)len; n->up.last = now;
    wr32(d, n->up.received); *dl = 4;
    return GL_OK;
}
static gl_err_t cmd_upload_end(gl_node_t *n, const uint8_t *a, size_t al)
{
    if (!n->up.active) return GL_ERR_UPLOAD_CANCEL;
    if (al != 4) return GL_ERR_ARG;
    if (n->up.received != n->up.size || GL_CRC32_FINAL(n->up.crc) != rd32(a)) {
        upload_abort(n); return GL_ERR_UPLOAD_CANCEL;
    }
    n->up.active = false;
    return H->st_write_close(HC, true);
}
static gl_err_t cmd_file_delete(gl_node_t *n, const uint8_t *a, size_t al)
{
    char name[GL_NAME_MAX + 1]; size_t used;
    if (!parse_name(a, al, name, &used) || used != al) return GL_ERR_ARG;
    if (n->up.active) return GL_ERR_SD_BUSY;
    if (is_current(n, name)) return GL_ERR_LOCKED;
    if (!H->st_exists(HC, name)) return GL_ERR_NOFILE;
    gl_err_t e = H->st_remove(HC, name);
    if (e == GL_OK) gl_queue_remove(&n->queue, name, &n->tx.cursor);   /* keep the queue consistent */
    return e;
}
static gl_err_t cmd_q_add(gl_node_t *n, const uint8_t *a, size_t al, uint8_t *d, size_t *dl)
{
    char name[GL_NAME_MAX + 1]; size_t used; uint8_t pos;
    if (!parse_name(a, al, name, &used) || used != al) return GL_ERR_QUEUE_PUT;
    if (!H->st_exists(HC, name)) return GL_ERR_QUEUE_NOFILE;
    gl_err_t e = gl_queue_add(&n->queue, name, &pos);
    if (e != GL_OK) return e;
    d[0] = pos; *dl = 1;
    return GL_OK;
}
static gl_err_t cmd_q_list(gl_node_t *n, uint8_t *d, size_t dcap, size_t *dl)
{
    size_t o = 1; uint8_t cnt = 0;
    for (uint8_t i = 0; i < n->queue.count; i++) {
        size_t l = strlen(n->queue.names[i]);
        if (o + 2 + l > dcap) break;
        d[o++] = (uint8_t)(i + 1); d[o++] = (uint8_t)l; memcpy(d + o, n->queue.names[i], l); o += l; cnt++;
    }
    d[0] = cnt; *dl = o;       /* cnt == 0  =>  "queue is empty" */
    return GL_OK;
}
static gl_err_t cmd_q_clear(gl_node_t *n)
{
    if (!n->queue.exists || n->queue.count == 0) return GL_ERR_QUEUE_EMPTY;
    if (n->tx.state == GL_TX_ACTIVE) return GL_ERR_PURGE;
    n->tx.state = GL_TX_IDLE;                 /* cancels an armed schedule */
    gl_queue_clear(&n->queue);
    return GL_OK;
}
static gl_err_t cmd_tx_now(gl_node_t *n)
{
    if (!n->queue.exists) return GL_ERR_QUEUE_NONE;
    if (n->queue.count == 0) return GL_ERR_QUEUE_EMPTY;
    if (n->tx.state == GL_TX_ACTIVE || !H->tx_ready(HC)) return GL_ERR_QUEUE_NOTX;
    n->tx.loop = false; n->tx.start = n->tx.end = 0;
    return tx_start_from(n, 0) ? GL_OK : (n->tx.state = GL_TX_IDLE, GL_ERR_QUEUE_NOTX);
}
static gl_err_t cmd_tx_schedule(gl_node_t *n, const uint8_t *a, size_t al, uint32_t now)
{
    if (al != 8) return GL_ERR_DATE_FORMAT;
    uint32_t s = rd32(a), e = rd32(a + 4);
    if (s == 0 || e == 0) return GL_ERR_DATE_FORMAT;
    if (!n->queue.exists) return GL_ERR_QUEUE_NONE;
    if (n->queue.count == 0) return GL_ERR_QUEUE_EMPTY;
    if (e <= s) return GL_ERR_END_BEFORE_START;
    if (s < now) return GL_ERR_DATE_PAST;
    if (s - now > GL_SCHED_MAX_AHEAD_S) return GL_ERR_DATE_FAR;
    if (e - s > GL_TX_MAX_DURATION_S) return GL_ERR_TOO_LONG;
    if (n->tx.state == GL_TX_ACTIVE) return GL_ERR_QUEUE_NOTX;
    n->tx.state = GL_TX_ARMED; n->tx.loop = true; n->tx.start = s; n->tx.end = e;
    return GL_OK;
}
static gl_err_t cmd_tx_status(gl_node_t *n, uint8_t *d, size_t *dl)
{
    d[0] = (uint8_t)n->tx.state; d[1] = n->tx.loop;
    d[2] = n->tx.state == GL_TX_ACTIVE ? (uint8_t)(n->tx.cursor + 1) : 0;
    wr32(d + 3, n->tx.start); wr32(d + 7, n->tx.end); d[11] = n->queue.count;
    *dl = 12;
    return GL_OK;
}

/* ---------- dispatcher ---------- */
size_t gl_node_handle_request(gl_node_t *n, const uint8_t *req, size_t len, uint8_t *resp, size_t cap)
{
    if (len < 2 || cap < 3) return 0;
    uint8_t cmd = req[0], seq = req[1];
    const uint8_t *a = req + 2; size_t al = len - 2;
    uint8_t *d = resp + 3; size_t dcap = cap - 3, dl = 0;
    uint32_t now = H->unix_time(HC);
    gl_err_t e;

    if (cmd == GL_CMD_PING) e = GL_OK;
    else if (cmd == GL_CMD_AUTH) e = cmd_auth(n, a, al, now);
    else if (!n->authed || now >= n->session_until) { n->authed = false; e = GL_ERR_NOAUTH; }
    else {
        n->session_until = now + GL_SESSION_TIMEOUT_S;
        switch (cmd) {
        case GL_CMD_FILE_LIST:    e = cmd_file_list(n, a, al, d, dcap, &dl); break;
        case GL_CMD_UPLOAD_BEGIN: e = cmd_upload_begin(n, a, al, now); break;
        case GL_CMD_UPLOAD_DATA:  e = dcap >= 4 ? cmd_upload_data(n, a, al, now, d, &dl) : GL_ERR_ARG; break;
        case GL_CMD_UPLOAD_END:   e = cmd_upload_end(n, a, al); break;
        case GL_CMD_UPLOAD_ABORT: upload_abort(n); e = GL_OK; break;
        case GL_CMD_FILE_DELETE:  e = cmd_file_delete(n, a, al); break;
        case GL_CMD_Q_ADD:        e = dcap >= 1 ? cmd_q_add(n, a, al, d, &dl) : GL_ERR_ARG; break;
        case GL_CMD_Q_LIST:       e = cmd_q_list(n, d, dcap, &dl); break;
        case GL_CMD_Q_CLEAR:      e = cmd_q_clear(n); break;
        case GL_CMD_TX_NOW:       e = cmd_tx_now(n); break;
        case GL_CMD_TX_SCHEDULE:  e = cmd_tx_schedule(n, a, al, now); break;
        case GL_CMD_TX_STOP:      tx_stop(n); e = GL_OK; break;
        case GL_CMD_TX_STATUS:    e = dcap >= 12 ? cmd_tx_status(n, d, &dl) : GL_ERR_ARG; break;
        default:                  e = GL_ERR_UNKNOWN_CMD; break;
        }
    }
    if (e != GL_OK) dl = 0;
    resp[0] = (uint8_t)(cmd | 0x80u); resp[1] = seq; resp[2] = (uint8_t)e;
    return 3 + dl;
}

/* ---------- link layer ---------- */
static void send_frame(gl_node_t *n, const gl_ax25_addr_t *dst, uint8_t src_ssid, const uint8_t *info, size_t il)
{
    uint8_t raw[GL_MAX_FRAME], enc[2 * GL_MAX_FRAME + 2];
    gl_ax25_frame_t f;
    memset(&f, 0, sizeof f);
    f.dst = *dst;
    strcpy(f.src.call, n->sat_call); f.src.ssid = src_ssid;
    f.control = GL_AX25_UI; f.pid = GL_AX25_PID; f.info = info; f.info_len = il;
    size_t rl = gl_ax25_build(&f, raw, sizeof raw);
    if (!rl) return;
    size_t el = gl_hdlc_encode(raw, rl, enc, sizeof enc);
    if (el) H->uart_write(HC, enc, el);
}
void gl_node_rx_byte(gl_node_t *n, uint8_t b)
{
    int fl = gl_hdlc_rx_feed(&n->rx, b);
    if (fl <= 0) return;
    gl_ax25_frame_t f;
    if (gl_ax25_parse(n->rx.buf, (size_t)fl, &f) != 0) return;
    if (f.control != GL_AX25_UI || f.pid != GL_AX25_PID) return;
    if (strcmp(f.dst.call, n->sat_call) != 0) return;
    bool bcast = f.dst.ssid == GL_SS_BROADCAST;
    if (!bcast && f.dst.ssid != n->my_ssid) return;
    if (f.info_len < 2 || f.info_len > GL_MAX_INFO) return;
    uint8_t resp[GL_MAX_INFO];
    size_t rl = gl_node_handle_request(n, f.info, f.info_len, resp, sizeof resp);
    if (rl && !bcast) send_frame(n, &f.src, n->my_ssid, resp, rl);   /* never reply to broadcasts (bus collisions) */
}

/* ---------- scheduler ---------- */
void gl_node_tick(gl_node_t *n)
{
    uint32_t now = H->unix_time(HC);
    if (n->up.active && now - n->up.last > GL_UPLOAD_TIMEOUT_S) upload_abort(n);

    if (n->tx.state == GL_TX_ARMED) {
        if (now >= n->tx.end || n->queue.count == 0) n->tx.state = GL_TX_IDLE;          /* window missed / queue gone */
        else if (now >= n->tx.start && H->tx_ready(HC) && !tx_start_from(n, 0)) n->tx.state = GL_TX_ARMED;
    } else if (n->tx.state == GL_TX_ACTIVE) {
        if (n->tx.loop && now >= n->tx.end) { tx_stop(n); return; }
        if (!H->tx_busy(HC)) {                                  /* current image finished */
            uint8_t next = (uint8_t)(n->tx.cursor + 1);
            if (n->queue.count == 0 || (next >= n->queue.count && !n->tx.loop)) { tx_stop(n); return; }
            if (next >= n->queue.count) next = 0;
            if (!tx_start_from(n, next)) tx_stop(n);
        }
    }
}
