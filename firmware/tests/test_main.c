#include "mock_hal.h"
#include "../common/gl_crc.h"
#include "../common/gl_sha256.h"
#include <stdio.h>
#include <string.h>

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_EQ(a, b) do { long _a = (long)(a), _b = (long)(b); g_checks++; if (_a != _b) { g_fail++; printf("  FAIL %s:%d: %s == %ld, expected %ld\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

/* ---- fixtures ---- */
static mock_t M; static gl_node_t N; static uint8_t R[GL_MAX_INFO]; static size_t RL; static uint8_t SEQ;

static void setup(void)
{
    mock_init(&M); memset(&N, 0, sizeof N);
    N.hal = &M.hal; N.key = MOCK_KEY; N.key_len = sizeof MOCK_KEY;
    strcpy(N.sat_call, "GLAD1"); N.my_ssid = GL_SS_OBC2; strcpy(N.gnd_call, "GND1");
    gl_node_init(&N); SEQ = 0;
}
static void w32(uint8_t *p, uint32_t v) { p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }
static int call(uint8_t cmd, const uint8_t *args, size_t al)
{
    uint8_t req[GL_MAX_INFO]; req[0] = cmd; req[1] = ++SEQ;
    if (al) memcpy(req + 2, args, al);
    RL = gl_node_handle_request(&N, req, 2 + al, R, sizeof R);
    CHECK(RL >= 3); CHECK(R[0] == (uint8_t)(cmd | 0x80)); CHECK(R[1] == SEQ);
    return R[2];
}
static size_t name_arg(uint8_t *o, const char *nm) { size_t l = strlen(nm); o[0] = (uint8_t)l; memcpy(o + 1, nm, l); return 1 + l; }
static int by_name(uint8_t cmd, const char *nm) { uint8_t a[40]; return call(cmd, a, name_arg(a, nm)); }
static int auth(uint32_t ctr)
{
    uint8_t a[12]; w32(a, ctr); gl_auth_mac(MOCK_KEY, sizeof MOCK_KEY, ctr, N.my_ssid, a + 4);
    return call(GL_CMD_AUTH, a, 12);
}
static void login(void) { setup(); CHECK_EQ(auth(1), GL_OK); }
static int sched(uint32_t s, uint32_t e) { uint8_t a[8]; w32(a, s); w32(a + 4, e); return call(GL_CMD_TX_SCHEDULE, a, 8); }
static void tick(int k) { while (k--) { M.now++; mock_step(&M); gl_node_tick(&N); } }
static int upload(const char *nm, const uint8_t *d, uint32_t size, uint32_t crc, size_t chunk)
{
    uint8_t a[GL_MAX_INFO]; w32(a, size); size_t l = name_arg(a + 4, nm);
    int e = call(GL_CMD_UPLOAD_BEGIN, a, 4 + l); if (e) return e;
    for (uint32_t off = 0; off < size; off += chunk) {
        size_t c = size - off < chunk ? size - off : chunk;
        w32(a, off); memcpy(a + 4, d + off, c);
        e = call(GL_CMD_UPLOAD_DATA, a, 4 + c); if (e) return e;
    }
    w32(a, crc); return call(GL_CMD_UPLOAD_END, a, 4);
}

/* ---- tests ---- */
static void test_crc_sha(void)
{
    printf("crc / sha256 / hmac\n");
    CHECK_EQ(gl_crc16((const uint8_t *)"123456789", 9), 0x906E);
    uint32_t s = gl_crc32_update(GL_CRC32_INIT, (const uint8_t *)"123456789", 9);
    CHECK(GL_CRC32_FINAL(s) == 0xCBF43926u);
    uint8_t h[32]; gl_sha256_t c; gl_sha256_init(&c); gl_sha256_update(&c, (const uint8_t *)"abc", 3); gl_sha256_final(&c, h);
    CHECK(h[0] == 0xba && h[1] == 0x78 && h[2] == 0x16 && h[31] == 0xad);
    uint8_t key[20]; memset(key, 0x0b, 20);
    gl_hmac_sha256(key, 20, (const uint8_t *)"Hi There", 8, h);       /* RFC 4231 test case 1 */
    static const uint8_t exp[8] = {0xb0, 0x34, 0x4c, 0x61, 0xd8, 0xdb, 0x38, 0x53};
    CHECK(memcmp(h, exp, 8) == 0 && h[31] == 0xf7);
    uint8_t big[100]; memset(big, 0xaa, 100);                         /* key longer than block */
    gl_hmac_sha256(big, 100, (const uint8_t *)"x", 1, h);            /* just must not crash */
}
static void test_hdlc(void)
{
    printf("hdlc\n");
    uint8_t in[] = {1, 0x7E, 2, 0x7D, 3}, enc[32], buf[16]; gl_hdlc_rx_t rx;
    size_t el = gl_hdlc_encode(in, 5, enc, sizeof enc);
    CHECK_EQ(el, 9); CHECK(enc[0] == 0x7E && enc[el - 1] == 0x7E);
    CHECK_EQ(gl_hdlc_encode(in, 5, enc, 8), 0);
    gl_hdlc_rx_init(&rx, buf, sizeof buf);
    gl_hdlc_rx_init(&rx, buf, sizeof buf); int got = 0;
    for (size_t i = 0; i < el; i++) { int x = gl_hdlc_rx_feed(&rx, enc[i]); if (x) got = x; }
    CHECK_EQ(got, 5); CHECK(memcmp(buf, in, 5) == 0);
    /* back-to-back frames sharing a flag, garbage before first flag */
    gl_hdlc_rx_init(&rx, buf, sizeof buf); int cnt = 0;
    uint8_t two[] = {0x55, 0x7E, 'a', 'b', 0x7E, 'c', 0x7E, 0x7E, 0x7E};
    for (size_t i = 0; i < sizeof two; i++) if (gl_hdlc_rx_feed(&rx, two[i])) cnt++;
    CHECK_EQ(cnt, 2);   /* "ab" and "c" ("\x55" before first flag is dropped as an unterminated frame) */
    /* abort sequence 7D 7E discards */
    gl_hdlc_rx_init(&rx, buf, sizeof buf); cnt = 0;
    uint8_t ab[] = {0x7E, 'x', 0x7D, 0x7E, 'y', 0x7E};      /* "x" aborted; the abort flag opens frame "y" */
    for (size_t i = 0; i < sizeof ab; i++) if (gl_hdlc_rx_feed(&rx, ab[i])) { cnt++; CHECK(rx.len == 1 && buf[0] == 'y'); }
    CHECK_EQ(cnt, 1);
    /* overflow dropped, then recovery */
    uint8_t small[4]; gl_hdlc_rx_init(&rx, small, sizeof small); cnt = 0;
    uint8_t ov[] = {0x7E, 1, 2, 3, 4, 5, 0x7E, 9, 0x7E};
    for (size_t i = 0; i < sizeof ov; i++) if (gl_hdlc_rx_feed(&rx, ov[i])) cnt++;
    CHECK_EQ(cnt, 1);
}
static void test_ax25(void)
{
    printf("ax25\n");
    uint8_t info[] = {1, 2, 3}, raw[64]; gl_ax25_frame_t f, g; memset(&f, 0, sizeof f);
    strcpy(f.dst.call, "GLAD1"); f.dst.ssid = 3; strcpy(f.src.call, "R4UAB"); f.src.ssid = 0;
    f.control = GL_AX25_UI; f.pid = GL_AX25_PID; f.info = info; f.info_len = 3;
    size_t n = gl_ax25_build(&f, raw, sizeof raw);
    CHECK_EQ(n, 21); CHECK_EQ(raw[0], 'G' << 1); CHECK_EQ(raw[5], ' ' << 1);
    CHECK_EQ(raw[6], 0x60 | (3 << 1)); CHECK_EQ(raw[13] & 1, 1);
    CHECK_EQ(gl_ax25_parse(raw, n, &g), 0);
    CHECK(!strcmp(g.dst.call, "GLAD1") && g.dst.ssid == 3 && !strcmp(g.src.call, "R4UAB") && g.info_len == 3 && !memcmp(g.info, info, 3));
    raw[16] ^= 1; CHECK_EQ(gl_ax25_parse(raw, n, &g), -2); raw[16] ^= 1;
    CHECK_EQ(gl_ax25_parse(raw, 10, &g), -1);
    strcpy(f.dst.call, "gl ad"); CHECK_EQ(gl_ax25_build(&f, raw, sizeof raw), 0);      /* invalid callsign */
    strcpy(f.dst.call, "ABCDEF"); CHECK(gl_ax25_build(&f, raw, sizeof raw) > 0);        /* 6 chars is the maximum */
    strcpy(f.dst.call, "GLAD1"); CHECK_EQ(gl_ax25_build(&f, raw, 10), 0);
}
static void test_queue(void)
{
    printf("queue\n");
    gl_queue_t q; uint8_t pos, cur = 1;   /* cursor on "b" */ gl_queue_init(&q);
    CHECK(!q.exists);
    CHECK_EQ(gl_queue_add(&q, "a.bmp", &pos), GL_OK); CHECK_EQ(pos, 1); CHECK(q.exists);
    CHECK_EQ(gl_queue_add(&q, "b/../c", &pos), GL_ERR_QUEUE_PUT);
    CHECK_EQ(gl_queue_add(&q, ".hidden", &pos), GL_ERR_QUEUE_PUT);
    CHECK_EQ(gl_queue_add(&q, "b.bmp", &pos), GL_OK); gl_queue_add(&q, "a.bmp", &pos); CHECK_EQ(pos, 3);
    CHECK_EQ(gl_queue_remove(&q, "a.bmp", &cur), 2); CHECK_EQ(q.count, 1); CHECK_EQ(cur, 0);
    for (int i = 0; i < 20; i++) gl_queue_add(&q, "z.bmp", NULL);
    CHECK_EQ(q.count, GL_Q_MAX); CHECK_EQ(gl_queue_add(&q, "z.bmp", &pos), GL_ERR_QUEUE_FULL);
}
static void test_auth(void)
{
    printf("auth\n");
    setup();
    CHECK_EQ(call(GL_CMD_PING, NULL, 0), GL_OK);                       /* ping needs no auth */
    CHECK_EQ(call(GL_CMD_FILE_LIST, (const uint8_t *)"\0\0", 2), GL_ERR_NOAUTH);
    uint8_t a[12]; w32(a, 5); memset(a + 4, 0, 8);
    CHECK_EQ(call(GL_CMD_AUTH, a, 12), GL_ERR_NOAUTH);                 /* wrong MAC */
    CHECK_EQ(call(GL_CMD_AUTH, a, 5), GL_ERR_ARG);
    CHECK_EQ(auth(5), GL_OK);
    CHECK_EQ(call(GL_CMD_Q_LIST, NULL, 0), GL_OK);
    CHECK_EQ(auth(5), GL_ERR_NOAUTH);                                  /* replay */
    CHECK_EQ(auth(4), GL_ERR_NOAUTH);
    CHECK_EQ(auth(6), GL_OK);
    M.now += GL_SESSION_TIMEOUT_S + 1;                                  /* session expires */
    CHECK_EQ(call(GL_CMD_Q_LIST, NULL, 0), GL_ERR_NOAUTH);
    CHECK_EQ(auth(7), GL_OK); CHECK_EQ(call(GL_CMD_Q_LIST, NULL, 0), GL_OK);
    CHECK_EQ(call(0x7F, NULL, 0), GL_ERR_UNKNOWN_CMD);
}
static void test_files(void)
{
    printf("files / upload / delete\n");
    login();
    mock_add_file(&M, "one.bmp", 100); mock_add_file(&M, "two.bmp", 200);
    uint8_t a[2] = {0, 0};
    CHECK_EQ(call(GL_CMD_FILE_LIST, a, 2), GL_OK);
    CHECK_EQ(R[3] << 8 | R[4], 2); CHECK_EQ(R[5], 2); CHECK_EQ(R[6], 7); CHECK(!memcmp(R + 7, "one.bmp", 7));
    a[1] = 1; CHECK_EQ(call(GL_CMD_FILE_LIST, a, 2), GL_OK); CHECK_EQ(R[5], 1);
    CHECK_EQ(call(GL_CMD_FILE_LIST, a, 1), GL_ERR_ARG);

    uint8_t data[300]; for (int i = 0; i < 300; i++) data[i] = (uint8_t)(i * 7);
    uint32_t crc = GL_CRC32_FINAL(gl_crc32_update(GL_CRC32_INIT, data, 300));
    CHECK_EQ(upload("new.bmp", data, 300, crc, 100), GL_OK);
    CHECK(M.files[2].used && M.files[2].size == 300 && !memcmp(M.files[2].data, data, 300));
    CHECK_EQ(upload("new.bmp", data, 300, crc ^ 1, 100), GL_ERR_UPLOAD_CANCEL);      /* bad CRC: old file intact */
    CHECK(!M.wr_open && M.files[2].size == 300);

    uint8_t b[GL_MAX_INFO]; w32(b, GL_MAX_UPLOAD_BYTES + 1); size_t l = name_arg(b + 4, "huge.bmp");
    CHECK_EQ(call(GL_CMD_UPLOAD_BEGIN, b, 4 + l), GL_ERR_TOO_BIG);                  /* Err17 */
    w32(b, 10000); l = name_arg(b + 4, "x.bmp");
    CHECK_EQ(call(GL_CMD_UPLOAD_BEGIN, b, 4 + l), GL_ERR_NOSPACE);                  /* Err13: > MOCK_FILE_MAX */
    M.capacity = 700; w32(b, 500);
    CHECK_EQ(call(GL_CMD_UPLOAD_BEGIN, b, 4 + l), GL_ERR_NOSPACE);                  /* only 200 left */
    M.capacity = 16384;
    w32(b, 0); CHECK_EQ(call(GL_CMD_UPLOAD_BEGIN, b, 4 + l), GL_ERR_ARG);
    w32(b, 10); l = name_arg(b + 4, "bad/name"); CHECK_EQ(call(GL_CMD_UPLOAD_BEGIN, b, 4 + l), GL_ERR_ARG);

    /* out-of-order chunk cancels; chunk beyond declared size -> Err17; duplicate chunk tolerated */
    w32(b, 50); l = name_arg(b + 4, "p.bmp"); CHECK_EQ(call(GL_CMD_UPLOAD_BEGIN, b, 4 + l), GL_OK);
    w32(b, 0); memset(b + 4, 1, 20); CHECK_EQ(call(GL_CMD_UPLOAD_DATA, b, 24), GL_OK);
    CHECK_EQ(call(GL_CMD_UPLOAD_DATA, b, 24), GL_OK); CHECK_EQ(R[3] << 24 | R[4] << 16 | R[5] << 8 | R[6], 20);
    w32(b, 40); CHECK_EQ(call(GL_CMD_UPLOAD_DATA, b, 24), GL_ERR_UPLOAD_CANCEL); CHECK(!M.wr_open);
    CHECK_EQ(call(GL_CMD_UPLOAD_DATA, b, 24), GL_ERR_UPLOAD_CANCEL);                 /* no upload in progress */
    w32(b, 20); l = name_arg(b + 4, "q.bmp"); call(GL_CMD_UPLOAD_BEGIN, b, 4 + l);
    w32(b, 0); CHECK_EQ(call(GL_CMD_UPLOAD_DATA, b, 4 + 30), GL_ERR_TOO_BIG); CHECK(!M.wr_open);
    /* SD busy while uploading; abort command; timeout */
    w32(b, 20); call(GL_CMD_UPLOAD_BEGIN, b, 4 + l);
    CHECK_EQ(call(GL_CMD_FILE_LIST, a, 2), GL_ERR_SD_BUSY); CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "one.bmp"), GL_ERR_SD_BUSY);
    CHECK_EQ(call(GL_CMD_UPLOAD_ABORT, NULL, 0), GL_OK); CHECK(!M.wr_open);
    call(GL_CMD_UPLOAD_BEGIN, b, 4 + l); M.now += GL_UPLOAD_TIMEOUT_S + 1; gl_node_tick(&N); CHECK(!M.wr_open);

    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "one.bmp"), GL_OK);
    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "one.bmp"), GL_ERR_NOFILE);                 /* Err1 */
    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "../etc"), GL_ERR_ARG);
}
static void test_queue_cmds(void)
{
    printf("queue commands\n");
    login();
    mock_add_file(&M, "a.bmp", 10); mock_add_file(&M, "b.bmp", 10);
    CHECK_EQ(call(GL_CMD_Q_LIST, NULL, 0), GL_OK); CHECK_EQ(R[3], 0);                /* "queue is empty" */
    CHECK_EQ(call(GL_CMD_Q_CLEAR, NULL, 0), GL_ERR_QUEUE_EMPTY);
    CHECK_EQ(by_name(GL_CMD_Q_ADD, "missing.bmp"), GL_ERR_QUEUE_NOFILE);              /* Err11 */
    CHECK_EQ(by_name(GL_CMD_Q_ADD, "a b"), GL_ERR_QUEUE_PUT);                         /* Err4  */
    CHECK_EQ(by_name(GL_CMD_Q_ADD, "a.bmp"), GL_OK); CHECK_EQ(R[3], 1);
    CHECK_EQ(by_name(GL_CMD_Q_ADD, "b.bmp"), GL_OK); CHECK_EQ(R[3], 2);
    CHECK_EQ(call(GL_CMD_Q_LIST, NULL, 0), GL_OK); CHECK_EQ(R[3], 2); CHECK_EQ(R[4], 1); CHECK_EQ(R[5], 5); CHECK_EQ(R[11], 2);
    for (int i = 0; i < 14; i++) by_name(GL_CMD_Q_ADD, "a.bmp");
    CHECK_EQ(by_name(GL_CMD_Q_ADD, "a.bmp"), GL_ERR_QUEUE_FULL);                      /* Err3 */
    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "b.bmp"), GL_OK);                            /* deleted file leaves the queue */
    CHECK_EQ(call(GL_CMD_Q_LIST, NULL, 0), GL_OK); CHECK_EQ(R[3], 15);
    CHECK_EQ(call(GL_CMD_Q_CLEAR, NULL, 0), GL_OK);
    CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_ERR_QUEUE_NONE);                        /* Err5: queue purged */
}
static void test_tx(void)
{
    printf("transmission\n");
    login();
    CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_ERR_QUEUE_NONE);
    mock_add_file(&M, "a.bmp", 10); mock_add_file(&M, "b.bmp", 10); mock_add_file(&M, "c.bmp", 10);
    by_name(GL_CMD_Q_ADD, "a.bmp"); by_name(GL_CMD_Q_ADD, "b.bmp");
    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "a.bmp"), GL_OK); CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "b.bmp"), GL_OK);
    CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_ERR_QUEUE_EMPTY);                       /* Err7: exists but emptied */
    mock_add_file(&M, "a.bmp", 10); mock_add_file(&M, "b.bmp", 10);
    by_name(GL_CMD_Q_ADD, "a.bmp"); by_name(GL_CMD_Q_ADD, "b.bmp"); by_name(GL_CMD_Q_ADD, "c.bmp");

    M.tx_ready_flag = false; CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_ERR_QUEUE_NOTX); M.tx_ready_flag = true;   /* Err6 */
    CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_OK);
    CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_ERR_QUEUE_NOTX);                         /* already transmitting */
    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "a.bmp"), GL_ERR_LOCKED);                     /* Err2 */
    CHECK_EQ(call(GL_CMD_Q_CLEAR, NULL, 0), GL_ERR_PURGE);                             /* Err18 */
    CHECK_EQ(call(GL_CMD_TX_STATUS, NULL, 0), GL_OK); CHECK_EQ(R[3], GL_TX_ACTIVE); CHECK_EQ(R[5], 1); CHECK_EQ(R[14], 3);
    tick(2); tick(2); tick(2);                                                          /* a, b, c, then done (once through) */
    CHECK_EQ(M.tx_log_n, 3); CHECK(!strcmp(M.tx_log[0], "a.bmp") && !strcmp(M.tx_log[2], "c.bmp"));
    CHECK_EQ(N.tx.state, GL_TX_IDLE);
    CHECK_EQ(by_name(GL_CMD_FILE_DELETE, "a.bmp"), GL_OK);

    /* scheduled broadcast: every error of scenario 6 */
    uint32_t now = M.now; M.tx_log_n = 0;
    CHECK_EQ(call(GL_CMD_TX_SCHEDULE, (const uint8_t *)"\1\2\3", 3), GL_ERR_DATE_FORMAT);        /* Err10 */
    CHECK_EQ(sched(0, 5), GL_ERR_DATE_FORMAT);
    CHECK_EQ(sched(now + 100, now + 50), GL_ERR_END_BEFORE_START);                    /* Err15 */
    CHECK_EQ(sched(now - 10, now + 50), GL_ERR_DATE_PAST);                            /* Err8  */
    CHECK_EQ(sched(now + GL_SCHED_MAX_AHEAD_S + 1, now + GL_SCHED_MAX_AHEAD_S + 100), GL_ERR_DATE_FAR);   /* Err9 */
    CHECK_EQ(sched(now + 10, now + 10 + GL_TX_MAX_DURATION_S + 1), GL_ERR_TOO_LONG);  /* Err16 */
    CHECK_EQ(sched(now + GL_SCHED_MAX_AHEAD_S, now + GL_SCHED_MAX_AHEAD_S + 10), GL_OK);   /* boundary accepted */
    CHECK_EQ(sched(now + 10, now + 20), GL_OK);                                        /* re-arm replaces */
    CHECK_EQ(call(GL_CMD_TX_STATUS, NULL, 0), GL_OK); CHECK_EQ(R[3], GL_TX_ARMED);
    tick(9); CHECK_EQ(N.tx.state, GL_TX_ARMED); CHECK_EQ(M.tx_log_n, 0);
    tick(1); CHECK_EQ(N.tx.state, GL_TX_ACTIVE); CHECK_EQ(M.tx_log_n, 1);              /* starts at t0+10 */
    tick(8);                                                                            /* t0+18: window still open, loops a,b,c,a... */
    CHECK(M.tx_log_n >= 4);                                                             /* a.bmp was deleted: queue is b,c,b,c.. */
    CHECK(!strcmp(M.tx_log[0], "b.bmp") && !strcmp(M.tx_log[1], "c.bmp") && !strcmp(M.tx_log[2], "b.bmp") && !strcmp(M.tx_log[3], "c.bmp"));
    tick(3);                                                                            /* past end */
    CHECK_EQ(N.tx.state, GL_TX_IDLE); CHECK(M.tx_aborts >= 1);

    /* stop, and purge cancels an armed schedule */
    now = M.now; CHECK_EQ(sched(now + 5, now + 50), GL_OK);
    CHECK_EQ(call(GL_CMD_Q_CLEAR, NULL, 0), GL_OK); CHECK_EQ(N.tx.state, GL_TX_IDLE);
    by_name(GL_CMD_Q_ADD, "b.bmp"); CHECK_EQ(call(GL_CMD_TX_NOW, NULL, 0), GL_OK);
    CHECK_EQ(call(GL_CMD_TX_STOP, NULL, 0), GL_OK); CHECK_EQ(N.tx.state, GL_TX_IDLE);
    CHECK_EQ(call(GL_CMD_Q_CLEAR, NULL, 0), GL_OK);
}
static void test_link(void)
{
    printf("link layer (HDLC + AX.25 end to end)\n");
    login(); M.uart_len = 0;
    uint8_t info[2] = {GL_CMD_PING, 9}, raw[64], enc[160]; gl_ax25_frame_t f; memset(&f, 0, sizeof f);
    strcpy(f.dst.call, "GLAD1"); f.dst.ssid = GL_SS_OBC2; strcpy(f.src.call, "GND1");
    f.control = GL_AX25_UI; f.pid = GL_AX25_PID; f.info = info; f.info_len = 2;
    size_t rl = gl_ax25_build(&f, raw, sizeof raw), el = gl_hdlc_encode(raw, rl, enc, sizeof enc);
    for (size_t i = 0; i < el; i++) gl_node_rx_byte(&N, enc[i]);
    CHECK(M.uart_len > 0);
    gl_hdlc_rx_t rx; uint8_t b[GL_MAX_FRAME]; gl_hdlc_rx_init(&rx, b, sizeof b); int got = 0;
    for (size_t i = 0; i < M.uart_len; i++) { int x = gl_hdlc_rx_feed(&rx, M.uart[i]); if (x) got = x; }
    gl_ax25_frame_t g; CHECK_EQ(gl_ax25_parse(b, (size_t)got, &g), 0);
    CHECK(!strcmp(g.dst.call, "GND1") && !strcmp(g.src.call, "GLAD1") && g.src.ssid == GL_SS_OBC2);
    CHECK(g.info_len == 3 && g.info[0] == (GL_CMD_PING | 0x80) && g.info[1] == 9 && g.info[2] == 0);

    M.uart_len = 0;                                         /* other subsystem: ignored */
    f.dst.ssid = GL_SS_OBC1; rl = gl_ax25_build(&f, raw, sizeof raw); el = gl_hdlc_encode(raw, rl, enc, sizeof enc);
    for (size_t i = 0; i < el; i++) gl_node_rx_byte(&N, enc[i]);
    CHECK_EQ(M.uart_len, 0);
    f.dst.ssid = GL_SS_BROADCAST; rl = gl_ax25_build(&f, raw, sizeof raw); el = gl_hdlc_encode(raw, rl, enc, sizeof enc);   /* broadcast: executed, no reply */
    for (size_t i = 0; i < el; i++) gl_node_rx_byte(&N, enc[i]);
    CHECK_EQ(M.uart_len, 0);
    f.dst.ssid = GL_SS_OBC2; rl = gl_ax25_build(&f, raw, sizeof raw); raw[17] ^= 0xFF;   /* corrupted FCS: ignored */
    el = gl_hdlc_encode(raw, rl, enc, sizeof enc); for (size_t i = 0; i < el; i++) gl_node_rx_byte(&N, enc[i]);
    CHECK_EQ(M.uart_len, 0);
}

int main(void)
{
    test_crc_sha(); test_hdlc(); test_ax25(); test_queue(); test_auth(); test_files(); test_queue_cmds(); test_tx(); test_link();
    printf("\n%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
