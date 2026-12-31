#ifndef GL_NODE_H
#define GL_NODE_H
#include "gl_cfg.h"
#include "gl_errors.h"
#include "gl_hal.h"
#include "gl_queue.h"
#include "gl_hdlc.h"
#include "gl_ax25.h"

/* ---- Command set (request info field = [cmd][seq][args...],
 *      response = [cmd|0x80][seq][err][data...]; all integers big-endian) ---- */
enum gl_cmd {
    GL_CMD_PING         = 0x01,  /* -                                  -> -                         */
    GL_CMD_AUTH         = 0x02,  /* counter u32, mac[8]                -> -                         */
    GL_CMD_FILE_LIST    = 0x10,  /* start u16                          -> total u16, n u8, n*{len u8,name,size u32} */
    GL_CMD_UPLOAD_BEGIN = 0x11,  /* size u32, len u8, name             -> -                         */
    GL_CMD_UPLOAD_DATA  = 0x12,  /* offset u32, data (<=194 B)         -> received u32              */
    GL_CMD_UPLOAD_END   = 0x13,  /* crc32 u32 (of whole file)          -> -                         */
    GL_CMD_UPLOAD_ABORT = 0x14,  /* -                                  -> -                         */
    GL_CMD_FILE_DELETE  = 0x15,  /* len u8, name                       -> -                         */
    GL_CMD_Q_ADD        = 0x20,  /* len u8, name                       -> pos u8                    */
    GL_CMD_Q_LIST       = 0x21,  /* -                                  -> n u8, n*{pos u8,len u8,name} */
    GL_CMD_Q_CLEAR      = 0x22,  /* -                                  -> -                         */
    GL_CMD_TX_NOW       = 0x30,  /* -                                  -> -                         */
    GL_CMD_TX_SCHEDULE  = 0x31,  /* start u32, end u32 (unix)          -> -                         */
    GL_CMD_TX_STOP      = 0x32,  /* -                                  -> -                         */
    GL_CMD_TX_STATUS    = 0x33   /* -                                  -> state u8, loop u8, cur u8, start u32, end u32, qcount u8 */
};

typedef enum { GL_TX_IDLE = 0, GL_TX_ARMED = 1, GL_TX_ACTIVE = 2 } gl_tx_state_t;

typedef struct {
    const gl_hal_t *hal;
    /* configuration (fill before gl_node_init) */
    const uint8_t *key; size_t key_len;        /* shared secret for command authentication */
    char     sat_call[7];                      /* e.g. "GLAD1" (placeholder, set real one) */
    uint8_t  my_ssid;                          /* subsystem id, enum gl_subsys             */
    char     gnd_call[7];
    uint32_t auth_counter;                     /* last accepted AUTH counter; PERSIST IT in FRAM/flash */

    /* ---- internal state ---- */
    gl_queue_t queue;
    struct { gl_tx_state_t state; bool loop; uint8_t cursor; uint32_t start, end; char current[GL_NAME_MAX + 1]; } tx;
    struct { bool active; char name[GL_NAME_MAX + 1]; uint32_t size, received, crc, last; } up;
    bool authed; uint32_t session_until;
    gl_hdlc_rx_t rx; uint8_t rxbuf[GL_MAX_FRAME];
} gl_node_t;

void   gl_node_init(gl_node_t *n);
/* Command layer: parse request, execute, build response. Returns response length (0 = no reply). */
size_t gl_node_handle_request(gl_node_t *n, const uint8_t *req, size_t len, uint8_t *resp, size_t cap);
/* Link layer: feed bytes from the RS-485 UART. Complete AX.25 frames addressed to
 * (sat_call, my_ssid) or broadcast are executed; the reply is sent via hal->uart_write. */
void   gl_node_rx_byte(gl_node_t *n, uint8_t b);
/* Call at >= 1 Hz from the main loop: scheduler, transmit sequencing, upload timeout. */
void   gl_node_tick(gl_node_t *n);

/* MAC used by AUTH: HMAC-SHA256(key, "GLAUTH" || counter_be32 || ssid)[0..8) */
void   gl_auth_mac(const uint8_t *key, size_t klen, uint32_t counter, uint8_t ssid, uint8_t out[8]);
#endif
