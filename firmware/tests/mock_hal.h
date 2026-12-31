#ifndef MOCK_HAL_H
#define MOCK_HAL_H
#include "../common/gl_node.h"
#define MOCK_FILES     8
#define MOCK_FILE_MAX  4096
#define MOCK_TX_LOG    64
extern const uint8_t MOCK_KEY[16];     /* shared test key, mirrored in tools/gl_ground.py */

typedef struct { bool used; char name[32]; uint8_t data[MOCK_FILE_MAX]; uint32_t size; } mock_file_t;
typedef struct {
    uint32_t now;
    mock_file_t files[MOCK_FILES];
    uint32_t capacity;                       /* total bytes available on the fake SD */
    bool wr_open; char wr_name[32]; uint8_t wr_buf[MOCK_FILE_MAX]; uint32_t wr_size, wr_len;
    bool tx_ready_flag; int tx_busy_left, tx_duration; char tx_cur[32];
    char tx_log[MOCK_TX_LOG][32]; int tx_log_n; int tx_aborts;
    uint8_t uart[8192]; size_t uart_len;
    gl_hal_t hal;
} mock_t;

void mock_init(mock_t *m);
void mock_add_file(mock_t *m, const char *name, uint32_t size);
void mock_step(mock_t *m);                   /* advance the fake transmitter by one tick */
#endif
