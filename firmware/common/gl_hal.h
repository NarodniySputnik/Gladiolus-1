#ifndef GL_HAL_H
#define GL_HAL_H
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "gl_errors.h"
/* Hardware abstraction. The portable core (gl_node.c) only talks to this table.
 * Implement it per platform:
 *   STM32 (БЦВМ-2)  : st_* -> FatFS on SD, tx_* -> sstv_mini + SX127x, time -> RTC
 *   Raspberry Pi    : st_* -> files, tx_* -> software SSTV generator
 * All functions are called from the main loop only (never from an ISR). */
typedef struct gl_hal {
    void *ctx;
    uint32_t (*unix_time)(void *ctx);
    /* --- image storage (SD card) --- */
    uint16_t (*st_count)(void *ctx);
    gl_err_t (*st_list)(void *ctx, uint16_t index, char name[32], uint32_t *size); /* GL_ERR_NOFILE past end */
    bool     (*st_exists)(void *ctx, const char *name);
    gl_err_t (*st_remove)(void *ctx, const char *name);                  /* GL_OK/NOFILE/LOCKED/SD_BUSY    */
    gl_err_t (*st_write_open)(void *ctx, const char *name, uint32_t size);/* GL_OK/NOSPACE/SD_BUSY          */
    gl_err_t (*st_write)(void *ctx, const uint8_t *d, uint32_t n);
    gl_err_t (*st_write_close)(void *ctx, bool commit);                  /* commit=false discards temp file */
    /* --- SSTV transmitter (asynchronous: start, then poll busy) --- */
    bool     (*tx_ready)(void *ctx);                                     /* modem alive and idle           */
    gl_err_t (*tx_start)(void *ctx, const char *name);                   /* begin one image                */
    bool     (*tx_busy)(void *ctx);
    void     (*tx_abort)(void *ctx);
    /* --- RS-485 UART --- */
    void     (*uart_write)(void *ctx, const uint8_t *d, size_t n);
} gl_hal_t;
#endif
