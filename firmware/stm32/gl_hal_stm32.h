#ifndef GL_HAL_STM32_H
#define GL_HAL_STM32_H
/* БЦВМ-2 (STM32) adapter for the portable Gladiolus core.
 * STATUS: written against the existing software/stm_sstv code (FatFs R0.12c, sstv_mini, SX127x tone on DIO2).
 *         NOT compiled in CI and NOT yet tested on hardware - see firmware/README.md "Integration".
 *
 *   static gl_node_t node;
 *   gl_stm32_init(&node, &hrtc?, key, key_len);     // after MX_* init, f_mount, sstv_init
 *   for (;;) {
 *       gl_stm32_poll(&node);       // feed UART ring buffer -> gl_node_rx_byte, gl_node_tick (1 Hz), SSTV line pump
 *   }
 */
#include "common/gl_node.h"
#include "sstv_mini.h"
#include <stdint.h>
#include <stddef.h>

typedef struct {
    sstv_ctx_t *sstv;                                   /* already sstv_init()-ed with SSTV_MODE_ROBOT_72 and the DIO2 tone callbacks */
    uint32_t  (*unix_time)(void);                       /* RTC -> unix seconds (UTC)                                                 */
    void      (*uart_write)(const uint8_t *d, size_t n);/* RS-485 TX with DE/RE direction control, blocking                          */
    int       (*uart_read)(void);                       /* pop one byte from the RX ring buffer, -1 when empty                       */
    bool      (*modem_ready)(void);                     /* SX127x initialised and not faulted                                        */
} gl_stm32_cfg_t;

void gl_stm32_init(gl_node_t *node, const gl_stm32_cfg_t *cfg, const uint8_t *key, size_t key_len,
                   const char *sat_call, uint8_t ssid);
void gl_stm32_poll(gl_node_t *node);
#endif
