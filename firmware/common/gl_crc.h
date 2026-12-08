#ifndef GL_CRC_H
#define GL_CRC_H
#include <stdint.h>
#include <stddef.h>
/* CRC-16/X-25 (AX.25 FCS): poly 0x1021 reflected, init 0xFFFF, xorout 0xFFFF.
 * Check value for "123456789" = 0x906E. Transmitted low byte first. */
uint16_t gl_crc16_update(uint16_t state, const uint8_t *d, size_t n); /* raw state, init 0xFFFF */
uint16_t gl_crc16(const uint8_t *d, size_t n);                        /* final value            */
/* CRC-32 (IEEE 802.3). Check value for "123456789" = 0xCBF43926. */
uint32_t gl_crc32_update(uint32_t state, const uint8_t *d, size_t n); /* raw state, init 0xFFFFFFFF */
#define GL_CRC32_INIT 0xFFFFFFFFu
#define GL_CRC32_FINAL(s) ((s) ^ 0xFFFFFFFFu)
#endif
