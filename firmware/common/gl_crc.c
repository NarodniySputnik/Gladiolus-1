#include "gl_crc.h"
uint16_t gl_crc16_update(uint16_t crc, const uint8_t *d, size_t n)
{
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
    return crc;
}
uint16_t gl_crc16(const uint8_t *d, size_t n) { return (uint16_t)(gl_crc16_update(0xFFFFu, d, n) ^ 0xFFFFu); }
uint32_t gl_crc32_update(uint32_t crc, const uint8_t *d, size_t n)
{
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
    }
    return crc;
}
