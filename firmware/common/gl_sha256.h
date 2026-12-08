#ifndef GL_SHA256_H
#define GL_SHA256_H
#include <stdint.h>
#include <stddef.h>
typedef struct { uint32_t h[8]; uint8_t buf[64]; uint64_t total; size_t fill; } gl_sha256_t;
void gl_sha256_init(gl_sha256_t *c);
void gl_sha256_update(gl_sha256_t *c, const uint8_t *d, size_t n);
void gl_sha256_final(gl_sha256_t *c, uint8_t out[32]);
void gl_hmac_sha256(const uint8_t *key, size_t klen, const uint8_t *msg, size_t mlen, uint8_t out[32]);
#endif
