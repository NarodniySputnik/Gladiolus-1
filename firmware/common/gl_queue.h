#ifndef GL_QUEUE_H
#define GL_QUEUE_H
#include "gl_cfg.h"
#include "gl_errors.h"
#include <stdint.h>
#include <stdbool.h>
/* SSTV broadcast queue (entity `queue` from the user scenarios). */
typedef struct {
    char    names[GL_Q_MAX][GL_NAME_MAX + 1];
    uint8_t count;
    bool    exists;   /* becomes true on first add, false after purge */
} gl_queue_t;

bool     gl_name_valid(const char *s);
void     gl_queue_init(gl_queue_t *q);
/* pos = 1-based position of the new entry. Err3 if full, Err4 if name invalid. */
gl_err_t gl_queue_add(gl_queue_t *q, const char *name, uint8_t *pos);
/* Removes every entry equal to `name`. For each removed index i < *cursor,
 * *cursor is decremented (keeps an active transmission cursor valid). Returns number removed. */
int      gl_queue_remove(gl_queue_t *q, const char *name, uint8_t *cursor);
void     gl_queue_clear(gl_queue_t *q);
#endif
