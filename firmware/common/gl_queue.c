#include "gl_queue.h"
#include <string.h>
bool gl_name_valid(const char *s)
{
    size_t n = strlen(s);
    if (n == 0 || n > GL_NAME_MAX || s[0] == '.') return false;
    for (size_t i = 0; i < n; i++) {
        char c = s[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
              c == '.' || c == '_' || c == '-')) return false;
    }
    return true;
}
void gl_queue_init(gl_queue_t *q) { memset(q, 0, sizeof *q); }
gl_err_t gl_queue_add(gl_queue_t *q, const char *name, uint8_t *pos)
{
    if (!gl_name_valid(name)) return GL_ERR_QUEUE_PUT;
    if (q->count >= GL_Q_MAX) return GL_ERR_QUEUE_FULL;
    strcpy(q->names[q->count], name);
    q->count++; q->exists = true;
    if (pos) *pos = q->count;
    return GL_OK;
}
int gl_queue_remove(gl_queue_t *q, const char *name, uint8_t *cursor)
{
    int removed = 0;
    for (uint8_t i = 0; i < q->count; ) {
        if (strcmp(q->names[i], name) == 0) {
            if (cursor && i < *cursor) (*cursor)--;
            for (uint8_t j = i; j + 1 < q->count; j++) strcpy(q->names[j], q->names[j + 1]);
            q->count--; removed++;
        } else i++;
    }
    return removed;
}
void gl_queue_clear(gl_queue_t *q) { gl_queue_init(q); }
