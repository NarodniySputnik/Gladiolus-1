#ifndef GL_ERRORS_H
#define GL_ERRORS_H
/* Error codes from "Пользовательские_сценарии.txt".
 * Codes 18..21 are NEW (the scenario document reuses Err12 for two different
 * errors and has no codes for auth / bad arguments / unknown command). */
typedef enum {
    GL_OK                    = 0,
    GL_ERR_NOFILE            = 1,   /* file doesn't exist (delete)                    */
    GL_ERR_LOCKED            = 2,   /* file locked (being transmitted / written)      */
    GL_ERR_QUEUE_FULL        = 3,   /* reached the maximum amount of images           */
    GL_ERR_QUEUE_PUT         = 4,   /* cannot put the file in the queue               */
    GL_ERR_QUEUE_NONE        = 5,   /* the queue doesn't exist                        */
    GL_ERR_QUEUE_NOTX        = 6,   /* the queue cannot be transmitted                */
    GL_ERR_QUEUE_EMPTY       = 7,   /* the queue is empty                             */
    GL_ERR_DATE_PAST         = 8,   /* date is in the past                            */
    GL_ERR_DATE_FAR          = 9,   /* date is more than 15 days in the future        */
    GL_ERR_DATE_FORMAT       = 10,  /* invalid format, use unix-format                */
    GL_ERR_QUEUE_NOFILE      = 11,  /* file doesn't exist (queue add)                 */
    GL_ERR_UPLOAD_CANCEL     = 12,  /* upload cancelled. Try again                    */
    GL_ERR_NOSPACE           = 13,  /* not enough space                               */
    GL_ERR_SD_BUSY           = 14,  /* SD card is busy                                */
    GL_ERR_END_BEFORE_START  = 15,  /* end earlier than beginning                     */
    GL_ERR_TOO_LONG          = 16,  /* too long broadcast (> 10 days)                 */
    GL_ERR_TOO_BIG           = 17,  /* uploaded image is too big (> 10 MB)            */
    GL_ERR_PURGE             = 18,  /* NEW: queue cannot be purged (was a 2nd Err12)  */
    GL_ERR_NOAUTH            = 19,  /* NEW: not authorized                            */
    GL_ERR_ARG               = 20,  /* NEW: malformed arguments / invalid file name   */
    GL_ERR_UNKNOWN_CMD       = 21   /* NEW: unknown command                           */
} gl_err_t;

const char *gl_err_str(gl_err_t e);
#endif
