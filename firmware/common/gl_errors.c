#include "gl_errors.h"
const char *gl_err_str(gl_err_t e)
{
    switch (e) {
    case GL_OK:                   return "success";
    case GL_ERR_NOFILE:           return "file doesn't exist";
    case GL_ERR_LOCKED:           return "file locked";
    case GL_ERR_QUEUE_FULL:       return "reached the maximum amount of images";
    case GL_ERR_QUEUE_PUT:        return "cannot put the file in the queue";
    case GL_ERR_QUEUE_NONE:       return "the queue doesn't exist";
    case GL_ERR_QUEUE_NOTX:       return "the queue cannot be transmitted";
    case GL_ERR_QUEUE_EMPTY:      return "the queue is empty";
    case GL_ERR_DATE_PAST:        return "the date is in the past and cannot be transmitted";
    case GL_ERR_DATE_FAR:         return "the date is more than 15 days in the future";
    case GL_ERR_DATE_FORMAT:      return "invalid format, please, use unix-format";
    case GL_ERR_QUEUE_NOFILE:     return "file doesn't exist";
    case GL_ERR_UPLOAD_CANCEL:    return "upload cancelled. Try again";
    case GL_ERR_NOSPACE:          return "not enough space";
    case GL_ERR_SD_BUSY:          return "SD card is busy";
    case GL_ERR_END_BEFORE_START: return "datetime of the end of the broadcast is earlier than the beginning";
    case GL_ERR_TOO_LONG:         return "too long broadcast";
    case GL_ERR_TOO_BIG:          return "uploaded image is too big";
    case GL_ERR_PURGE:            return "queue cannot be purged";
    case GL_ERR_NOAUTH:           return "not authorized";
    case GL_ERR_ARG:              return "invalid argument";
    case GL_ERR_UNKNOWN_CMD:      return "unknown command";
    }
    return "unknown error";
}
