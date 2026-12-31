/* Gladiolus-1: compile-time limits (see ТЗ + Пользовательские_сценарии.txt) */
#ifndef GL_CFG_H
#define GL_CFG_H

#define GL_NAME_MAX            31u              /* max image file name length            */
#define GL_Q_MAX               16u              /* max images in SSTV broadcast queue    */
#define GL_MAX_INFO            200u             /* max AX.25 info field (command/resp)   */
#define GL_MAX_FRAME           256u             /* max raw AX.25 frame incl. FCS         */
#define GL_MAX_UPLOAD_BYTES    (10u * 1024u * 1024u)   /* scenario 2.2: files > 10 MB forbidden */
#define GL_SCHED_MAX_AHEAD_S   (15u * 86400u)   /* scenario 6: not further than 15 days  */
#define GL_TX_MAX_DURATION_S   (10u * 86400u)   /* scenario 6: broadcast <= 10 days      */
#define GL_SESSION_TIMEOUT_S   600u             /* auth session idle timeout             */
#define GL_UPLOAD_TIMEOUT_S    30u              /* upload idle timeout -> Err12          */

#endif
