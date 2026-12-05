/* remote.h - 원격 조종('J' 프레임) */
#ifndef AGV_REMOTE_H
#define AGV_REMOTE_H
#include "agv/types.h"
void remote_handle(const uint16_t *frame);   /* comm_poll: 검사 통과 'J' 20바이트마다 */
#endif
