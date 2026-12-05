/* mgmt.h - 관리 프로토콜('M' 프레임). 설계: docs/05_게이트웨이_기능.md, 명령 표는 현장 도구(AFT) 계획서 4.6·4.7절
 * 읽기: ID ST PG PI PR IO. 응답 CMD 는 둘째 글자 소문자, 거부는 'NG' + 요청 CMD 2바이트 + 사유 1바이트
 * 'ID' 만 호기 자리 "**" 를 받는다(frame.h FRAME_MGMT_ANY_ID) */
#ifndef AGV_MGMT_H
#define AGV_MGMT_H
#include "agv/types.h"
typedef enum {
    MGMT_NG_RUNNING = 1, MGMT_NG_MODE = 2, MGMT_NG_TOKEN = 3, MGMT_NG_LIMIT = 4,
    MGMT_NG_LINK = 5, MGMT_NG_SAFETY = 6, MGMT_NG_ARG = 7, MGMT_NG_OTHER = 9
} mgmt_ng_t;
#define MGMT_SPEC_VERSION 1                               /* 'ID' 응답의 규격 버전 */
void mgmt_handle(const uint16_t *frame, uint16_t len);   /* 검사 통과 'M' 하나(STX~ETX) 처리·응답 */
void mgmt_poll(void);                                     /* 10 ms 끝(io_write 앞): 대기 'M' 처리. 'ST' 가 이번 틱 계산값을 본다 */
#endif
