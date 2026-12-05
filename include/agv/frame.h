/*
 * frame.h - ACS 프레임 코덱. 링크와 무관하다. 설계: docs/04_통신_계층.md 2절
 *
 * 한 프레임: STX, 본문, BCC, ETX. 길이는 20 또는 12 바이트.
 * 'J'(원격 조종, 20 바이트): [6] 부명령, [7:15] 바퀴·플래그, [16:17] CRC-8, [18] BCC
 * 'M'(관리, 가변 17~81 바이트): STX 'M' PAN MSG AGV(2) CMD(2) LEN(2) PAYLOAD(LEN×2) CRC16(4) ' ' BCC ETX
 *   - 본문 ASCII 인쇄 문자만(0x03 금지), 별도 버퍼 1칸, 처리 전 다음 'M' 버림
 * C28x 에서 char 가 16비트이므로 바이트도 uint16_t 로 다룬다.
 */
#ifndef AGV_FRAME_H
#define AGV_FRAME_H

#include "agv/types.h"

#define FRAME_STX       0x02
#define FRAME_ETX       0x03
#define FRAME_LEN_LONG  20
#define FRAME_LEN_SHORT 12
#define FRAME_MGMT_PAYLOAD_MAX 32                              /* 페이로드 바이트 상한 */
#define FRAME_LEN_MGMT_MIN     17                              /* 페이로드 0 */
#define FRAME_LEN_MGMT_MAX     (FRAME_LEN_MGMT_MIN + 2 * FRAME_MGMT_PAYLOAD_MAX)   /* 81 */
#define FRAME_MGMT_ANY_ID      '*'    /* 'M' CMD 'ID' 만: 호기 자리 "**" = 아무 호기(호기 모를 때 탐색). 응답은 내 호기 */

typedef enum {
    FRAME_EV_NONE = 0,   /* 더 받아야 한다 */
    FRAME_EV_OK,         /* 유효 프레임. frame_rx() 로 읽는다 */
    FRAME_EV_RFID_BAD,   /* BCC 만 틀린 'T' 프레임. RFID 재시도 후보로 frame_rx() 를 쓴다 */
    FRAME_EV_MGMT        /* 'M' 적재 끝. 검사는 frame_mgmt() (ISR 밖) */
} frame_ev_t;

typedef struct {
    uint16_t len;                /* STX~ETX 바이트 수 */
    uint16_t b[FRAME_LEN_LONG];  /* [0] STX, [1] 종류, [2] PAN, [3] MsgID, [4:5] AGV ID */
} frame_t;

typedef struct {
    uint16_t ok, len_err, bcc_err, type_err, pan_err, msgid_err, id_mismatch, field_err, aborted, closed;
    uint16_t crc_err;            /* 'J' CRC-8 불일치 (ISR) */
    uint16_t m_busy;             /* 앞 'M' 처리 전이라 버린 'M' (ISR) */
    uint16_t m_ok, m_err;        /* frame_mgmt() 판정 (주 루프) */
} frame_stat_t;

void            frame_reset(void);
frame_ev_t      frame_feed(uint16_t byte);
const frame_t  *frame_rx(void);                     /* 다음 frame_feed 전까지 유효 */
const frame_stat_t *frame_stat(void);

uint16_t frame_checksum(const uint16_t *p, uint16_t n);   /* p[0..n-1] 합의 하위 4비트 → ASCII */
uint16_t frame_msgid_next(void);                          /* 송신 MsgID '1'~'9','A'~'F' 순환 */
uint16_t frame_crc8(const uint16_t *p, uint16_t n);       /* 다항식 0x07, 초기 0x00, 반사 없음 */
uint16_t frame_crc16(const uint16_t *p, uint16_t n);      /* CCITT-FALSE: 다항식 0x1021, 초기 0xFFFF, 반사 없음 */

/* 대기 'M' 검사 (주 루프 전용). 통과 = STX~ETX 와 길이, 실패 = NULL(버림)
 * - 처리 뒤 frame_mgmt_release() 호출, 그 전 새 'M' 은 버림 */
const uint16_t *frame_mgmt(uint16_t *len);
void            frame_mgmt_release(void);

/* 20바이트 고정. pan·msgid 는 ASCII. 빈자리는 '0' */
void frame_build(uint16_t *buf, uint16_t type, uint16_t pan, uint16_t msgid,
                 uint16_t info, int16_t num, int16_t bat);
/* ACK: 'A' pan msgid ID ID c6 c7 'A' c9 '0'×8 */
void frame_build_ack(uint16_t *buf, uint16_t pan, uint16_t msgid, uint16_t c6, uint16_t c7, uint16_t c9);
/* 'J' 응답 20바이트. state ASCII('R' 'O' 'B' 'H' 'N'), reason 0~9, speed10 0~999, s·e 0~99, pos ±99 (넘으면 끝값) */
void frame_build_j(uint16_t *buf, uint16_t msgid, uint16_t state, uint16_t reason, int16_t speed10,
                   uint16_t s, uint16_t e, int16_t pos);
/* 'M' 응답. payload = 바이트 값 nbytes 개. 반환 = STX~ETX 길이, nbytes 가 상한 넘으면 0(안 만듦) */
uint16_t frame_build_m(uint16_t *buf, uint16_t msgid, uint16_t c0, uint16_t c1,
                       const uint16_t *payload, uint16_t nbytes);

#endif /* AGV_FRAME_H */
