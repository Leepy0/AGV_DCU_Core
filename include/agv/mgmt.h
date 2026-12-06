/* mgmt.h - 관리 프로토콜('M' 프레임). 설계: docs/05_게이트웨이_기능.md, 명령 표는 현장 도구(AFT) 계획서 4.6·4.7절
 * 읽기: ID ST PG PI PR IO. 응답 CMD 는 둘째 글자 소문자, 거부는 'NG' + 요청 CMD 2바이트 + 사유 1바이트
 * 쓰기: PW SW OF OC RB. 수락 응답 첫 바이트 = 0. 링크 WiFi 아니면 사유 5(SW 2 정지·OC 해제는 늘 수락)
 *   PW: 정지·대기(FT-33), FND 메뉴(숨김 포함) 번호만, FND 확정과 같은 저장(ui_param_store), 응답 = 0 · 되읽은 값. KEEP(램프·TFB 릴레이) 바로 저장
 *     ID_ 변경: 응답 호기 자리 = 새 호기
 *     INT 77: 기본값 → CML 0(지그비)·ID_ 0 → 이후 쓰기 전부 사유 5(RB 포함)·호기 불일치. 복구 = FND 로 CML·ID_ 재설정
 *   SW: 1 시작(자동 대기·오류 없음·출력 시험 아님) · 2 정지 · 3 오류 해제(서 있을 때). 본체 스위치와 같은 경로(run_remote_switch)
 *   OF: 정지·대기, 핀 있는 출력 0~22(확장 0~15 는 확장 보드 있을 때, BRAKE 23·24 없음) · 0x40 멜로디, 유지 1~100(100 ms), 만료 자동 해제(FT-39). OC: 0xFF 전부
 *     시험 중: 출발·조그 금지, 자동 대기의 회전·이동·대기·시퀀스 보류(해제 뒤 이어 감)
 *   RB: 확인 값 0xA5, 정지·대기(run_busy 아님, 오류 중 허용). 튜닝 중은 서 있으면(FT-41). 수락 때 KEEP 저장
 *     예약 중 = run_busy: 출발·조그·원격 진입·원격 주행 금지, 다시 RB 는 같은 예약. 응답 뒤 워치독 리셋(sys_reboot)
 *   IO 응답: 출력·멜로디 = 낸 값(강제 반영, 램프 복제 전), 강제 마스크 b31 = 멜로디
 * 튜닝(FT-40·41): 본체 키 튜닝 그대로, 끝 = RB
 *   TA: 정지·대기('SW' 1 누름 중 아님)·자동 모드·출력 시험 아님 → 남은 예약·장애물 끔·ACS 대기 정리 뒤 tune_arm. 튜닝 중이면 다시 켜지 않고 키 입력만 켠다
 *   TK: 키 하나(KEY_*) = 본체 키, MGMT_TK_START = 본체 START 스위치. TA 뒤에만(끊김 뒤 사유 2 → TA 다시)
 *   TX: 글자 5 · 점 비트 · 깜박임 비트 · tune_state · tune_menu 2. 글자 = 지금 FND(SAVE·오류·t3 결과 포함), 대문자
 *     점·깜박임 비트: b0 = 첫 글자 ~ b4 = 끝 글자(예 'T2.1CH' 점 0x02, 고치는 자리 1 = 끝 글자 깜박임 0x10)
 *   끊김: 튜닝 'M'(TA·TK·TX) 없이 2 s → 키 입력 해제, 주행·재출발 대기·시험 진행 중(tune_busy)이면 STOP 스위치(FT-41)
 *   기록: TA, TK START·저장(확정·SV)
 * 'ID' 만 호기 자리 "**" 를 받는다(frame.h FRAME_MGMT_ANY_ID) */
#ifndef AGV_MGMT_H
#define AGV_MGMT_H
#include "agv/types.h"
typedef enum {
    MGMT_NG_RUNNING = 1, MGMT_NG_MODE = 2, MGMT_NG_TOKEN = 3, MGMT_NG_LIMIT = 4,
    MGMT_NG_LINK = 5, MGMT_NG_SAFETY = 6, MGMT_NG_ARG = 7, MGMT_NG_OTHER = 9
} mgmt_ng_t;
#define MGMT_SPEC_VERSION 1                               /* 'ID' 응답의 규격 버전 */
#define MGMT_TK_START 0x40u                               /* 'TK' 본체 START 스위치 */
void mgmt_handle(const uint16_t *frame, uint16_t len);   /* 검사 통과 'M' 하나(STX~ETX) 처리·응답 */
void mgmt_poll(void);                                     /* 10 ms 끝(io_write 앞): 대기 'M' 처리. 'ST' 가 이번 틱 계산값을 본다 */
#endif
