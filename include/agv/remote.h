/*
 * remote.h - 원격 조종('J' 프레임)
 *
 * - 상태: 꺼짐 → 켜짐(UI_REMOTE, RUN_REMOTE, 바퀴별 목표 %) → 꺼짐(진입 전 모드·제어로 복귀)
 * - 진입 허용: 링크 WiFi(P_COMM_LINK 1), 자동 대기 또는 수동 정지, 안전 입력·오류 없음, 튜닝·출력 시험 아님
 * - 바퀴 지령: 100 % = JSP rpm, 제자리 회전 상한 min(JSP, TNS), 바퀴별 경사 = 조그 경사(run_ramp)
 * - 방향(D.amp_dir 4종) 전환: 두 바퀴 지령 0, 실측 SPN 이하 뒤에만
 * - 데드맨: 마지막 'J D' 뒤 REMOTE_DEADMAN_TICKS → 목표 0(DCC 경사), 장애물 해제 취소, 원격 유지
 * - 무통신: 유효 'J' 없이 REMOTE_IDLE_TICKS → 정지 뒤 종료
 * - 장애물: 진행 방향 목표 0(상태 B), 반대 방향 허용, 제자리 회전은 앞·뒤 어느 쪽이든 막음
 * - 장애물 해제(플래그 b0): 첫 수락부터 REMOTE_RELEASE_TICKS, 해제 중 상한 REMOTE_RELEASE_PCT, 다시 쓰려면 b0 내림 뒤 올림
 * - 비상정지·범퍼·앰프·엔코더 고착(motor_stall_check): 기존 오류 경로 그대로(출력 차단), 목표 0, 상태 H
 * - STOP 스위치: 목표 0, 선 뒤 종료. 종료 중 'J E' 로 취소 안 됨
 * - 표시: FND "rE", 황색 램프 점멸. 'J I' 식별 = 황색 점멸 REMOTE_IDENT_TICKS, 모드 무관
 * - 가이드: 원격 중 'H' 요청(guide_poll), 응답 가이드 칸 = 덩어리 시작·끝 칸 · D.guide_pos, 선 없음 00 00 +00.
 *   가이드 오류 판정 없음(무응답·깨진 응답으로 서지 않음)
 * - 태그('E'): ACK 만, 동작 없음(comm.c). 진입·나가기 때 자동 예약(회전·방향 전환·시퀀스 요청·교차로·출발 대기) 버림, 출력 그대로
 */
#ifndef AGV_REMOTE_H
#define AGV_REMOTE_H
#include "agv/types.h"

#define REMOTE_DEADMAN_TICKS 30     /* 300 ms */
#define REMOTE_IDLE_TICKS    3000   /* 30 s */
#define REMOTE_RELEASE_TICKS 3000   /* 30 s */
#define REMOTE_IDENT_TICKS   1000   /* 10 s */
#define REMOTE_RELEASE_PCT   50     /* 해제 중 상한 % */

void remote_reset(void);                     /* 부팅 */
void remote_handle(const uint16_t *frame);   /* comm_poll: 검사 통과 'J' 20바이트마다. 응답 'J' 20바이트 */
void remote_tick(void);                      /* 10 ms, run_coordinate 뒤 motor_run 앞 */
int  remote_active(void);                    /* 1 = 원격 조종 중 */
int  remote_ident(void);                     /* 1 = 식별 점멸 중 */
void remote_guide(uint16_t s, uint16_t e);   /* guide_poll: 원격 중 'h' 응답마다 덩어리 칸, 0 = 선 없음 */
#endif
