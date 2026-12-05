/* remote.c - 원격 조종('J'). 설계: include/agv/remote.h */
#include "agv/remote.h"
#include "agv/acs.h"
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/guide.h"
#include "agv/param.h"
#include "agv/run.h"
#include "agv/seq.h"
#include "agv/tagact.h"
#include "agv/tune.h"

#define D agv_drive
#define P param_dv

enum { NG_NONE = 0, NG_RUNNING = 1, NG_MODE = 2, NG_LINK = 5, NG_SAFETY = 6, NG_ERROR = 8 };   /* 응답 사유 */

/* .ebss(RAML1) 여유가 적어 M1 에 둔다(cmd 의 remote_ram). 부팅 때 remote_reset 이 지운다 */
#ifdef __TMS320C2000__
#pragma DATA_SECTION(s_rm, "remote_ram")
#endif
static struct {
    int16_t on, exit;                          /* exit 1 = 서면 종료 */
    int16_t prev_ui, prev_control, prev_dir;   /* 진입 전 모드·제어·방향 */
    int16_t cmd[2];                            /* 바퀴 지령 % -100~100 */
    int16_t dead;                              /* 데드맨 남은 틱 */
    int16_t idle;                              /* 마지막 유효 'J' 뒤 틱 */
    int16_t rel, rel_used;                     /* 장애물 해제 남은 틱, 1 = 올린 b0 로 이미 씀 */
    int16_t ident;                             /* 식별 점멸 남은 틱 */
    uint16_t gs, ge;                           /* 마지막 'h' 덩어리 칸, 0 = 선 없음(guide_poll) */
} s_rm;

static void clear_state(void)
{
    uint16_t i;
    int16_t *p = (int16_t *)&s_rm;
    for (i = 0; i < sizeof(s_rm) / sizeof(int16_t); i++) { p[i] = 0; }
}

void remote_reset(void)
{
    clear_state();
    agv_drive.remote_rpm[0] = agv_drive.remote_rpm[1] = 0;
}

int remote_active(void) { return s_rm.on; }
int remote_ident(void)  { return s_rm.ident > 0; }
void remote_guide(uint16_t s, uint16_t e) { s_rm.gs = s; s_rm.ge = e; }

static int16_t dec3(const uint16_t *p) { return (int16_t)((p[0] - '0') * 100 + (p[1] - '0') * 10 + (p[2] - '0')); }
static int16_t abs16(int16_t v) { return (v < 0) ? (int16_t)-v : v; }

/* 지령 부호 조합 → 앰프 방향. 0 은 어느 쪽과도 맞는다. 둘 다 0 이면 지금 방향 */
static int16_t want_dir(void)
{
    int16_t l = s_rm.cmd[0], r = s_rm.cmd[1];
    if ((l < 0) && (r > 0)) { return MOTION_CCW; }
    if ((l > 0) && (r < 0)) { return MOTION_CW; }
    if ((l < 0) || (r < 0)) { return MOTION_BACK; }
    if ((l > 0) || (r > 0)) { return MOTION_FWD; }
    return D.amp_dir;
}

/* 장애물: 파라미터 OBS 해당 자리 0 = 미사용. 자동 주행의 일시 끔(D.obs_use)은 보지 않는다 */
static int16_t obs_front(void) { return (int16_t)((P.for_obs > 0) && (D.obs_f || D.obs_f_ext)); }
static int16_t obs_back(void)  { return (int16_t)((P.back_obs > 0) && (D.obs_b || D.obs_b_ext)); }

static uint16_t state(uint16_t *reason)
{
    *reason = NG_NONE;
    if (!s_rm.on) { return 'N'; }
    if (D.estop || D.stop_sw) { *reason = NG_SAFETY; return 'H'; }
    if ((D.system_err != 0) || (D.stop_err != 0)) { *reason = NG_ERROR; return 'H'; }
    if (s_rm.rel > 0) { return 'O'; }
    if (obs_front() || obs_back()) { return 'B'; }
    return 'R';
}

/* 진입 조건(FT-25: 자동 대기·수동 정지). 0 = 허용 */
static uint16_t entry_ng(void)
{
    if (param_get(P_COMM_LINK) != 1) { return NG_LINK; }
    if (tune_active() || ((D.ui_mode != UI_AUTO) && (D.ui_mode != UI_JOG))) { return NG_MODE; }
    if (D.estop || D.stop_sw) { return NG_SAFETY; }
    if ((D.system_err != 0) || (D.stop_err != 0)) { return NG_ERROR; }
    if (D.flag_ready || D.flag_run || D.flag_turn || D.flag_stopping || (D.vin_out != 0) || seq_is_active()
        || (run_wait_left() >= 0) || run_auto_started() || ((D.ui_mode == UI_AUTO) && !run_is_idle())) {
        return NG_RUNNING;
    }
    return NG_NONE;
}

static void halt(void)
{
    s_rm.cmd[0] = s_rm.cmd[1] = 0;
    s_rm.rel = 0;
}

/* 자동이 나중에 실행할 예약을 버린다: 회전·방향 전환·시퀀스 요청·교차로·교차선·센서 정지·정지 거리·출발.
 * 원격으로 옮긴 차가 복귀하자마자 스스로 움직이지 않게. 출력은 건드리지 않는다(수동 전환과 같이) */
static void discard(void)
{
    uint16_t id;

    for (id = 0; id < SEQ_MAX; id++) { seq_cancel(id); }   /* 진입·원격 중 시퀀스는 돌지 않는다: 요청 칸만 지운다 */
    acs_cross_clear();
    run_tape_req_clear();
    tagact_fs_clear();
    run_dir_change(0);
    D.turn_motion = D.turn_pulses = 0;
    D.flag_stopping = 0;
    D.stop_pulses = 0;
    D.run_restart = 0;
    D.wait_start = 0;
}

static void enter(void)
{
    int16_t ident = s_rm.ident;

    clear_state();
    discard();
    s_rm.ident = ident;
    s_rm.on = 1;
    s_rm.prev_ui = D.ui_mode;
    s_rm.prev_control = D.control;
    s_rm.prev_dir = D.amp_dir;
    D.remote_rpm[0] = D.remote_rpm[1] = 0;
    D.ui_mode = UI_REMOTE;
    D.control = RUN_REMOTE;
}

/* 진입 전 모드로. 원격 중 받은 예약(ACS·대기·방향 전환 등)은 버린다 */
static void leave(void)
{
    halt();
    s_rm.on = 0;
    s_rm.exit = 0;
    D.ui_mode = s_rm.prev_ui;
    D.control = s_rm.prev_control;
    D.amp_dir = s_rm.prev_dir;
    D.amp_run = 0;
    D.vin_out = 0;
    D.remote_rpm[0] = D.remote_rpm[1] = 0;
    discard();
    guide_comm_clear();          /* 원격 중 깨진 가이드 응답이 쌓은 오류: 복귀하자마자 가이드 오류로 서지 않게 */
    run_rail_cut_clear();        /* 원격 주행 거리: 나간 뒤 처리되는 마지막 응답(선 없음)이 선 이탈 오류가 되지 않게 */
}

static void reply(const uint16_t *f, uint16_t st, uint16_t reason)
{
    uint16_t b[FRAME_LEN_LONG];
    float v = (float)(abs16(D.rpm[0]) + abs16(D.rpm[1])) * 0.5f * P.one_rpm_meter * 10.0f + 0.5f;   /* 실측 평균 0.1 m/min */
    uint16_t line = (uint16_t)(s_rm.on && (s_rm.gs != 0u));   /* 원격 아님·선 없음 = 00 00 +00 */

    frame_build_j(b, f[3], st, reason, (int16_t)((v > 999.0f) ? 999.0f : v),
                  line ? s_rm.gs : 0u, line ? s_rm.ge : 0u, line ? D.guide_pos : 0);
    (void)link_send(b, FRAME_LEN_LONG);
}

void remote_handle(const uint16_t *frame)
{
    uint16_t ng = NG_NONE, reason, st;

    s_rm.idle = 0;
    switch (frame[6]) {
    case 'I':
        s_rm.ident = REMOTE_IDENT_TICKS;
        break;
    case 'E':
        if (!s_rm.on) {             /* 원격 중 'E' 는 종료(X·무통신·STOP)를 취소하지 않는다: 선 뒤 다시 진입 */
            ng = entry_ng();
            if (ng == NG_NONE) { enter(); }
        }
        break;
    case 'D':
        if (!s_rm.on) { ng = NG_MODE; break; }
        if (s_rm.exit) { break; }                   /* 서는 중: 새 지령 무시 */
        s_rm.cmd[0] = (int16_t)((frame[7] == '-') ? -dec3(&frame[8]) : dec3(&frame[8]));
        s_rm.cmd[1] = (int16_t)((frame[11] == '-') ? -dec3(&frame[12]) : dec3(&frame[12]));
        s_rm.dead = REMOTE_DEADMAN_TICKS;
        if (((frame[15] - '0') & 1u) == 0u) { s_rm.rel = 0; s_rm.rel_used = 0; }   /* b0 내림: 다음 b0 로 다시 해제 */
        else if (!s_rm.rel_used)            { s_rm.rel = REMOTE_RELEASE_TICKS; s_rm.rel_used = 1; }
        break;
    case 'S':
        halt();
        break;
    case 'X':
        if (!s_rm.on) { break; }
        halt();
        if ((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0)) { leave(); }
        else { s_rm.exit = 1; }
        break;
    default:
        break;
    }
    st = state(&reason);
    reply(frame, st, (ng != NG_NONE) ? ng : reason);
}

void remote_tick(void)
{
    int16_t dir, rot, cap, i, tgt[2];

    if (s_rm.ident > 0) { s_rm.ident--; }
    if (!s_rm.on) { return; }
    if (s_rm.idle < REMOTE_IDLE_TICKS) { s_rm.idle++; }
    if ((s_rm.idle >= REMOTE_IDLE_TICKS) || D.stop_sw) { s_rm.exit = 1; }   /* 무통신(FT-26)·STOP: 서고 종료 */
    if (s_rm.exit || D.estop || D.stop_sw || (D.system_err != 0) || (D.stop_err != 0)) { halt(); }
    if (s_rm.dead > 0) { s_rm.dead--; }
    else               { halt(); }                  /* 데드맨: 목표 0, 해제 취소(FT-07·27) */
    if (s_rm.rel > 0)  { s_rm.rel--; }              /* 첫 수락부터(FT-28) */

    dir = want_dir();
    rot = (int16_t)((dir == MOTION_CCW) || (dir == MOTION_CW));
    cap = (rot && (P.turn_speed < P.jog_speed)) ? P.turn_speed : P.jog_speed;   /* FT-16·30 */
    for (i = 0; i < 2; i++) { tgt[i] = (int16_t)((int32_t)cap * abs16(s_rm.cmd[i]) / 100); }
    if (s_rm.rel > 0) {                             /* 해제 중 상한(FT-29), 두 바퀴 비율 유지 */
        int16_t lim = (int16_t)((int32_t)cap * REMOTE_RELEASE_PCT / 100);
        int16_t m = (tgt[0] > tgt[1]) ? tgt[0] : tgt[1];
        if (m > lim) {
            for (i = 0; i < 2; i++) { tgt[i] = (int16_t)((int32_t)tgt[i] * lim / m); }
        }
    }
    else if (((dir == MOTION_FWD) && obs_front()) || ((dir == MOTION_BACK) && obs_back())
             || (rot && (obs_front() || obs_back()))) {   /* 진행 방향만, 회전은 앞·뒤 어느 쪽이든(FT-31) */
        tgt[0] = tgt[1] = 0;
    }
    if (dir != D.amp_dir) {                         /* 방향 전환: 두 바퀴 0, 실측 SPN 이하 뒤. 전환 틱도 0 */
        if ((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0)
            && (abs16(D.rpm[0]) <= P.min_speed) && (abs16(D.rpm[1]) <= P.min_speed)) {
            D.amp_dir = dir;
        }
        tgt[0] = tgt[1] = 0;
    }
    for (i = 0; i < 2; i++) {                       /* 출력이 끊기는 오류는 경사 없이 0 */
        D.remote_rpm[i] = ((D.system_err != 0) || D.estop) ? 0 : run_ramp(D.remote_rpm[i], tgt[i]);
    }
    D.vin_out = (D.remote_rpm[0] > D.remote_rpm[1]) ? D.remote_rpm[0] : D.remote_rpm[1];   /* 범퍼 판정·소리가 본다 */
    if (s_rm.exit && (D.vin_out == 0)) { leave(); }
}
