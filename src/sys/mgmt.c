/* mgmt.c - 관리 프로토콜('M'). 읽기 ID ST PG PI PR IO, 쓰기 PW SW OF OC RB, 튜닝 TA TK TX, 나머지 CMD 는 'NG' 사유 7
 * 쓰기: 범위·상태 검사만(위험값 확인은 앱 팝업, FT-34). 수락하면 log_event(LOG_MGMT_WRITE)
 * 튜닝(FT-40·41): 본체 키 튜닝 그대로. TA = tune_arm, TK = 본체 키(ui_tune_key)·START 스위치, TX = FND 미러
 * 값의 출처는 FND 와 같다(ui.c 파라미터 화면·자동 표시). 바이트 순서: 2바이트 값은 상위 먼저 */
#include "agv/mgmt.h"
#include "agv/acs.h"
#include "agv/comm.h"
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/io.h"
#include "agv/ioport.h"
#include "agv/log.h"
#include "agv/param.h"
#include "agv/run.h"
#include "agv/seq.h"
#include "agv/storage.h"
#include "agv/sys.h"
#include "agv/tune.h"
#include "agv/ui.h"
#include "agv/version.h"

#define D agv_drive
#define P param_dv

#define PR_MAX 15u            /* 'PR' 한 번에 읽는 개수 */
#define OF_HOLD_MAX 100u      /* 'OF' 유지 상한 100 ms 단위(10 s, FT-39) */
#define RB_KEY 0xA5u          /* 'RB' 확인 값 */
#define TK_QUIET_TICKS 200u   /* 튜닝 키 입력 끊김 2 s(FT-41) */

typedef struct {
    uint16_t n;                               /* 응답 페이로드 바이트 수 */
    uint16_t pl[FRAME_MGMT_PAYLOAD_MAX];      /* 응답 페이로드 바이트 */
    uint16_t tx[FRAME_LEN_MGMT_MAX];          /* 응답 프레임 */
    uint16_t tk;                              /* 튜닝 키 입력(TA·TK 수락 때 켬): 1 + 마지막 튜닝 'M'(TA·TK·TX) 뒤 틱. 0 = 없음 */
} mgmt_buf_t;

/* .ebss(RAML1) 여유가 적어 RAMM1(cmd 의 mgmt_ram)에 둔다. 처리마다 다시 채우므로 초기화가 필요 없다(tk 는 튜닝 아니면 mgmt_poll 이 지운다).
 * 같은 절에 변수를 따로 두면 64 워드 쪽 경계 맞춤으로 빈자리가 생긴다: 구조체 안에 둔다 */
#ifdef __TMS320C2000__
#pragma DATA_SECTION(s_mg, "mgmt_ram")
#endif
static mgmt_buf_t s_mg;

static void put8(uint16_t v)  { if (s_mg.n < FRAME_MGMT_PAYLOAD_MAX) { s_mg.pl[s_mg.n++] = v & 0xFFu; } }
static void put16(int16_t v)  { put8((uint16_t)v >> 8); put8((uint16_t)v); }
static void put32(uint32_t v) { put16((int16_t)(v >> 16)); put16((int16_t)v); }

static uint16_t hexv(uint16_t c) { return (c <= '9') ? (uint16_t)(c - '0') : (uint16_t)(c - 'A' + 10); }
/* 요청 페이로드 i 번째 바이트. 16진 대문자는 frame_mgmt 가 이미 봤다 */
static uint16_t arg(const uint16_t *f, uint16_t i) { return (uint16_t)((hexv(f[10u + 2u * i]) << 4) | hexv(f[11u + 2u * i])); }

static uint16_t do_id(void)
{
    put8(AGV_CORE_VER_MAJOR);
    put8(AGV_CORE_VER_MINOR);
    put8(AGV_CORE_VER_PATCH);
    put8(MGMT_SPEC_VERSION);
    put8(AGV_DEV_TESTS ? 1u : 0u);                  /* 이미지: 0 현장, 1 개발 */
    put16(param_get(P_VERSION));
    put8(seq_profile());
    put8(D.guide_wide ? 32u : 16u);
    put8((uint16_t)param_get(P_AGV_ID));
    return 0;
}

static uint16_t st_mode(void)
{
    if (tune_active()) { return 4; }
    switch (D.ui_mode) {
    case UI_JOG:    return 1;
    case UI_PARAM:  return 2;
    case UI_REMOTE: return 3;
    case UI_IO_IN:
    case UI_IO_OUT: return 5;
    default:        return 0;
    }
}

static int16_t abs16(int16_t v) { return (v < 0) ? (int16_t)-v : v; }

/* 상태 29바이트. 출처: AFT 계획서 4.7절 */
static uint16_t do_st(void)
{
    uint16_t i, step = seq_is_active() ? seq_active_step() : 0u;
    float sp = (float)(abs16(D.rpm_flt[0]) + abs16(D.rpm_flt[1])) * P.one_rpm_meter * 5.0f;   /* 두 바퀴 평균 × 10 */
    int16_t stop_cm = 0;

    if (D.flag_stopping && (D.stop_pulses > 0) && (P.one_length_pulse > 0.0f)) {   /* FND 'SL' 과 같은 남은 거리 */
        stop_cm = (int16_t)((float)D.stop_pulses / P.one_length_pulse / 10.0f);
    }
    put8(st_mode());
    put8((uint16_t)((D.flag_run ? 0x01u : 0u) | (D.flag_stopping ? 0x02u : 0u) | (seq_is_active() ? 0x04u : 0u)
                    | (D.estop ? 0x08u : 0u) | (D.obs_f ? 0x10u : 0u) | (D.obs_b ? 0x20u : 0u)
                    | (D.stop_sw ? 0x40u : 0u) | (param_profile_empty() ? 0x80u : 0u)));
    put8((step > 255u) ? 255u : step);
    put16((sp > 32767.0f) ? 32767 : (int16_t)sp);
    put8((uint16_t)param_active(P_SPEED_HIGH));
    put16(D.system_err);
    put16(D.stop_err);
    put16(D.action_err);
    put16((acs_station_count() > 0u) ? acs_station_get(0) : 0);   /* 0 = 큐 빔(0번은 큐에 안 든다) */
    put16(0);                                                        /* 태그 수: 출처 없음, 자리만 */
    put16(param_get(P_BAT_DV));
    put8((uint16_t)param_get(P_BAT_PERCENT));
    put16(stop_cm);
    for (i = 0; i < 4u; i++) { put16(comm_tag_num(i)); }
    return 0;
}

static uint16_t do_pg(uint16_t group, uint16_t hidden)
{
    if ((group < 1u) || (group > UI_GROUP_COUNT)) { return MGMT_NG_ARG; }
    s_mg.n = (uint16_t)(1u + ui_menu_group(group, hidden, &s_mg.pl[1], FRAME_MGMT_PAYLOAD_MAX - 1u));
    s_mg.pl[0] = (uint16_t)(s_mg.n - 1u);
    return 0;
}

/* FND 파라미터 화면에 이름이 있는 번호만(램프 91~93 포함) */
static uint16_t do_pi(uint16_t idx)
{
    char c3[3];
    int16_t low, up;
    uint16_t dig = ui_param_label(idx, c3);

    if ((idx == 0u) || (c3[0] == ' ')) { return MGMT_NG_ARG; }
    ui_param_limits(idx, &low, &up);
    put8((uint16_t)c3[0]);
    put8((uint16_t)c3[1]);
    put8((uint16_t)c3[2]);
    put8(dig);
    put16(low);
    put16(up);
    put16(param_default_value(idx));
    put16(ui_param_value(idx));
    put8((uint16_t)((ui_param_editable(idx) ? 0u : 0x01u) | (((low > 10000) || (up > 10000)) ? 0x02u : 0u)));
    return 0;
}

/* 이름 없는 번호는 0 으로 읽는다(묶어 읽기가 빈 번호에서 끊기지 않게) */
static uint16_t do_pr(uint16_t start, uint16_t count)
{
    uint16_t i;
    if ((count < 1u) || (count > PR_MAX) || (start + count > 256u)) { return MGMT_NG_ARG; }
    for (i = 0; i < count; i++) { put16(ui_param_value((uint16_t)(start + i))); }
    return 0;
}

/* 출력·멜로디 = 실제 낸 값(강제 반영). 강제 마스크 b0~24 출력, b31 멜로디 */
static uint16_t do_io(void)
{
    put32(io_in_mask());
    put8((uint16_t)(io_in(IN_AMP_L_OVERLOAD) | (io_in(IN_AMP_R_OVERLOAD) << 1)));
    put32(io_out_now());
    put8(io_sound_now());
    put32(io_force_mask());
    put8(io_test_ext_board());
    return 0;
}

/* ---- 쓰기 ---- */

static uint16_t link_ng(void) { return (param_get(P_COMM_LINK) != 1) ? MGMT_NG_LINK : 0u; }

static int16_t moving(void)
{
    return (int16_t)((D.vin_out != 0) || (abs16(D.rpm[0]) > P.min_speed) || (abs16(D.rpm[1]) > P.min_speed));
}

/* 정지·대기(FT-33·39): 링크 WiFi, 자동·수동만(튜닝·원격 아님), 안전 입력·오류 없음, 주행 아님. 0 = 허용 */
static uint16_t idle_ng(void)
{
    uint16_t ng = link_ng();

    if (ng != 0u) { return ng; }
    if (tune_active() || ((D.ui_mode != UI_AUTO) && (D.ui_mode != UI_JOG))) { return MGMT_NG_MODE; }
    if (D.estop || D.stop_sw || (D.system_err != 0) || (D.stop_err != 0)) { return MGMT_NG_SAFETY; }
    return run_busy() ? MGMT_NG_RUNNING : 0u;
}

static void logw(uint16_t c0, uint16_t c1, int16_t b) { log_event(LOG_MGMT_WRITE, (int16_t)((c0 << 8) | c1), b); }

/* 저장 = FND 확정과 같은 ui_param_store. 응답 = 결과 0 · 되읽은 값 */
static uint16_t do_pw(uint16_t idx, int16_t v)
{
    char c3[3];
    int16_t low, up;
    uint16_t dig, ng = idle_ng();

    if (ng != 0u) { return ng; }
    dig = ui_param_label(idx, c3);
    if ((idx == 0u) || (c3[0] == ' ') || !ui_param_editable(idx)) { return MGMT_NG_ARG; }
    ui_param_limits(idx, &low, &up);
    if (((low > 10000) || (up > 10000)) && ((v < 0) || (v >= ((dig >= 3u) ? 1000 : (dig == 2u) ? 100 : 10)))) {
        return MGMT_NG_LIMIT;                       /* 자리별 한계: FND 자릿수 밖(param_set 은 위 자리를 안 본다) */
    }
    if (ui_param_store(idx, v) != 0) { return MGMT_NG_LIMIT; }
    if ((idx >= UI_PARA_LAMP_FIRST) && (idx <= UI_PARA_LAMP_LAST)) {
        keep_set((uint16_t)(KEEP_LAMP_EXT0 + idx - UI_PARA_LAMP_FIRST), v);
    }
    keep_flush_if_changed();                        /* KEEP(램프·TFB 릴레이) 바로 저장: 수동 모드·자동 대기 전 'RB'·전원 끔 대비 */
    logw('P', 'W', (int16_t)idx);
    put8(0);
    put16(ui_param_value(idx));
    return 0;
}

/* 시작: 자동 대기·오류 없음·출력 시험 아님. 정지: 늘. 해제: 서 있을 때 */
static uint16_t do_sw(uint16_t which)
{
    uint16_t ng = 0;

    if (which == RUN_SW_START) {
        ng = idle_ng();
        if ((ng == 0u) && ((D.ui_mode != UI_AUTO) || (io_force_mask() != 0u))) { ng = MGMT_NG_MODE; }
    }
    else if (which == RUN_SW_RESET) {
        ng = link_ng();
        if ((ng == 0u) && moving()) { ng = MGMT_NG_RUNNING; }
    }
    else if (which != RUN_SW_STOP) { return MGMT_NG_ARG; }
    if (ng != 0u) { return ng; }
    run_remote_switch(which);
    logw('S', 'W', (int16_t)which);
    put8(0);
    return 0;
}

static uint16_t do_of(uint16_t id, uint16_t on, uint16_t hold)
{
    uint16_t ng;

    if ((on > 1u) || (hold == 0u) || (hold > OF_HOLD_MAX) || ((id > OUT_BUZZER) && (id != IO_FORCE_SOUND))
        || ((id <= OUT_EXT_16) && !io_test_ext_board())) {
        return MGMT_NG_ARG;                         /* 핀 있는 출력만: BRAKE 23·24 없음, 확장 0~15 는 보드 있을 때 */
    }
    ng = idle_ng();
    if (ng != 0u) { return ng; }
    (void)io_force(id, on, (uint16_t)(hold * 100u));
    logw('O', 'F', (int16_t)((id << 8) | on));
    put8(0);
    return 0;
}

/* 해제는 늘 받는다(화면 이탈·끄기) */
static uint16_t do_oc(uint16_t id)
{
    if ((id > OUT_BRAKE_2) && (id != IO_FORCE_SOUND) && (id != IO_FORCE_ALL)) { return MGMT_NG_ARG; }
    io_force_clear(id);
    logw('O', 'C', (int16_t)id);
    put8(0);
    return 0;
}

/* 정지·대기(run_busy 아님)면 오류 중에도. 튜닝 중은 서 있으면(튜닝 종료 = 재부팅, FT-41). 예약 중 다시 받으면 같은 예약 */
static uint16_t do_rb(uint16_t key)
{
    uint16_t ng = link_ng();

    if (key != RB_KEY) { return MGMT_NG_ARG; }
    if (ng != 0u) { return ng; }
    if (!sys_reboot_pending() && (tune_active() ? moving() : run_busy())) { return MGMT_NG_RUNNING; }
    keep_flush_if_changed();                        /* 수동 모드 등 자동 대기 밖 KEEP 변경(릴레이)도 남긴다 */
    sys_reboot();
    logw('R', 'B', 0);
    put8(0);
    return 0;
}

/* ---- 튜닝 ---- */

/* 정지·대기(FT-41)·자동 모드(튜닝 표시·키 자리)·출력 시험 아님. 튜닝 중이면 다시 켜지 않고 키 입력만 */
static uint16_t do_ta(void)
{
    uint16_t ng = tune_active() ? link_ng() : idle_ng();

    if ((ng == 0u) && ((D.ui_mode != UI_AUTO) || (io_force_mask() != 0u))) { ng = MGMT_NG_MODE; }
    if (ng != 0u) { return ng; }
    if (!tune_active()) {               /* 자동 대기의 남은 것 정리: 부팅 튜닝과 같은 상태로 */
        run_pending_clear();
        D.obs_use = 1;                  /* 태그 장애물 끔(OBS_OFF)은 정지 뒤에도 남는다 */
        run_standby_auto_off();         /* ACS 대기 보고·스테이션: 튜닝 중 ACS 배차 없음 */
        acs_station_reset();
        tune_arm();
        logw('T', 'A', 0);
    }
    s_mg.tk = 1;
    put8(0);
    return 0;
}

/* 키 하나(KEY_*) = 본체 키, START = 본체 START 스위치. 끊김 뒤에는 TA 부터 */
static uint16_t do_tk(uint16_t key)
{
    uint16_t ng = link_ng();

    if ((key != MGMT_TK_START) && ((key == 0u) || (key > KEY_DOWN) || ((key & (key - 1u)) != 0u))) { return MGMT_NG_ARG; }
    if (ng != 0u) { return ng; }
    if (!tune_active() || (s_mg.tk == 0u)) { return MGMT_NG_MODE; }
    if (key == MGMT_TK_START) {
        run_remote_switch(RUN_SW_START);
        logw('T', 'K', (int16_t)key);              /* 주행 시작·저장만 남긴다(편집 키는 많다) */
    }
    else if (ui_tune_key(key) == 2) { logw('T', 'K', (int16_t)key); }   /* 저장(확정·SV)도 남긴다 */
    put8(0);
    return 0;
}

/* 글자 5 · 점 비트 · 깜박임 비트 · tune_state · tune_menu 2 */
static uint16_t do_tx(void)
{
    char c[5];
    uint16_t i, flick, dot;

    if (!tune_active()) { return MGMT_NG_MODE; }
    dot = ui_fnd_text(c, &flick);
    for (i = 0; i < 5u; i++) { put8((uint16_t)c[i]); }
    put8(dot);
    put8(flick);
    put8(tune_state());
    put16((int16_t)tune_menu());
    return 0;
}

void mgmt_handle(const uint16_t *f, uint16_t len)
{
    uint16_t c0 = f[6], c1 = f[7], n = (uint16_t)((len - FRAME_LEN_MGMT_MIN) / 2u), ng;

    s_mg.n = 0;
    if      ((c0 == 'I') && (c1 == 'D') && (n == 0u)) { ng = do_id(); }
    else if ((c0 == 'S') && (c1 == 'T') && (n == 0u)) { ng = do_st(); }
    else if ((c0 == 'P') && (c1 == 'G') && (n == 2u)) { ng = do_pg(arg(f, 0), arg(f, 1)); }
    else if ((c0 == 'P') && (c1 == 'I') && (n == 1u)) { ng = do_pi(arg(f, 0)); }
    else if ((c0 == 'P') && (c1 == 'R') && (n == 2u)) { ng = do_pr(arg(f, 0), arg(f, 1)); }
    else if ((c0 == 'I') && (c1 == 'O') && (n == 0u)) { ng = do_io(); }
    else if ((c0 == 'P') && (c1 == 'W') && (n == 3u)) { ng = do_pw(arg(f, 0), (int16_t)((arg(f, 1) << 8) | arg(f, 2))); }
    else if ((c0 == 'S') && (c1 == 'W') && (n == 1u)) { ng = do_sw(arg(f, 0)); }
    else if ((c0 == 'O') && (c1 == 'F') && (n == 3u)) { ng = do_of(arg(f, 0), arg(f, 1), arg(f, 2)); }
    else if ((c0 == 'O') && (c1 == 'C') && (n == 1u)) { ng = do_oc(arg(f, 0)); }
    else if ((c0 == 'R') && (c1 == 'B') && (n == 1u)) { ng = do_rb(arg(f, 0)); }
    else if ((c0 == 'T') && (c1 == 'A') && (n == 0u)) { ng = do_ta(); }
    else if ((c0 == 'T') && (c1 == 'K') && (n == 1u)) { ng = do_tk(arg(f, 0)); }
    else if ((c0 == 'T') && (c1 == 'X') && (n == 0u)) { ng = do_tx(); }
    else { ng = MGMT_NG_ARG; }                      /* 모르는 CMD·페이로드 길이 틀림 */

    if (ng != 0u) {
        s_mg.n = 0;
        put8(c0);
        put8(c1);
        put8(ng);
        c0 = 'N';
        c1 = 'G';
    }
    else if ((c1 >= 'A') && (c1 <= 'Z')) {
        c1 = (uint16_t)(c1 + ('a' - 'A'));
    }
    n = frame_build_m(s_mg.tx, f[3], c0, c1, s_mg.pl, s_mg.n);
    (void)link_send(s_mg.tx, n);                    /* 여유 없으면 버린다: 앱이 다시 묻는다 */
}

void mgmt_poll(void)
{
    uint16_t n;
    const uint16_t *m = frame_mgmt(&n);

    if (!tune_active()) { s_mg.tk = 0; }
    if (s_mg.tk != 0u) {
        if ((m != 0) && (m[6] == 'T')) { s_mg.tk = 1; }   /* 튜닝 명령(TA·TK·TX)만 잇는다: 다른 클라이언트의 ST 폴링 등은 아님 */
        else if (++s_mg.tk > TK_QUIET_TICKS) {             /* 끊김(FT-41): 키 입력 해제, 주행·시험 중이면 STOP 스위치 길 */
            s_mg.tk = 0;
            if (run_busy() || D.run_restart || tune_busy()) { run_remote_switch(RUN_SW_STOP); }   /* 시험 회 사이(서 있고 재출발 대기)도 */
        }
    }
    if (m != 0) {
        mgmt_handle(m, n);
        frame_mgmt_release();
    }
}
