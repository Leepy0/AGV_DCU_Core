/* mgmt.c - 관리 프로토콜('M'). 읽기 명령 ID ST PG PI PR IO, 나머지 CMD 는 'NG' 사유 7
 * 값의 출처는 FND 와 같다(ui.c 파라미터 화면·자동 표시). 바이트 순서: 2바이트 값은 상위 먼저 */
#include "agv/mgmt.h"
#include "agv/acs.h"
#include "agv/comm.h"
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/io.h"
#include "agv/ioport.h"
#include "agv/param.h"
#include "agv/seq.h"
#include "agv/tune.h"
#include "agv/ui.h"
#include "agv/version.h"

#define D agv_drive
#define P param_dv

#define PR_MAX 15u            /* 'PR' 한 번에 읽는 개수 */

typedef struct {
    uint16_t n;                               /* 응답 페이로드 바이트 수 */
    uint16_t pl[FRAME_MGMT_PAYLOAD_MAX];      /* 응답 페이로드 바이트 */
    uint16_t tx[FRAME_LEN_MGMT_MAX];          /* 응답 프레임 */
} mgmt_buf_t;

/* .ebss(RAML1) 여유가 적어 RAMM1(cmd 의 mgmt_ram)에 둔다. 처리마다 다시 채우므로 초기화가 필요 없다 */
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

static uint16_t do_io(void)
{
    put32(io_in_mask());
    put8((uint16_t)(io_in(IN_AMP_L_OVERLOAD) | (io_in(IN_AMP_R_OVERLOAD) << 1)));
    put32(io_out_mask());
    put8(D.sound_on ? 1u : 0u);
    put32(0);                                       /* 강제 마스크: 출력 시험('OF') 전에는 0 */
    put8(io_test_ext_board());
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

    if (m != 0) {
        mgmt_handle(m, n);
        frame_mgmt_release();
    }
}
