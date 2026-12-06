/* test_mgmt.c - 관리 프레임('M') 읽기 ID ST PG PI PR IO · 쓰기 PW SW OF OC RB · 튜닝 TA TK TX. hal/host 위에서 요청 → 10 ms 틱 → SCI-A 응답 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "agv/acs.h"
#include "agv/comm.h"
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/io.h"
#include "agv/ioport.h"
#include "agv/log.h"
#include "agv/mgmt.h"
#include "agv/param.h"
#include "agv/remote.h"
#include "agv/run.h"
#include "agv/seq.h"
#include "agv/site.h"
#include "agv/storage.h"
#include "agv/sys.h"
#include "agv/tune.h"
#include "agv/ui.h"
#include "agv/version.h"
#include "hal_host.h"

#define D agv_drive
#define P param_dv
#define AGV_ID 7
#define STR2(x) #x
#define STR(x)  STR2(x)

void site_register(void) { param_default_type(0); }
void site_manual(void) {}

static void tick(void)
{
    int i;
    for (i = 0; i < 5; i++) { sys_tick_2ms(); }
    sys_scan();
}
static void ticks(int n) { while (n-- > 0) { tick(); } }

static uint16_t s_ext_jumper;   /* 1 = 확장 보드 점퍼(입력 B b3) */

static void boot(void)
{
    host_reset();
    if (s_ext_jumper) { host.bus_in[BUS_IN_B] |= 0x08u; }
    memset(&D, 0, sizeof(D));
    sys_boot();
    if (param_get(P_AGV_ID) != AGV_ID) {
        param_store_set(&storage_queued);
        (void)param_set(P_AGV_ID, AGV_ID);
    }
    ticks(60);
    assert(sys_power_on());
}

static void feed_text(const char *body)     /* body = STX 다음 ~ BCC (정본 벡터 꼴) */
{
    size_t i;
    sys_scia_rx(FRAME_STX);
    for (i = 0; i < strlen(body); i++) { sys_scia_rx((uint16_t)(unsigned char)body[i]); }
    sys_scia_rx(FRAME_ETX);
}

/* 요청 보내기. agv = 호기 두 글자("07", "**"), pl = 페이로드 바이트 */
static void send_m(const char *agv, char msg, const char *cmd, const uint16_t *pl, uint16_t n)
{
    char b[96];
    uint16_t f[96], i, len;

    len = (uint16_t)sprintf(b, "M0%c%.2s%.2s%02X", msg, agv, cmd, (unsigned)n);
    for (i = 0; i < n; i++) { len = (uint16_t)(len + sprintf(b + len, "%02X", (unsigned)pl[i])); }
    for (i = 0; i < len; i++) { f[i] = (uint16_t)(unsigned char)b[i]; }
    len = (uint16_t)(len + sprintf(b + len, "%04X ", (unsigned)frame_crc16(f, len)));
    for (i = 0; i < len; i++) { f[i] = (uint16_t)(unsigned char)b[i]; }
    b[len] = (char)frame_checksum(f, len);
    b[len + 1] = 0;
    feed_text(b);
}

/* SCI-A 로 나간 'M' 응답 */
typedef struct { char msg, agv[3], cmd[3]; uint16_t n, pl[40]; } reply_t;

static int hexv(uint16_t c) { return (c <= '9') ? (int)(c - '0') : (int)(c - 'A' + 10); }

static int take_reply(reply_t *r)
{
    host_sci_t *a = &host.sci[HAL_SCI_A];
    uint16_t i, k, len;

    for (i = 0; i + 1u < a->tx_len; i++) {
        if ((a->tx[i] != FRAME_STX) || (a->tx[i + 1u] != 'M')) { continue; }
        r->n = (uint16_t)(hexv(a->tx[i + 8u]) * 16 + hexv(a->tx[i + 9u]));
        len = (uint16_t)(FRAME_LEN_MGMT_MIN + 2u * r->n);
        assert(i + len <= a->tx_len);
        assert(a->tx[i + len - 1u] == FRAME_ETX && a->tx[i + len - 3u] == ' ');
        assert(frame_checksum(&a->tx[i + 1u], (uint16_t)(len - 3u)) == a->tx[i + len - 2u]);
        assert((uint16_t)((hexv(a->tx[i + len - 7u]) << 12) | (hexv(a->tx[i + len - 6u]) << 8)
                          | (hexv(a->tx[i + len - 5u]) << 4) | hexv(a->tx[i + len - 4u]))
               == frame_crc16(&a->tx[i + 1u], (uint16_t)(len - 8u)));
        r->msg = (char)a->tx[i + 3u];
        r->agv[0] = (char)a->tx[i + 4u]; r->agv[1] = (char)a->tx[i + 5u]; r->agv[2] = 0;
        r->cmd[0] = (char)a->tx[i + 6u]; r->cmd[1] = (char)a->tx[i + 7u]; r->cmd[2] = 0;
        for (k = 0; k < r->n; k++) {
            r->pl[k] = (uint16_t)(hexv(a->tx[i + 10u + 2u * k]) * 16 + hexv(a->tx[i + 11u + 2u * k]));
        }
        a->tx_len = 0;
        return 1;
    }
    a->tx_len = 0;
    return 0;
}

/* 요청 하나 → 틱 → 응답. 응답이 없으면 0 */
static int ask(const char *agv, char msg, const char *cmd, const uint16_t *pl, uint16_t n, reply_t *r)
{
    host.sci[HAL_SCI_A].tx_len = 0;
    send_m(agv, msg, cmd, pl, n);
    tick();
    return take_reply(r);
}

static int16_t s16(const uint16_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static uint32_t u32(const uint16_t *p) { return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3]; }

static void ng_is(const reply_t *r, const char *cmd, uint16_t why)
{
    assert(strcmp(r->cmd, "NG") == 0 && r->n == 3u);
    assert(r->pl[0] == (uint16_t)cmd[0] && r->pl[1] == (uint16_t)cmd[1] && r->pl[2] == why);
}

/* ---- 시험 ---- */

/* 정본 벡터(tests/vectors/aft_frames.txt M_PR_11_1 → M_Pr_30) 그대로 */
static void test_vector(void)
{
    static const char want[] = "M0107Pr02001E200A 2";
    host_sci_t *a = &host.sci[HAL_SCI_A];
    uint16_t i, s = 0;

    boot();
    (void)param_set_ram(P_SPEED_JOG, 30);
    a->tx_len = 0;
    feed_text("M0107PR020B01F5B6 F");
    tick();
    while ((s + 1u < a->tx_len) && ((a->tx[s] != FRAME_STX) || (a->tx[s + 1u] != 'M'))) { s++; }
    assert(s + strlen(want) + 2u <= a->tx_len);
    for (i = 0; i < strlen(want); i++) { assert(a->tx[s + 1u + i] == (uint16_t)want[i]); }
    assert(a->tx[s + strlen(want) + 1u] == FRAME_ETX);
    printf("  vector PR → Pr ok\n");
}

/* ID: 내 호기와 와일드카드 '**' 둘 다, 다른 호기·다른 명령의 와일드카드는 무응답(FT-37) */
static void test_id(void)
{
    static const char ver[] = STR(AGV_CORE_VER);
    char want[16];
    reply_t r;
    uint32_t err;

    boot();
    sprintf(want, "v%d_%d_%d", AGV_CORE_VER_MAJOR, AGV_CORE_VER_MINOR, AGV_CORE_VER_PATCH);
    assert(strcmp(want, ver) == 0);                     /* 숫자 버전이 AGV_CORE_VER 와 같다 */

    assert(ask("07", '3', "ID", 0, 0, &r));
    assert(r.msg == '3' && strcmp(r.agv, "07") == 0 && strcmp(r.cmd, "Id") == 0 && r.n == 10u);
    assert(r.pl[0] == AGV_CORE_VER_MAJOR && r.pl[1] == AGV_CORE_VER_MINOR && r.pl[2] == AGV_CORE_VER_PATCH);
    assert(r.pl[3] == MGMT_SPEC_VERSION);
    assert(r.pl[4] == (AGV_DEV_TESTS ? 1u : 0u));
    assert(s16(&r.pl[5]) == param_get(P_VERSION));
    assert(r.pl[7] == seq_profile());
    assert(r.pl[8] == 16u);                             /* 가이드 16칸(응답 전) */
    assert(r.pl[9] == AGV_ID);

    assert(ask("**", 'A', "ID", 0, 0, &r));
    assert(r.msg == 'A' && strcmp(r.agv, "07") == 0 && strcmp(r.cmd, "Id") == 0 && r.pl[9] == AGV_ID);
    host.sci[HAL_SCI_A].tx_len = 0;
    feed_text("M01**ID002CF8 2");                       /* 계획서 4.6절 와일드카드 벡터(앱과 같은 문자열) */
    tick();
    assert(take_reply(&r) && r.msg == '1' && strcmp(r.cmd, "Id") == 0);

    err = frame_stat()->m_err;
    assert(!ask("08", '4', "ID", 0, 0, &r));            /* 다른 호기 */
    assert(!ask("**", '5', "ST", 0, 0, &r));   /* 와일드카드는 ID 만 */
    assert(!ask("*7", '6', "ID", 0, 0, &r));
    assert(frame_stat()->m_err == err + 3u);

    {   /* ID 에 페이로드 → 거부 */
        static const uint16_t x[1] = { 1 };
        assert(ask("07", '7', "ID", x, 1, &r));
        ng_is(&r, "ID", MGMT_NG_ARG);
    }
    assert(ask("07", '8', "ZZ", 0, 0, &r));
    ng_is(&r, "ZZ", MGMT_NG_ARG);
    printf("  ID · wildcard · NG ok\n");
}

static int has(const uint16_t *v, uint16_t n, uint16_t x)
{
    uint16_t i;
    for (i = 0; i < n; i++) { if (v[i] == x) { return 1; } }
    return 0;
}

/* PG: FND 묶음 순서 그대로, 메뉴 제외 8개 없음, 숨김 3개는 숨김 포함일 때만, 램프 셋은 LO 켜졌을 때만 */
static void test_pg(void)
{
    static const uint16_t g3[] = { P_AGV_ID, P_WHEEL_DIA_MM, P_WHEEL_BASE_MM, P_GEAR_RATIO, P_AGV_TYPE,
                                   P_STEER_KP, P_STEER_KI, P_SPEED_FF };
    static const uint16_t gone[] = { P_STATION_NO, P_SWITCH_START_NUM, P_TAG_TYPE, P_CROSS_MODE,
                                     P_TAG_DIGITS, P_GUIDE_CURVE_DETECT, P_BRANCH_MODE, P_OPT_FLAGS };
    static const uint16_t hid[] = { P_AUTO_DRIVE_MODE, P_STEER_RPM_OFFSET, P_LEGACY_QUIRKS };
    uint16_t all[128], n_all, g, h, i, lamp;
    reply_t r;

    boot();
    for (lamp = 0; lamp < 2u; lamp++) {
        (void)param_set_ram(P_LAMP_EXT_USE, (int16_t)lamp);
        for (h = 0; h < 2u; h++) {
            n_all = 0;
            for (g = 1; g <= UI_GROUP_COUNT; g++) {
                uint16_t pl[2];
                pl[0] = g; pl[1] = h;
                assert(ask("07", '1', "PG", pl, 2, &r));
                assert(strcmp(r.cmd, "Pg") == 0 && r.n == r.pl[0] + 1u);
                if (g == UI_GROUP_CAR) {
                    assert(r.pl[0] == sizeof(g3) / sizeof(g3[0]));
                    for (i = 0; i < r.pl[0]; i++) { assert(r.pl[1u + i] == g3[i]); }
                }
#if AGV_DEV_TESTS
                if (g == UI_GROUP_SPEED) { assert(r.pl[1] == P_DEV_TEST); }   /* FND 와 같이 1 묶음 첫 칸 */
#endif
                for (i = 0; i < r.pl[0]; i++) {
                    assert(!has(all, n_all, r.pl[1u + i]));
                    all[n_all++] = r.pl[1u + i];
                }
            }
            for (i = 0; i < sizeof(gone) / sizeof(gone[0]); i++) { assert(!has(all, n_all, gone[i])); }
            for (i = 0; i < sizeof(hid) / sizeof(hid[0]); i++) { assert(has(all, n_all, hid[i]) == (int)h); }
            for (i = UI_PARA_LAMP_FIRST; i <= UI_PARA_LAMP_LAST; i++) { assert(has(all, n_all, i) == (int)lamp); }
        }
    }
    {
        uint16_t pl[2] = { 0, 0 };
        assert(ask("07", '2', "PG", pl, 2, &r)); ng_is(&r, "PG", MGMT_NG_ARG);
        pl[0] = 6;
        assert(ask("07", '2', "PG", pl, 2, &r)); ng_is(&r, "PG", MGMT_NG_ARG);
        assert(ask("07", '2', "PG", pl, 1, &r)); ng_is(&r, "PG", MGMT_NG_ARG);
    }
    printf("  PG ok\n");
}

/* PI: 메뉴 전 번호(숨김·램프 포함)의 이름·자릿수·한계·기본값·지금 값이 FND 출처와 같다 */
static void test_pi(void)
{
    uint16_t nums[128], n = 0, g, i;
    reply_t r;

    boot();
    (void)param_set_ram(P_LAMP_EXT_USE, 1);
    ui_lamp_ext_set(1, 12);
    for (g = 1; g <= UI_GROUP_COUNT; g++) { n = (uint16_t)(n + ui_menu_group(g, 1, &nums[n], 64)); }
    assert(n > 40u);
    for (i = 0; i < n; i++) {
        uint16_t pl[1], idx = nums[i], dig;
        char c3[3];
        int16_t lo, up;
        pl[0] = idx;
        assert(ask("07", 'B', "PI", pl, 1, &r));
        assert(strcmp(r.cmd, "Pi") == 0 && r.n == 13u);
        dig = ui_param_label(idx, c3);
        assert(r.pl[0] == (uint16_t)c3[0] && r.pl[1] == (uint16_t)c3[1] && r.pl[2] == (uint16_t)c3[2]);
        assert(c3[0] != ' ');
        assert(r.pl[3] == dig);
        ui_param_limits(idx, &lo, &up);
        assert(s16(&r.pl[4]) == lo && s16(&r.pl[6]) == up);
        assert(s16(&r.pl[8]) == param_default_value(idx));
        assert(s16(&r.pl[10]) == ui_param_value(idx));
        assert(r.pl[12] == (uint16_t)((ui_param_editable(idx) ? 0u : 1u) | (((lo > 10000) || (up > 10000)) ? 2u : 0u)));
    }
    {   /* 개별 값 */
        uint16_t pl[1];
        pl[0] = P_BUMPER_USE;                                /* BPS: 자리별 한계 10000~10055 */
        assert(ask("07", 'C', "PI", pl, 1, &r));
        assert(r.pl[0] == 'B' && r.pl[1] == 'P' && r.pl[2] == 'S' && r.pl[3] == 2u);
        assert(s16(&r.pl[4]) == 10000 && s16(&r.pl[6]) == 10055 && s16(&r.pl[8]) == 11 && r.pl[12] == 2u);
        pl[0] = P_VERSION;                                   /* V_: 읽기 전용 */
        assert(ask("07", 'C', "PI", pl, 1, &r));
        assert(r.pl[0] == 'V' && (r.pl[12] & 1u));
        pl[0] = UI_PARA_LAMP_FIRST + 1u;                     /* 램프 R: 0~36, 지금 값 12 */
        assert(ask("07", 'C', "PI", pl, 1, &r));
        assert(r.pl[0] == 'R' && r.pl[1] == ' ' && r.pl[3] == 2u && s16(&r.pl[4]) == 0 && s16(&r.pl[6]) == 36);
        assert(s16(&r.pl[8]) == 0 && s16(&r.pl[10]) == 12 && r.pl[12] == 0u);
        pl[0] = P_AGV_TYPE;                                  /* AT: 기본값은 사이트가 준 값 */
        assert(ask("07", 'C', "PI", pl, 1, &r));
        assert(s16(&r.pl[8]) == 0);
        pl[0] = 0;
        assert(ask("07", 'D', "PI", pl, 1, &r)); ng_is(&r, "PI", MGMT_NG_ARG);
        pl[0] = 200;
        assert(ask("07", 'D', "PI", pl, 1, &r)); ng_is(&r, "PI", MGMT_NG_ARG);
        pl[0] = 59;                                          /* 개발 이미지 TST, 현장 이미지 빈 번호 */
        assert(ask("07", 'D', "PI", pl, 1, &r));
#if AGV_DEV_TESTS
        assert(strcmp(r.cmd, "Pi") == 0 && r.pl[0] == 'T' && r.pl[1] == 'S' && r.pl[2] == 'T');
#else
        ng_is(&r, "PI", MGMT_NG_ARG);
#endif
    }
    printf("  PI ok (%u numbers)\n", (unsigned)n);
}

static void test_pr(void)
{
    uint16_t pl[2], i;
    reply_t r;

    boot();
    (void)param_set_ram(P_SPEED_HIGH, 41);
    (void)param_set_ram(P_BAT_OFFSET_DV, -3);
    pl[0] = 1; pl[1] = 15;
    assert(ask("07", '9', "PR", pl, 2, &r));
    assert(strcmp(r.cmd, "Pr") == 0 && r.n == 30u);
    for (i = 0; i < 15u; i++) { assert(s16(&r.pl[2u * i]) == param_get(1u + i)); }
    assert(s16(&r.pl[0]) == 41 && s16(&r.pl[2u * (P_BAT_OFFSET_DV - 1)]) == -3);
    ui_lamp_ext_set(2, 5);
    pl[0] = UI_PARA_LAMP_FIRST; pl[1] = 3;
    assert(ask("07", '9', "PR", pl, 2, &r));
    assert(r.n == 6u && s16(&r.pl[4]) == 5);
    pl[0] = 1; pl[1] = 0;
    assert(ask("07", '9', "PR", pl, 2, &r)); ng_is(&r, "PR", MGMT_NG_ARG);
    pl[1] = 16;
    assert(ask("07", '9', "PR", pl, 2, &r)); ng_is(&r, "PR", MGMT_NG_ARG);
    pl[0] = 250; pl[1] = 10;                                 /* 255 를 넘는다 */
    assert(ask("07", '9', "PR", pl, 2, &r)); ng_is(&r, "PR", MGMT_NG_ARG);
    printf("  PR ok\n");
}

static void test_io(void)
{
    reply_t r;

    boot();
    io_out(OUT_LAMP_Y, 1);
    io_out(OUT_EXT_3, 1);
    assert(ask("07", 'E', "IO", 0, 0, &r));
    assert(strcmp(r.cmd, "Io") == 0 && r.n == 15u);
    assert(u32(&r.pl[0]) == io_in_mask());
    assert(r.pl[4] == (uint16_t)(io_in(IN_AMP_L_OVERLOAD) | (io_in(IN_AMP_R_OVERLOAD) << 1)));
    assert(u32(&r.pl[5]) == io_out_mask());
    assert(r.pl[9] == (D.sound_on ? 1u : 0u));
    assert(u32(&r.pl[10]) == 0u);                            /* 강제 마스크: 출력 시험 전 0 */
    assert(r.pl[14] == io_test_ext_board());
    printf("  IO ok\n");
}

static void stopping(void)
{
    D.flag_stopping = 1;
    D.stop_pulses = (int16_t)(P.one_length_pulse * 1234.0f);   /* 약 123 cm */
}

/* ST 29바이트: 순서·출처 (AFT 계획서 4.7절) */
static void test_st(void)
{
    reply_t r;
    uint16_t i;

    boot();
    (void)acs_station_push(12);
    for (i = 0; i < 4u; i++) { comm_tag_restore(i, 'T', (int16_t)(100 + i)); }
    assert(ask("07", 'F', "ST", 0, 0, &r));
    assert(strcmp(r.cmd, "St") == 0 && r.n == 29u);
    assert(r.pl[0] == 0u);                                   /* 자동 */
    assert(r.pl[1] == (uint16_t)((D.flag_run ? 1u : 0u) | (D.flag_stopping ? 2u : 0u) | (D.estop ? 8u : 0u)
                                 | (D.obs_f ? 16u : 0u) | (D.obs_b ? 32u : 0u) | (D.stop_sw ? 64u : 0u)
                                 | (param_profile_empty() ? 128u : 0u)));
    assert(r.pl[2] == 0u);                                   /* 시퀀스 없음 */
    assert(s16(&r.pl[3]) == 0);                              /* 서 있다 */
    assert(r.pl[5] == (uint16_t)param_active(P_SPEED_HIGH));
    assert(s16(&r.pl[6]) == D.system_err && s16(&r.pl[8]) == D.stop_err && s16(&r.pl[10]) == D.action_err);
    assert(s16(&r.pl[12]) == 12);                            /* 스테이션 큐 첫 칸 */
    assert(s16(&r.pl[14]) == 0);                             /* 태그 수: 출처 없음, 0 */
    assert(s16(&r.pl[16]) == param_get(P_BAT_DV) && r.pl[18] == (uint16_t)param_get(P_BAT_PERCENT));
    assert(s16(&r.pl[19]) == 0);                             /* 정지 진행 없음 */
    for (i = 0; i < 4u; i++) { assert(s16(&r.pl[21u + 2u * i]) == 100 + (int16_t)i); }

    acs_station_reset();
    sys_host_mid = stopping;                                 /* 서 있는 차는 틱마다 정지 표시를 지운다: 틱 안에서 다시 건다 */
    assert(ask("07", 'F', "ST", 0, 0, &r));
    sys_host_mid = 0;
    assert(s16(&r.pl[12]) == 0);                             /* 큐 빔 = 0 */
    assert(r.pl[1] & 2u);
    assert(s16(&r.pl[19]) >= 122 && s16(&r.pl[19]) <= 123);
    printf("  ST ok\n");
}


/* ---- 쓰기 ---- */

#define RAW_START 0x04      /* 입력 A, 저활성 */
#define RAW_STOP  0x08

static void raw_a(uint16_t clear_bits, uint16_t set_bits)
{
    host.bus_in[BUS_IN_A] = (uint16_t)((host.bus_in[BUS_IN_A] & ~clear_bits) | set_bits);
}
static void press(uint16_t bit) { raw_a(bit, 0); ticks(2); raw_a(0, bit); ticks(2); }   /* 본체 START·STOP */
static void key(uint16_t code) { host.key = code; ticks(10); host.key = 0; ticks(10); }
static void key_jog(void)  { key(KEY_MODE); assert(D.ui_mode == UI_JOG); }
static void key_auto(void) { key(KEY_MODE); key(KEY_MODE); assert(D.ui_mode == UI_AUTO); }
static void jog_keys(uint16_t bits) { host.bus_in[BUS_IN_B] = (uint16_t)((host.bus_in[BUS_IN_B] & 0x0Fu) | (bits << 4)); }

/* 쓰기 시험용 부팅: 링크 WiFi, 저전압 없음, 확장 보드 있음 */
static void boot_w(void)
{
    s_ext_jumper = 1;
    boot();
    s_ext_jumper = 0;
    host.adc = 3000u << 4;
    ticks(10);
    (void)param_set_ram(P_COMM_LINK, 1);
    D.system_err = D.stop_err = 0;
    ticks(2);
    assert((D.system_err == 0) && (D.stop_err == 0) && run_is_idle());
}

static void ok_is(const reply_t *r, const char *cmd, uint16_t n)
{
    assert(strcmp(r->cmd, cmd) == 0 && r->n == n && r->pl[0] == 0u);
}

static int pw(uint16_t idx, int16_t v, reply_t *r)
{
    uint16_t pl[3];
    pl[0] = idx; pl[1] = (uint16_t)v >> 8 & 0xFFu; pl[2] = (uint16_t)v & 0xFFu;
    return ask("07", '2', "PW", pl, 3, r);
}
static int one(const char *cmd, uint16_t a, reply_t *r) { uint16_t pl[1]; pl[0] = a; return ask("07", '3', cmd, pl, 1, r); }
static int of(uint16_t id, uint16_t on, uint16_t hold, reply_t *r)
{
    uint16_t pl[3];
    pl[0] = id; pl[1] = on; pl[2] = hold;
    return ask("07", '4', "OF", pl, 3, r);
}

static void last_log(char c0, char c1)
{
    log_rec_t g;
    assert(log_read(0, &g) && g.code == LOG_MGMT_WRITE && g.a == (int16_t)((c0 << 8) | c1));
}

static void flush_ee(void) { int k; for (k = 0; k < 200 && storage_pending(); k++) { tick(); } assert(!storage_pending()); }

/* PW: 정본 벡터, 한계·자리별 한계, LOS 자름, 램프 KEEP, INT 77, TFB 후처리, 상태 거부 */
static void test_pw(void)
{
    static const char want[] = "M0207Pw03000032A43F 3";
    host_sci_t *a = &host.sci[HAL_SCI_A];
    uint16_t i, s = 0;
    reply_t r;

    boot_w();
    a->tx_len = 0;
    feed_text("M0207PW03010032A992 B");                 /* 1번(DRS) = 50 */
    tick();
    while ((s + 1u < a->tx_len) && ((a->tx[s] != FRAME_STX) || (a->tx[s + 1u] != 'M'))) { s++; }
    assert(s + strlen(want) + 2u <= a->tx_len);
    for (i = 0; i < strlen(want); i++) { assert(a->tx[s + 1u + i] == (uint16_t)want[i]); }
    assert(param_get(P_SPEED_HIGH) == 50);
    last_log('P', 'W');
    flush_ee();
    assert(host.ee[P_SPEED_HIGH] == 50u);              /* EEPROM 저장(FND commit 과 같은 param_set) */

    assert(pw(P_SPEED_HIGH, 61, &r)); ng_is(&r, "PW", MGMT_NG_LIMIT);
    assert(param_get(P_SPEED_HIGH) == 50);
    assert(pw(P_BUMPER_USE, 56, &r)); ng_is(&r, "PW", MGMT_NG_LIMIT);      /* 자리별 한계 10000~10055 */
    assert(pw(P_BUMPER_USE, 155, &r)); ng_is(&r, "PW", MGMT_NG_LIMIT);     /* FND 자릿수 밖 */
    assert(pw(P_BUMPER_USE, -5, &r)); ng_is(&r, "PW", MGMT_NG_LIMIT);
    assert(pw(P_BUMPER_USE, 55, &r)); ok_is(&r, "Pw", 3); assert(s16(&r.pl[1]) == 55);
    assert(pw(P_SPEED_LOW, 55, &r)); ok_is(&r, "Pw", 3); assert(s16(&r.pl[1]) == 50);   /* LOS ≤ DRS 로 잘린 값 */

    (void)param_set_ram(P_LAMP_EXT_USE, 1);            /* 램프 R = 12: KEEP 영역 */
    assert(pw(UI_PARA_LAMP_FIRST + 1u, 12, &r)); ok_is(&r, "Pw", 3); assert(s16(&r.pl[1]) == 12);
    assert(ui_lamp_ext(1) == 12);
    flush_ee();
    assert(host.ee[KEEP_LAMP_EXT0 + 1] == 12u);
    assert(pw(UI_PARA_LAMP_FIRST + 1u, 37, &r)); ng_is(&r, "PW", MGMT_NG_LIMIT);

    assert(pw(P_VERSION, 1, &r)); ng_is(&r, "PW", MGMT_NG_ARG);           /* 읽기 전용 */
    assert(pw(0, 1, &r)); ng_is(&r, "PW", MGMT_NG_ARG);
    assert(pw(200, 1, &r)); ng_is(&r, "PW", MGMT_NG_ARG);
    { uint16_t pl[2] = { 1, 50 }; assert(ask("07", '2', "PW", pl, 2, &r)); ng_is(&r, "PW", MGMT_NG_ARG); }

    run_relay(1, 0);                                    /* TFB 방향 자리 0 → 전진 릴레이(FND commit 과 같다) */
    assert(D.backward == 1);
    assert(pw(P_TURN_FORBACK, 10, &r)); ok_is(&r, "Pw", 3);
    assert(D.backward == 0);

    assert(pw(P_PARA_INIT, 5, &r)); ng_is(&r, "PW", MGMT_NG_LIMIT);
    assert(param_get(P_SPEED_HIGH) == 50);
    assert(pw(P_PARA_INIT, 77, &r)); ok_is(&r, "Pw", 3);                  /* 기본값 */
    assert(param_get(P_SPEED_HIGH) == param_default_value(P_SPEED_HIGH));
    (void)param_set_ram(P_AGV_ID, AGV_ID);
    (void)param_set_ram(P_COMM_LINK, 1);

    key_jog();                                          /* 수동 정지: 허용 */
    assert(pw(P_SPEED_HIGH, 40, &r)); ok_is(&r, "Pw", 3);
    key_auto();

    (void)param_set_ram(P_COMM_LINK, 0);
    assert(pw(P_SPEED_HIGH, 41, &r)); ng_is(&r, "PW", MGMT_NG_LINK);
    (void)param_set_ram(P_COMM_LINK, 1);

    press(RAW_START);                                   /* 주행 준비: 거부 */
    assert(D.flag_ready == 1);
    assert(pw(P_SPEED_HIGH, 41, &r)); ng_is(&r, "PW", MGMT_NG_RUNNING);
    press(RAW_STOP);
    ticks(50);
    D.stop_err = ERR_PARAM_LIMIT;                       /* 오류 중: 거부 */
    assert(pw(P_SPEED_HIGH, 41, &r)); ng_is(&r, "PW", MGMT_NG_SAFETY);
    assert(param_get(P_SPEED_HIGH) == 40);
    printf("  PW ok\n");
}

/* SW: 본체 스위치와 같은 경로(5틱 누름 → 놓는 순간 에지), 정지는 모든 모드·링크 */
static void test_sw(void)
{
    reply_t r;
    int k;

    boot_w();
    assert(one("SW", 1, &r)); ok_is(&r, "Sw", 1);
    last_log('S', 'W');
    for (k = 0; k < 5; k++) { assert(D.flag_ready == 0); tick(); }   /* 누르는 동안 */
    tick();
    assert(D.flag_ready == 1 && D.control == RUN_READY);             /* 놓는 순간 start_run */
    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_RUNNING);
    assert(one("SW", 3, &r)); ok_is(&r, "Sw", 1);                     /* 서 있다: 해제 허용 */

    (void)param_set_ram(P_COMM_LINK, 0);                              /* 정지: 링크 무관 */
    assert(one("SW", 2, &r)); ok_is(&r, "Sw", 1);
    tick();
    assert(D.stop_sw == 1 && D.flag_stopping == 1);                  /* stop_switch 경로 */
    ticks(5);
    assert(D.stop_sw == 0);
    ticks(50);
    assert(run_is_idle());
    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_LINK);
    assert(one("SW", 3, &r)); ng_is(&r, "SW", MGMT_NG_LINK);
    (void)param_set_ram(P_COMM_LINK, 1);

    D.stop_err = ERR_PARAM_LIMIT;                                     /* 오류 해제 */
    tick();
    assert(D.stop_err == ERR_PARAM_LIMIT);
    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_SAFETY);
    assert(one("SW", 3, &r)); ok_is(&r, "Sw", 1);
    ticks(2);
    assert(D.stop_err == 0);

    key_jog();
    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_MODE);          /* 시작은 자동만 */
    assert(one("SW", 2, &r)); ok_is(&r, "Sw", 1);                     /* 정지는 어느 모드든 */
    ticks(10);
    key_auto();
    assert(one("SW", 0, &r)); ng_is(&r, "SW", MGMT_NG_ARG);
    assert(one("SW", 4, &r)); ng_is(&r, "SW", MGMT_NG_ARG);
    printf("  SW ok\n");
}

static uint32_t io_out_field(void) { reply_t r; assert(ask("07", 'E', "IO", 0, 0, &r) && r.n == 15u); return u32(&r.pl[5]); }
static uint32_t io_force_field(void) { reply_t r; assert(ask("07", 'E', "IO", 0, 0, &r) && r.n == 15u); return u32(&r.pl[10]); }

/* OF·OC: 강제 = io_write 덮어쓰기, 유지 만료·OC 뒤 논리 값 복귀, 시험 중 시작 금지(FT-39) */
static void test_of(void)
{
    reply_t r;
    uint16_t lamp_y = 1u << (OUT_LAMP_Y - OUT_LAMP_G);   /* 램프 바이트, 저활성 */
    uint32_t k0;

    boot_w();
    io_out(OUT_EXT_3, 1);                               /* 논리 켬 → 시험 0 → 해제 뒤 다시 켬 */
    assert(of(OUT_EXT_3, 0, 100, &r)); ok_is(&r, "Of", 1);
    last_log('O', 'F');
    assert(io_force_field() == (1UL << OUT_EXT_3));
    assert((io_out_field() & (1UL << OUT_EXT_3)) == 0u);
    assert(io_out_mask() & (1UL << OUT_EXT_3));         /* 논리 값은 그대로 */

    assert(of(OUT_LAMP_Y, 1, 10, &r)); ok_is(&r, "Of", 1);   /* 1 s */
    assert((host.bus_out[BUS_LAMP] & lamp_y) == 0u);   /* 켜짐 = 0 */
    ticks(96);
    assert(io_force_field() & (1UL << OUT_LAMP_Y));
    ticks(3);
    assert(!(io_force_field() & (1UL << OUT_LAMP_Y)));  /* 100 틱 뒤 자동 해제 */
    assert(host.bus_out[BUS_LAMP] & lamp_y);
    assert(io_force_field() == (1UL << OUT_EXT_3));

    assert(of(IO_FORCE_SOUND, 1, 5, &r)); ok_is(&r, "Of", 1);   /* 멜로디: 마스크 b31 */
    assert(host.sound == 1u);
    { reply_t q; assert(ask("07", 'E', "IO", 0, 0, &q) && q.pl[9] == 1u && (u32(&q.pl[10]) & 0x80000000UL)); }
    assert(one("OC", IO_FORCE_SOUND, &r)); ok_is(&r, "Oc", 1);
    assert(host.sound == 0u);

    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_MODE);  /* 시험 중 시작 금지 */
    press(RAW_START);
    ticks(3);
    assert(D.flag_ready == 0);
    key_jog();
    jog_keys(0xEu);                                     /* 조그 전진 키 */
    ticks(10);
    assert(D.vin_out == 0);
    jog_keys(0xFu);
    ticks(10);
    key_auto();

    (void)param_set_ram(P_COMM_LINK, 0);
    assert(of(OUT_EXT_1, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_LINK);
    assert(one("OC", IO_FORCE_ALL, &r)); ok_is(&r, "Oc", 1);   /* 해제는 늘 */
    (void)param_set_ram(P_COMM_LINK, 1);
    assert(io_force_field() == 0u);
    assert(io_out_field() & (1UL << OUT_EXT_3));       /* 논리 값 복귀 */

    assert(of(32, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);     /* 앰프 */
    assert(of(25, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(of(OUT_BRAKE_1, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);   /* 핀 없음(ioport.h) */
    assert(of(OUT_BRAKE_2, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(io_force_field() == 0u);
    assert(of(OUT_EXT_1, 2, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(of(OUT_EXT_1, 1, 0, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(of(OUT_EXT_1, 1, 101, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(one("OC", 25, &r)); ng_is(&r, "OC", MGMT_NG_ARG);

    press(RAW_START);                                   /* 주행 준비 중 거부 */
    assert(D.flag_ready == 1);
    assert(of(OUT_EXT_1, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_RUNNING);
    press(RAW_STOP);
    ticks(50);
    k0 = io_force_field();
    assert(k0 == 0u);
    assert(of(OUT_EXT_1, 1, 100, &r)); ok_is(&r, "Of", 1);   /* 본체 STOP = 시험도 끝 */
    press(RAW_STOP);
    assert(io_force_field() == 0u);
    assert(of(OUT_EXT_1, 1, 100, &r)); ok_is(&r, "Of", 1);   /* 관리 SW 2 도 같다 */
    assert(one("SW", 2, &r)); ok_is(&r, "Sw", 1);
    tick();
    assert(io_force_field() == 0u);

    boot();                                             /* 확장 보드 없음: 확장 출력 0~15 대상 아님 */
    host.adc = 3000u << 4;
    ticks(10);
    (void)param_set_ram(P_COMM_LINK, 1);
    D.system_err = D.stop_err = 0;
    ticks(2);
    assert(!io_test_ext_board());
    assert(of(OUT_EXT_1, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(of(OUT_EXT_16, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_ARG);
    assert(of(OUT_LAMP_Y, 1, 10, &r)); ok_is(&r, "Of", 1);
    assert(of(OUT_BUZZER, 1, 10, &r)); ok_is(&r, "Of", 1);
    assert(io_force_field() == ((1UL << OUT_LAMP_Y) | (1UL << OUT_BUZZER)));
    printf("  OF · OC ok\n");
}

static void moving(void) { D.vin_out = 30; }

/* RB: 응답 뒤 워치독 먹이 끊기 */
static void test_rb(void)
{
    reply_t r;
    uint32_t k;

    boot_w();
    assert(one("RB", 0, &r)); ng_is(&r, "RB", MGMT_NG_ARG);
    (void)param_set_ram(P_COMM_LINK, 0);
    assert(one("RB", 0xA5, &r)); ng_is(&r, "RB", MGMT_NG_LINK);
    (void)param_set_ram(P_COMM_LINK, 1);
    sys_host_mid = moving;
    assert(one("RB", 0xA5, &r)); ng_is(&r, "RB", MGMT_NG_RUNNING);
    sys_host_mid = 0;
    ticks(5);
    D.stop_err = ERR_PARAM_LIMIT;                       /* 오류로 서 있어도 허용 */
    k = host.wdog_kicks;
    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);
    last_log('R', 'B');
    ticks(10);
    assert(host.wdog_kicks > k);                        /* 응답을 내보내는 동안은 먹인다 */
    ticks(20);
    k = host.wdog_kicks;
    ticks(20);
    assert(host.wdog_kicks == k);
    printf("  RB ok\n");
}

static uint16_t hexc(uint16_t v) { return (uint16_t)((v < 10u) ? ('0' + v) : ('A' + v - 10u)); }

/* 'J' 요청 하나(sub E·D) 보내고 한 틱 */
static void j(char sub, int l, int r)
{
    static char msg = '0';
    char b[48];
    uint16_t f[20], crc;
    int i;

    msg = (char)((msg == '9') ? 'A' : ((msg == 'F') || (msg == '0')) ? '1' : (msg + 1));
    if (sub == 'D') { sprintf(b, "J0%c%02dD%c%03d%c%03d0", msg, AGV_ID, (l < 0) ? '-' : '+', (l < 0) ? -l : l, (r < 0) ? '-' : '+', (r < 0) ? -r : r); }
    else            { sprintf(b, "J0%c%02d%c000000000", msg, AGV_ID, sub); }
    f[0] = FRAME_STX;
    for (i = 0; i < 15; i++) { f[1 + i] = (uint16_t)b[i]; }
    crc = frame_crc8(&f[1], 15);
    f[16] = hexc((uint16_t)(crc >> 4));
    f[17] = hexc((uint16_t)(crc & 15u));
    f[18] = frame_checksum(&f[1], 17);
    f[19] = FRAME_ETX;
    for (i = 0; i < 20; i++) { sys_scia_rx(f[i]); }
    tick();
}

/* RB 수락 조건 = run_busy(출발 준비·대기 포함). 예약 뒤 출발·원격 진입·원격 주행·조그·ACS 출발 금지 */
static void test_rb_hold(void)
{
    reply_t r;
    int k;

    boot_w();
    press(RAW_START);                                   /* 출발 준비(아직 안 움직임): 거부 */
    assert(D.flag_ready == 1 && D.vin_out == 0);
    assert(one("RB", 0xA5, &r)); ng_is(&r, "RB", MGMT_NG_RUNNING);
    press(RAW_STOP);
    ticks(50);
    assert(run_is_idle() && !run_busy());

    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);
    assert(run_busy());
    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);    /* 다시 RB: 같은 예약(응답 잃은 재전송) */
    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_RUNNING);
    assert(pw(P_SPEED_HIGH, 40, &r)); ng_is(&r, "PW", MGMT_NG_RUNNING);
    press(RAW_START);                                   /* 본체 START */
    ticks(3);
    assert(D.flag_ready == 0);
    D.run_restart = 1;                                  /* ACS 출발 */
    ticks(2);
    assert(D.flag_ready == 0 && D.run_restart == 0);
    j('E', 0, 0);
    assert(!remote_active());
    key_jog();                                          /* 본체 조그 키 */
    jog_keys(0xEu);
    ticks(10);
    assert(D.vin_out == 0);
    jog_keys(0xFu);

    boot_w();                                           /* 원격 정지 중 RB: 원격 주행 지령 무시 */
    j('E', 0, 0);
    assert(remote_active());
    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);
    for (k = 0; k < 10; k++) { j('D', 100, 100); }
    assert(D.remote_rpm[0] == 0 && D.remote_rpm[1] == 0 && D.vin_out == 0);

    boot_w();                                           /* 튜닝 중: 서 있으면 허용(끝 = 재부팅, FT-41) */
    tune_arm();
    ticks(2);
    assert(tune_active());
    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);
    printf("  RB hold ok\n");
}

/* 수동 모드 PW TFB(방향 자리 0) → 전진 릴레이 KEEP. 자동 대기 없이 RB 해도 EEPROM 에 남는다 */
static void test_rb_keep(void)
{
    reply_t r;

    boot_w();
    run_relay(1, 1);                                    /* 자동 대기: keep_sync 가 후진을 저장 */
    flush_ee();
    ticks(2);
    flush_ee();
    assert(host.ee[KEEP_BACKWARD] == 1u);
    key_jog();
    assert(pw(P_TURN_FORBACK, 10, &r)); ok_is(&r, "Pw", 3);
    assert(D.backward == 0 && P.forback_mode == 0);
    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);
    flush_ee();
    assert(host.ee[KEEP_BACKWARD] == 0u);               /* 재부팅 뒤 run_boot_restore 가 전진 */
    printf("  RB keep ok\n");
}

/* 출력 시험 중 자동 대기의 회전·이동 출발 보류(FT-39). 해제 뒤 이어 간다 */
static void test_of_hold(void)
{
    reply_t r;

    boot_w();
    assert(of(OUT_LAMP_Y, 1, 100, &r)); ok_is(&r, "Of", 1);
    D.turn_motion = 1;                                  /* 태그 회전 예약 */
    D.turn_pulses = 100;
    ticks(3);
    assert(D.flag_turn == 0 && D.control != RUN_TURN && D.vin_out == 0);
    assert(of(OUT_LAMP_Y, 1, 100, &r)); ok_is(&r, "Of", 1);   /* 시험 이어 가기 */
    assert(one("OC", IO_FORCE_ALL, &r)); ok_is(&r, "Oc", 1);
    ticks(2);
    assert(D.flag_turn == 1 && D.control == RUN_TURN);

    boot_w();
    assert(of(OUT_LAMP_Y, 1, 100, &r)); ok_is(&r, "Of", 1);
    D.move_on = 1;                                      /* 시퀀스 이동 */
    D.move_pulses = 100;
    ticks(3);
    assert(D.flag_ready == 0 && D.flag_run == 0);
    printf("  OF hold ok\n");
}

/* 원격 SW 2 연속(정지 버튼 반복)은 STOP 길게 누름(스테이션 큐 지움)이 아니다. 본체 STOP 3 s 는 그대로 */
static void test_sw_stop_hold(void)
{
    reply_t r;
    int k;

    boot_w();
    acs_station_set(0, 12, 1);
    for (k = 0; k < 90; k++) { assert(one("SW", 2, &r)); ok_is(&r, "Sw", 1); ticks(3); }   /* 40 ms 간격 3.6 s */
    assert(acs_station_get(0) == 12);
    raw_a(RAW_STOP, 0);
    ticks(310);
    raw_a(0, RAW_STOP);
    ticks(2);
    assert(acs_station_count() == 0u);
    printf("  SW stop hold ok\n");
}

/* 틱마다 PW 연속: 쓰는 중 같은 칸(체크섬)이 바뀌어도 저장 실패 아님 */
static void test_pw_burst(void)
{
    reply_t r;
    int k;

    boot_w();
    for (k = 0; k < 8; k++) { assert(pw(P_SPEED_HIGH, (int16_t)(40 + (k & 1)), &r)); ok_is(&r, "Pw", 3); }
    flush_ee();
    assert(D.stop_err == 0);
    assert(host.ee[P_SPEED_HIGH] == 41u);
    assert(pw(P_SPEED_HIGH, 42, &r)); ok_is(&r, "Pw", 3);
    printf("  PW burst ok\n");
}

/* PW 대상 = FND 메뉴에 있는 번호. 메뉴 제외 8개는 거부. ID_ 응답 호기 자리 = 새 호기 */
static void test_pw_menu(void)
{
    static const uint16_t off[8] = { P_STATION_NO, P_BRANCH_MODE, P_TAG_DIGITS, P_SWITCH_START_NUM, P_TAG_TYPE,
                                     P_GUIDE_CURVE_DETECT, P_CROSS_MODE, P_OPT_FLAGS };
    reply_t r;
    int k;

    boot_w();
    for (k = 0; k < 8; k++) {
        int16_t v = param_get(off[k]);
        assert(pw(off[k], v, &r)); ng_is(&r, "PW", MGMT_NG_ARG);
    }
    assert(pw(P_AGV_ID, 8, &r)); ok_is(&r, "Pw", 3);
    assert(strcmp(r.agv, "08") == 0);
    printf("  PW menu ok\n");
}

/* ---- 튜닝 원격 TA TK TX ---- */

typedef struct { char c[5]; uint16_t dot, flick, state, menu; } fnd_t;

static int ta(reply_t *r) { return ask("07", '6', "TA", 0, 0, r); }
static int tk(uint16_t k, reply_t *r) { return one("TK", k, r); }
static fnd_t tx(void)
{
    reply_t r;
    fnd_t f;
    uint16_t i;

    assert(ask("07", '7', "TX", 0, 0, &r));
    assert(strcmp(r.cmd, "Tx") == 0 && r.n == 10u);
    for (i = 0; i < 5u; i++) { f.c[i] = (char)r.pl[i]; }
    f.dot = r.pl[5];
    f.flick = r.pl[6];
    f.state = r.pl[7];
    f.menu = (uint16_t)s16(&r.pl[8]);
    assert(f.state == tune_state() && f.menu == tune_menu());
    return f;
}
static int tx_is(const fnd_t *f, const char *s) { return memcmp(f->c, s, 5) == 0; }
static void ui_remote(void) { D.ui_mode = UI_REMOTE; }   /* 틱 안(remote_tick 뒤)에서 원격 모드로 */

/* TA: 정지·대기·자동만(FT-41), 출력 시험·원격과 배타. 튜닝 중 OF·PW·SW 1 거부, 다시 TA 는 그대로, RB 로 끝 */
static void test_ta(void)
{
    reply_t r;
    fnd_t f;

    boot_w();
    assert(ask("07", '7', "TX", 0, 0, &r)); ng_is(&r, "TX", MGMT_NG_MODE);   /* 튜닝 아님 */
    assert(tk(KEY_UP, &r)); ng_is(&r, "TK", MGMT_NG_MODE);
    assert(one("TA", 0, &r)); ng_is(&r, "TA", MGMT_NG_ARG);
    (void)param_set_ram(P_COMM_LINK, 0);
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_LINK);
    (void)param_set_ram(P_COMM_LINK, 1);
    key_jog();
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_MODE);      /* 튜닝 표시·키는 자동 모드 */
    key_auto();
    sys_host_mid = ui_remote;
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_MODE);      /* 원격 조종 중 */
    sys_host_mid = 0;
    D.ui_mode = UI_AUTO;
    assert(of(OUT_EXT_1, 1, 100, &r)); ok_is(&r, "Of", 1);
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_MODE);      /* 출력 시험 중 */
    assert(one("OC", IO_FORCE_ALL, &r)); ok_is(&r, "Oc", 1);
    press(RAW_START);
    assert(D.flag_ready == 1);
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_RUNNING);
    press(RAW_STOP);
    ticks(50);
    D.stop_err = ERR_PARAM_LIMIT;
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_SAFETY);
    assert(one("SW", 3, &r)); ok_is(&r, "Sw", 1);
    ticks(2);
    assert(!tune_active());

    assert(ta(&r)); ok_is(&r, "Ta", 1);
    last_log('T', 'A');
    assert(tune_active() && tune_state() == TUNE_WAIT && tune_menu() == 1000);
    f = tx();
    assert(tx_is(&f, "EE256"));                         /* 전원 투입 튜닝과 같이 1 s 칩 크기 */
    ticks(100);
    f = tx();
    assert(tx_is(&f, "T1   ") && f.dot == 0u && f.flick == 0u);
    assert(of(OUT_EXT_1, 1, 10, &r)); ng_is(&r, "OF", MGMT_NG_MODE);
    assert(pw(P_SPEED_HIGH, 40, &r)); ng_is(&r, "PW", MGMT_NG_MODE);
    assert(one("SW", 1, &r)); ng_is(&r, "SW", MGMT_NG_MODE);   /* 튜닝 시작은 TK START */
    assert(tk(KEY_UP, &r)); ok_is(&r, "Tk", 1);
    assert(ta(&r)); ok_is(&r, "Ta", 1);                 /* 튜닝 중 TA: 다시 켜지 않는다 */
    assert(tune_menu() == 2000);
    assert(one("TK", 0, &r)); ng_is(&r, "TK", MGMT_NG_ARG);
    assert(one("TK", KEY_MODE + KEY_SET, &r)); ng_is(&r, "TK", MGMT_NG_ARG);   /* 키 하나만 */
    assert(one("TK", 0x80, &r)); ng_is(&r, "TK", MGMT_NG_ARG);
    { static const uint16_t x[1] = { 0 }; assert(ask("07", '7', "TX", x, 1, &r)); ng_is(&r, "TX", MGMT_NG_ARG); }
    assert(tune_menu() == 2000);
    assert(one("RB", 0xA5, &r)); ok_is(&r, "Rb", 1);    /* 끝 = 재부팅(FT-41) */
    printf("  TA ok\n");
}

/* TK = 본체 키와 같은 길: 같은 키 차례면 FND(TX)·메뉴·저장 값이 같다 */
#define TK_STEPS 17
#define TK_SAVE_STEP 12
static const uint16_t s_tk_keys[TK_STEPS] = {
    KEY_UP, KEY_UP, KEY_DOWN, KEY_DOWN, KEY_SET, KEY_SET, KEY_UP, KEY_SHIFT, KEY_UP, KEY_RESET,
    KEY_SET, KEY_UP, KEY_SET, KEY_UP, KEY_RESET, KEY_UP, KEY_SET
};

static void tk_run(int remote, fnd_t *out, int16_t *drs)
{
    reply_t r;
    int k;

    boot_w();
    assert(ta(&r)); ok_is(&r, "Ta", 1);
    for (k = 0; k < TK_STEPS; k++) {
        if (remote) { assert(tk(s_tk_keys[k], &r)); ok_is(&r, "Tk", 1); }
        else        { key(s_tk_keys[k]); }
        out[k] = tx();
        if (k == TK_SAVE_STEP) {                        /* 확정: FND 도 SAVE(본체 키와 같은 표시) */
            assert(tx_is(&out[k], "SAVE "));
            if (remote) { last_log('T', 'K'); }         /* 원격 저장 흔적 */
            ticks(110);                                 /* SAVE 1 s 뒤 */
        }
        else if (tune_state() == TUNE_WAIT) {           /* 메뉴·입력 칸: FND = tune_text() */
            char t[5];
            uint16_t dot = tune_text(t);
            assert(memcmp(out[k].c, t, 5) == 0 && out[k].dot == dot && out[k].flick == tune_flick());
        }
    }
    *drs = param_get(P_SPEED_HIGH);
}

static void test_tk(void)
{
    fnd_t a[TK_STEPS], b[TK_STEPS];
    int16_t drs_a, drs_b, drs0;
    int k;

    boot_w();
    drs0 = param_get(P_SPEED_HIGH);
    tk_run(0, a, &drs_a);
    tk_run(1, b, &drs_b);
    for (k = 0; k < TK_STEPS; k++) {
        assert(memcmp(a[k].c, b[k].c, 5) == 0 && a[k].dot == b[k].dot && a[k].flick == b[k].flick
               && a[k].state == b[k].state && a[k].menu == b[k].menu);
    }
    assert(drs_a == drs_b && drs_b == drs0 + 1);        /* DRS 편집 확정: 같은 저장 */
    assert(b[0].menu == 2000 && tx_is(&b[0], "T2   "));
#if AGV_DEV_TESTS
    assert(b[1].menu == 3000 && tx_is(&b[1], "T3   "));
#else
    assert(b[1].menu == 1000 && tx_is(&b[1], "T1   ")); /* 현장 이미지: t3 없음 */
#endif
    assert(b[4].menu == 1010);
    assert(b[5].flick == 0x10u);                        /* 고치는 자리 1 */
    assert(b[7].flick == 0x08u);                        /* SHIFT: 자리 2 */
    assert(b[9].menu == 1010 && b[9].flick == 0u);      /* RESET: 고침 취소 */
    assert(b[15].menu == 2000 && b[16].menu == 2010 && tx_is(&b[16], "T21CH") && b[16].dot == 2u);
    printf("  TK = FND keys ok\n");
}

/* 끊김(FT-41): 'M' 없이 2 s → 키 입력 해제, 주행 중이면 STOP 스위치. TX 폴링이면 유지. START = 본체 START 길 */
static void test_tk_link(void)
{
    reply_t r;
    int k;

    boot_w();
    assert(ta(&r)); ok_is(&r, "Ta", 1);
    for (k = 0; k < 30; k++) { ticks(19); (void)tx(); }  /* 200 ms 폴링: 6 s 지나도 유지 */
    assert(tk(KEY_UP, &r)); ok_is(&r, "Tk", 1);
    ticks(250);                                         /* 서 있는 차: 정지 명령 없이 키 입력만 해제 */
    assert(D.stop_sw == 0 && tune_active());
    assert(tk(KEY_UP, &r)); ng_is(&r, "TK", MGMT_NG_MODE);
    (void)tx();                                         /* 표시는 계속 */
    assert(tune_menu() == 2000);
    assert(ta(&r)); ok_is(&r, "Ta", 1);                 /* 다시 TA: 메뉴 그대로, 키 입력 다시 */
    assert(tune_menu() == 2000);
    assert(tk(KEY_DOWN, &r)); ok_is(&r, "Tk", 1);
    assert(tune_menu() == 1000);

    assert(tk(MGMT_TK_START, &r)); ok_is(&r, "Tk", 1);
    last_log('T', 'K');
    for (k = 0; k < 5; k++) { assert(D.flag_ready == 0); tick(); }   /* 누르는 동안 */
    tick();
    assert(D.flag_ready == 1);                          /* 놓는 순간 start_run(본체 START 와 같다) */
    press(RAW_STOP);
    ticks(50);
    assert(run_is_idle() && !run_busy());

    assert(tk(KEY_UP, &r)); ok_is(&r, "Tk", 1);         /* 키 입력 시작 */
    sys_host_mid = moving;                              /* 주행 중 */
    for (k = 0; k < 10; k++) { ticks(19); (void)tx(); }
    assert(D.stop_sw == 0);
    ticks(199);
    assert(D.stop_sw == 0);
    tick();                                             /* 마지막 'M' 뒤 200 틱 */
    assert(D.stop_sw == 0);
    tick();
    assert(D.stop_sw == 1);                             /* STOP 스위치 길(input_filter → stop_switch) */
    sys_host_mid = 0;
    ticks(10);
    assert(D.stop_sw == 0);
    assert(tk(KEY_UP, &r)); ng_is(&r, "TK", MGMT_NG_MODE);

    assert(ta(&r)); ok_is(&r, "Ta", 1);                 /* 튜닝 아닌 'M'(ST 폴링)은 키 입력을 잇지 않는다 */
    for (k = 0; k < 30; k++) { ticks(19); assert(ask("07", '1', "ST", 0, 0, &r)); }
    assert(tk(KEY_UP, &r)); ng_is(&r, "TK", MGMT_NG_MODE);
    printf("  TK link loss ok\n");
}

static void restart_once(void) { run_restart_now(); sys_host_mid = 0; }   /* 연속 시험 회 사이 재출발(ident run_restart_now) */

/* 끊김이 연속 시험 회 사이(서 있고 재출발 요청만 있는 틱)에 걸려도 STOP */
static void test_tk_gap(void)
{
    reply_t r;
    int k, seen = 0;

    boot_w();
    assert(ta(&r)); ok_is(&r, "Ta", 1);
    ticks(199);
    sys_host_mid = restart_once;
    tick();                                             /* 마지막 'M' 뒤 200 틱 = 끊김 판정 틱 */
    for (k = 0; k < 400; k++) { tick(); if (D.stop_sw) { seen = 1; } }
    assert(seen && !D.flag_run && (D.vin_out == 0));
    printf("  TK link loss between runs ok\n");
}

/* ACS 프레임(SCI-A). fmt = 종류부터 BCC 앞까지(호기 %02d), code = 명령 자리 */
static void acs_frame(const char *fmt, char code)
{
    char b[24];
    uint16_t f[24];
    int i, n;

    n = sprintf(b, fmt, AGV_ID);
    b[8] = code;
    for (i = 0; i < n; i++) { f[i] = (uint16_t)(unsigned char)b[i]; }
    sys_scia_rx(FRAME_STX);
    for (i = 0; i < n; i++) { sys_scia_rx(f[i]); }
    sys_scia_rx(frame_checksum(f, (uint16_t)n));
    sys_scia_rx(FRAME_ETX);
}

static int still(void) { return !D.run_restart && !D.wait_start && !D.flag_ready && !D.flag_run && (D.vin_out == 0); }

/* TA: 자동 대기의 남은 예약 정리(장애물 끔·교차선·스테이션), 튜닝 중 ACS 출발(C 1·N·W 1·W 2) 무시, SW 1 예약 중 거부 */
static void test_ta_auto(void)
{
    reply_t r;

    boot_w();
    assert(one("SW", 1, &r)); ok_is(&r, "Sw", 1);
    assert(ta(&r)); ng_is(&r, "TA", MGMT_NG_RUNNING);  /* START 누름 예약 중 */
    ticks(10);
    press(RAW_STOP);
    ticks(50);
    assert(run_is_idle() && !run_busy());

    D.obs_use = 0;                                      /* 태그 장애물 끔(OBS_OFF)이 남은 정지 */
    D.tape_turn_dir = 1;
    acs_station_set(0, 101, 1);
    assert(ta(&r)); ok_is(&r, "Ta", 1);
    assert(D.obs_use == 1 && D.tape_turn_dir == 0 && acs_station_get(0) == 0);

    acs_frame("C1B%02dC000", '1');                      /* 출발 명령 */
    ticks(5);
    assert(still());
    acs_frame("N1B%02d101000000000", '1');              /* 스테이션 명령 */
    ticks(5);
    assert(still());
    acs_frame("W1B%02dC00000000000", '1');              /* 교통 출발 */
    ticks(5);
    assert(still());
    acs_frame("W1B%02dC00000000000", '2');              /* 교통 취소(대기 뒤 출발) */
    ticks(5);
    assert(still() && D.obs_use == 1);                  /* 장애물 끔도 튜닝 중 아님 */
    (void)tx();
    ticks(150);
    assert(still() && tune_state() == TUNE_WAIT);
    printf("  TA auto leftovers, ACS start ignored ok\n");
}

int main(void)
{
    setvbuf(stdout, 0, _IONBF, 0);
    test_vector();
    test_id();
    test_pg();
    test_pi();
    test_pr();
    test_io();
    test_st();
    test_pw();
    test_sw();
    test_of();
    test_rb();
    test_rb_hold();
    test_rb_keep();
    test_of_hold();
    test_sw_stop_hold();
    test_pw_burst();
    test_pw_menu();
    test_ta();
    test_tk();
    test_tk_link();
    test_tk_gap();
    test_ta_auto();
    printf("test_mgmt ok\n");
    return 0;
}
