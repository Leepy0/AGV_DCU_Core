/* test_remote.c - 원격 조종('J'): 진입 조건, 경사·상한, 데드맨, 방향 전환, 제자리 회전, 장애물·해제, 안전 우선,
 * 깨진 프레임, 무통신 종료, 표시. hal/host 위에서 부팅부터 10 ms 스캔까지 돌린다 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/io.h"
#include "agv/ioport.h"
#include "agv/param.h"
#include "agv/remote.h"
#include "agv/run.h"
#include "agv/seq_dsl.h"   /* 시퀀스 표(아래)는 tag_dsl.h 를 포함하기 전에 쓴다 */
#include "agv/site.h"
#include "agv/sys.h"
#include "agv/tagact.h"
#include "agv/tune.h"
#include "agv/ui.h"
#include "hal_host.h"

#define D agv_drive
#define P param_dv

/* 원격 중 태그 시험용 표: 태그 4 = 시퀀스 LOAD(출력 O_X 켬), 33 = 제자리 회전 CW 90 */
#define O_X OUT_EXT_1
SEQ_LABELS( L_NONE_ )
SEQ_BEGIN( s_load )
    OUT_ON( O_X )
    DELAY( 500 )
    OUT_OFF( O_X )
    END_STOP
SEQ_END
#include "agv/tag_dsl.h"
static const seq_def_t s_seqs[] = { { 0, SEQ_LOAD, s_load_steps, sizeof(s_load_steps) / sizeof(s_load_steps[0]) } };
static const seq_site_t s_site = { s_seqs, 1, 0, 0, 0, 0, 0, 0, 0, 0 };
static const tag_rule_t s_rules[] = {
    { 4, 0, 0, 0, 0, { TA_SEQ | SEQ_LOAD, 0, 0, 0 } },
    TAG( 33, 0, AGV_TURN( CW, 90, 0, 0 ) )
};

#define AGV_ID    7
#define RAW_START 0x04      /* 입력 A, 저활성: 비트를 지우면 눌림 */
#define RAW_STOP  0x08
#define A_AMP_L   0x01      /* 저활성 */
#define A_BUMP1   0x10      /* 고활성: 비트를 켜면 눌림 */
#define B_ESTOP   0x01      /* 입력 B, 고활성 */
#define B_OBS_F   0x02      /* 입력 B, 저활성 */
#define B_OBS_B   0x04
#define AMP_RUN   0x44u
#define RPM_CONST 500000000L

void site_register(void)
{
    (void)seq_bind(&s_site);
    tagact_bind(s_rules, sizeof(s_rules) / sizeof(s_rules[0]), 0);
}
void site_manual(void) {}

/* ---- 도구 ---- */

static void tick(void)
{
    int i;
    for (i = 0; i < 5; i++) { sys_tick_2ms(); }
    sys_scan();
}
static void ticks(int n) { while (n-- > 0) { tick(); } }

static void boot_keys(uint16_t keys)
{
    host_reset();
    memset(&D, 0, sizeof(D));
    host.key = keys;
    sys_boot();
    (void)param_set_ram(P_AGV_ID, AGV_ID);
    host.adc = 3000u << 4;           /* 24.4 V 부근(dv 244). 긴 시험에서 저전압(ERR_BAT_LOW) 안 뜨게 */
    ticks(60);
    assert(sys_power_on());
    host.key = 0;
    ticks(10);
    (void)param_set_ram(P_COMM_LINK, 1);
    (void)param_set_ram(P_OBS_USE, 11);
    assert((D.system_err == 0) && (D.stop_err == 0) && run_is_idle());
}
static void boot(void) { boot_keys(0); }

static void raw_a(uint16_t clear_bits, uint16_t set_bits)
{
    host.bus_in[BUS_IN_A] = (uint16_t)((host.bus_in[BUS_IN_A] & ~clear_bits) | set_bits);
}
static void raw_b(uint16_t clear_bits, uint16_t set_bits)
{
    host.bus_in[BUS_IN_B] = (uint16_t)((host.bus_in[BUS_IN_B] & ~clear_bits) | set_bits);
}
static void press(uint16_t bit)      /* START·STOP: 눌렀다 놓기 */
{
    raw_a(bit, 0);
    ticks(2);
    raw_a(0, bit);
    ticks(2);
}
static void key(uint16_t code)
{
    host.key = code;
    ticks(10);
    host.key = 0;
    ticks(10);
}

static char s_msg = '0';
static uint16_t s_st, s_rs;           /* 마지막 응답 상태·사유 */
static int16_t s_speed10;
static int16_t s_gs, s_ge, s_gpos;    /* 마지막 응답 가이드 시작·끝 칸, 편차 */

static uint16_t hexc(uint16_t v) { return (uint16_t)((v < 10u) ? ('0' + v) : ('A' + v - 10u)); }

/* 'J' 요청 20바이트. bad = CRC-8 변조 */
static void send_raw(char sub, int l, int r, int flag, int bad)
{
    char b[48];
    uint16_t f[20], crc;
    int i;

    s_msg = (char)((s_msg == '9') ? 'A' : ((s_msg == 'F') || (s_msg == '0')) ? '1' : (s_msg + 1));
    if ((sub == 'D') || (sub == 'S')) {
        sprintf(b, "J0%c%02d%c%c%03d%c%03d%X", s_msg, AGV_ID, sub, (l < 0) ? '-' : '+', abs(l), (r < 0) ? '-' : '+', abs(r), flag);
    }
    else {
        sprintf(b, "J0%c%02d%c000000000", s_msg, AGV_ID, sub);
    }
    f[0] = FRAME_STX;
    for (i = 0; i < 15; i++) { f[1 + i] = (uint16_t)b[i]; }
    crc = (uint16_t)(frame_crc8(&f[1], 15) ^ (bad ? 1u : 0u));
    f[16] = hexc((uint16_t)(crc >> 4));
    f[17] = hexc((uint16_t)(crc & 15u));
    f[18] = frame_checksum(&f[1], 17);
    f[19] = FRAME_ETX;
    for (i = 0; i < 20; i++) { sys_scia_rx(f[i]); }
}

/* 이번 송신 뒤 tx 의 'J' 응답(같은 MsgID). 1 = 있음 */
static int got_reply(void)
{
    host_sci_t *a = &host.sci[HAL_SCI_A];
    int i;
    for (i = 0; i + 19 < a->tx_len; i++) {
        const uint16_t *t = &a->tx[i];
        if ((t[0] == FRAME_STX) && (t[1] == 'J') && (t[19] == FRAME_ETX)) {
            assert(t[3] == (uint16_t)s_msg);                         /* MsgID 그대로 */
            assert((t[4] == '0') && (t[5] == '7'));                  /* 호기 */
            assert(t[18] == frame_checksum(&t[1], 17));
            s_st = t[6];
            s_rs = t[7];
            s_speed10 = (int16_t)((t[8] - '0') * 100 + (t[9] - '0') * 10 + (t[10] - '0'));
            s_gs = (int16_t)((t[11] - '0') * 10 + (t[12] - '0'));
            s_ge = (int16_t)((t[13] - '0') * 10 + (t[14] - '0'));
            s_gpos = (int16_t)((t[16] - '0') * 10 + (t[17] - '0'));
            assert((t[15] == '+') || (t[15] == '-'));
            if (t[15] == '-') { s_gpos = (int16_t)-s_gpos; }
            if (!remote_active() || (s_gs == 0)) { assert((s_gs == 0) && (s_ge == 0) && (s_gpos == 0)); }   /* 원격 아님·선 없음 = 00 00 +00 */
            return 1;
        }
    }
    return 0;
}

/* 요청 하나 보내고 한 틱. 응답이 있으면 1 */
static int j(char sub, int l, int r, int flag)
{
    host.sci[HAL_SCI_A].tx_len = 0;
    send_raw(sub, l, r, flag, 0);
    tick();
    return got_reply();
}
static int st(char state, char reason) { return (s_st == (uint16_t)state) && (s_rs == (uint16_t)reason); }

/* n 틱 동안 'J D' 를 100 ms 마다 */
static void hold(int l, int r, int flag, int n)
{
    int k;
    for (k = 0; k < n; k++) {
        if (k % 10 == 0) { assert(j('D', l, r, flag)); }
        else             { tick(); }
    }
}

static void enter(void)
{
    assert(j('E', 0, 0, 0) && (st('R', '0') || st('B', '0')));               /* 장애물 감지 중이면 B */
    assert((D.ui_mode == UI_REMOTE) && (D.control == RUN_REMOTE) && remote_active());
}

/* 두 바퀴가 서고(지령 0) 원격 상태로 남는다 */
static void stop_wait(void)
{
    int k;
    assert(j('S', 0, 0, 0));
    for (k = 0; (k < 2000) && ((D.remote_rpm[0] != 0) || (D.remote_rpm[1] != 0)); k++) { tick(); }
    assert((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0) && remote_active());
}

static uint16_t glyph(char c)
{
    if ((c >= '0') && (c <= '9')) { return (uint16_t)(c - '0'); }
    if ((c >= 'A') && (c <= 'Z')) { return (uint16_t)(11 + (c - 'A')); }
    return (c == '-') ? 37u : 39u;
}
static int shows(const char *t)
{
    uint16_t d[5];
    int i;
    ui_digits(d);
    for (i = 0; i < 5; i++) {
        if (d[i] != glyph(t[i])) { return 0; }
    }
    return 1;
}
static int lamp_y(void) { return (int)((io_out_mask() >> OUT_LAMP_Y) & 1UL); }

/* ---- 시험 ---- */

/* 진입 조건 표 각 줄 → N + 사유. 진입·나가기는 진입 전 모드·제어로 */
static void test_entry(void)
{
    int16_t ctl;

    boot();
    (void)param_set_ram(P_COMM_LINK, 0);
    assert(j('E', 0, 0, 0) && st('N', '5') && (D.ui_mode == UI_AUTO));       /* 링크 */
    (void)param_set_ram(P_COMM_LINK, 1);
    assert(j('D', 50, 50, 0) && st('N', '2'));                               /* 원격 전 구동 */
    assert(j('S', 0, 0, 0) && st('N', '0'));
    assert(j('X', 0, 0, 0) && st('N', '0'));

    raw_a(RAW_STOP, 0);                                                      /* STOP 누름 */
    tick();
    assert(j('E', 0, 0, 0) && st('N', '6') && (D.ui_mode == UI_AUTO));
    raw_a(0, RAW_STOP);
    ticks(3);

    raw_b(0, B_ESTOP);                                                       /* 비상정지 */
    tick();
    assert(D.estop);
    assert(j('E', 0, 0, 0) && st('N', '6'));
    raw_b(B_ESTOP, 0);
    press(RAW_STOP);
    assert((D.system_err == 0) && !D.estop);

    raw_a(A_AMP_L, 0);                                                       /* 오류 코드 */
    tick();
    assert(D.system_err == ERR_AMP_L_OVERLOAD);
    assert(j('E', 0, 0, 0) && st('N', '8'));
    raw_a(0, A_AMP_L);
    press(RAW_STOP);
    assert(D.system_err == 0);

    press(RAW_START);                                                        /* 주행 준비 */
    assert(D.flag_ready == 1);
    assert(j('E', 0, 0, 0) && st('N', '1') && (D.ui_mode == UI_AUTO));
    press(RAW_STOP);
    ticks(50);
    assert(run_is_idle() && (D.stop_err == 0));

    assert(io_force(OUT_LAMP_Y, 1, 1000) == 0);                             /* 출력 시험 중(FT-39) */
    assert(j('E', 0, 0, 0) && st('N', '2') && (D.ui_mode == UI_AUTO));
    io_force_clear(IO_FORCE_ALL);

    /* 자동 대기 → 원격 → 나가기: 자동, 같은 제어 */
    ctl = D.control;
    enter();
    key(KEY_MODE);                                                           /* 원격 중 MODE 무시 */
    assert(D.ui_mode == UI_REMOTE);
    assert(j('E', 0, 0, 0) && st('R', '0'));                                 /* 이미 원격 */
    assert(j('X', 0, 0, 0) && st('N', '0'));
    assert((D.ui_mode == UI_AUTO) && (D.control == ctl) && !remote_active() && (D.amp_run == 0));

    /* 수동 정지 → 원격 → 나가기: 수동 */
    key(KEY_MODE);
    assert((D.ui_mode == UI_JOG) && D.flag_jog_on);
    enter();
    assert(j('X', 0, 0, 0) && st('N', '0'));
    assert((D.ui_mode == UI_JOG) && (D.control == RUN_JOG) && D.flag_jog_on);

    boot_keys(KEY_MODE + KEY_SET);                                           /* 튜닝 */
    assert(tune_active());
    assert(j('E', 0, 0, 0) && st('N', '2') && !remote_active());
    printf("  entry ok\n");
}

/* D +100 +100: 조그 경사 규칙으로 늘고 상한 = JSP rpm. 비율은 바퀴별 */
static void test_ramp(void)
{
    int16_t top, prev = 0;
    int n;

    boot();
    top = P.jog_speed;
    enter();
    assert((D.remote_rpm[0] == 0) && (D.amp_dir == MOTION_FWD));
    for (n = 0; (n < 2000) && (D.remote_rpm[0] < top); n++) {
        if (n % 10 == 0) { assert(j('D', 100, 100, 0) && st('R', '0')); }
        else             { tick(); }
        assert(D.remote_rpm[0] == run_ramp(prev, top));                      /* 조그 경사(square_acc) 한 틱 */
        assert(D.remote_rpm[1] == D.remote_rpm[0]);
        prev = D.remote_rpm[0];
    }
    assert(D.remote_rpm[0] == top);
    hold(100, 100, 0, 50);
    assert((D.remote_rpm[0] == top) && (D.remote_rpm[1] == top) && (D.vin_out == top));
    assert((D.w_cmd[0] == top) && (D.w_cmd[1] == top) && (D.amp_dir == MOTION_FWD));
    assert((host.dac[0] > 0) && (host.dac[1] > 0) && ((host.bus_out[BUS_AMP] & AMP_RUN) == AMP_RUN));
    hold(50, 100, 0, 400);                                                   /* 왼쪽만 줄인다: DCC 경사 */
    assert((D.remote_rpm[0] == (int16_t)((int32_t)top * 50 / 100)) && (D.remote_rpm[1] == top));
    stop_wait();
    printf("  ramp ok\n");
}

/* 'J D' 중단 30틱 → 목표 0, 감속은 30번째 무신호 틱부터, 원격 유지. 두 번 빠진 프레임(300 ms 안)은 유지 */
static void test_deadman(void)
{
    int16_t top, prev;
    int k;

    boot();
    top = P.jog_speed;
    enter();
    hold(100, 100, 0, 1000);
    assert(D.remote_rpm[0] == top);
    for (k = 0; k < 5; k++) {                                                /* 300 ms 마다: 감속 없음 */
        int i;
        assert(j('D', 100, 100, 0));
        for (i = 0; i < 29; i++) { tick(); assert(D.remote_rpm[0] == top); }
    }
    assert(j('D', 100, 100, 0));
    for (k = 1; k <= 29; k++) { tick(); assert((D.remote_rpm[0] == top) && (D.remote_rpm[1] == top)); }
    tick();
    assert((D.remote_rpm[0] < top) && (D.remote_rpm[0] == run_ramp(top, 0)));   /* DCC 경사(FT-27) */
    prev = D.remote_rpm[0];
    while (prev > 0) {
        tick();
        assert(D.remote_rpm[0] == run_ramp(prev, 0));
        prev = D.remote_rpm[0];
    }
    assert(remote_active() && (D.ui_mode == UI_REMOTE));
    assert(j('I', 0, 0, 0) && st('R', '0'));
    printf("  deadman ok\n");
}

/* +50 +50 → -50 -50: 방향 전환은 두 바퀴 지령 0, 실측 SPN 이하 뒤 한 번 */
static void test_reverse(void)
{
    int16_t half, prev_dir;
    int32_t period;
    int k, changes = 0;

    boot();
    half = (int16_t)((int32_t)P.jog_speed * 50 / 100);
    period = RPM_CONST / (P.min_speed + 200);                                /* 실측 = SPN + 200 rpm */
    enter();
    for (k = 0; k < 600; k++) {
        if (k % 10 == 0) { assert(j('D', 50, 50, 0)); } else { tick(); }
        run_encoder(0, (uint32_t)period);
        run_encoder(1, (uint32_t)period);
    }
    assert((D.remote_rpm[0] == half) && (D.amp_dir == MOTION_FWD) && (D.rpm[0] > P.min_speed));
    for (k = 0; k < 600; k++) {                                              /* 바퀴가 아직 돈다: 지령 0 에서 기다림 */
        if (k % 10 == 0) { assert(j('D', -50, -50, 0)); } else { tick(); }
        run_encoder(0, (uint32_t)period);
        run_encoder(1, (uint32_t)period);
        assert(D.amp_dir == MOTION_FWD);
    }
    assert((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0));
    prev_dir = D.amp_dir;
    for (k = 0; k < 1000; k++) {                                             /* 엔코더 멈춤: 실측이 내려가면 전환 */
        if (k % 10 == 0) { assert(j('D', -50, -50, 0)); } else { tick(); }
        if (D.amp_dir != prev_dir) {
            changes++;
            assert((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0));
            assert((D.rpm[0] <= P.min_speed) && (D.rpm[1] <= P.min_speed));
            prev_dir = D.amp_dir;
        }
    }
    assert((changes == 1) && (D.amp_dir == MOTION_BACK) && (D.remote_rpm[0] == half) && (D.remote_rpm[1] == half));
    stop_wait();
    printf("  reverse ok\n");
}

/* 제자리 회전: 두 바퀴 반대 구동(CCW·CW), 두 지령 함께, 상한 min(JSP, TNS) */
static void test_spin(void)
{
    int16_t low, up, cap;
    int k;

    boot();
    param_limit(P_SPEED_JOG, &low, &up);
    (void)param_set_ram(P_SPEED_JOG, up);
    param_limit(P_SPEED_TURN, &low, &up);
    (void)param_set_ram(P_SPEED_TURN, low);
    assert(P.turn_speed < P.jog_speed);
    cap = P.turn_speed;
    enter();
    for (k = 0; k < 1000; k++) {
        if (k % 10 == 0) { assert(j('D', -100, 100, 0)); } else { tick(); }
        assert((D.amp_dir == MOTION_CCW) && (D.remote_rpm[0] == D.remote_rpm[1]));
        assert((k == 0) ? (D.remote_rpm[0] == 0) : (D.remote_rpm[0] > 0));   /* 전환 틱은 0, 다음 틱부터 두 바퀴 함께 */
    }
    assert(D.remote_rpm[0] == cap);
    hold(-30, 30, 0, 500);
    assert(D.remote_rpm[0] == (int16_t)((int32_t)cap * 30 / 100));
    stop_wait();
    hold(30, -30, 0, 500);
    assert((D.amp_dir == MOTION_CW) && (D.remote_rpm[0] == (int16_t)((int32_t)cap * 30 / 100)) && (D.remote_rpm[1] == D.remote_rpm[0]));
    stop_wait();

    param_limit(P_SPEED_TURN, &low, &up);                                    /* JSP 가 작으면 JSP */
    (void)param_set_ram(P_SPEED_TURN, up);
    param_limit(P_SPEED_JOG, &low, &up);
    (void)param_set_ram(P_SPEED_JOG, low);
    assert(P.jog_speed < P.turn_speed);
    hold(-100, 100, 0, 1000);
    assert((D.amp_dir == MOTION_CCW) && (D.remote_rpm[0] == P.jog_speed));
    stop_wait();
    printf("  spin ok\n");
}

/* 장애물: 진행 방향 목표 0·상태 B, 반대 방향 허용, 회전은 앞·뒤 어느 쪽이든 막음, 센서 미사용은 무시 */
static void test_obstacle(void)
{
    int16_t half;

    boot();
    half = (int16_t)((int32_t)P.jog_speed * 50 / 100);
    enter();
    hold(50, 50, 0, 600);
    assert(D.remote_rpm[0] == half);
    raw_b(B_OBS_F, 0);                                                       /* 전방 감지 */
    tick();
    assert(j('D', 50, 50, 0) && st('B', '0'));
    assert(D.remote_rpm[0] < half);
    hold(50, 50, 0, 600);
    assert((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0) && remote_active());
    hold(-50, -50, 0, 600);                                                  /* 후진 허용 */
    assert((D.amp_dir == MOTION_BACK) && (D.remote_rpm[0] == half));
    assert(j('D', -50, -50, 0) && st('B', '0'));
    stop_wait();
    hold(-30, 30, 0, 300);                                                   /* 회전: 전방만 감지여도 막음 */
    assert((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0));
    raw_b(0, B_OBS_F);
    raw_b(B_OBS_B, 0);                                                       /* 후방만 감지 */
    hold(-30, 30, 0, 300);
    assert((D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0));
    assert(j('D', -30, 30, 0) && st('B', '0'));
    hold(50, 50, 0, 600);                                                    /* 전진 허용 */
    assert((D.amp_dir == MOTION_FWD) && (D.remote_rpm[0] == half));
    stop_wait();
    hold(-50, -50, 0, 300);                                                  /* 후진 막음 */
    assert(D.remote_rpm[0] == 0);
    (void)param_set_ram(P_OBS_USE, 10);                                      /* 후방 센서 미사용 */
    hold(-50, -50, 0, 600);
    assert((D.amp_dir == MOTION_BACK) && (D.remote_rpm[0] == half));
    assert(j('D', -50, -50, 0) && st('R', '0'));
    raw_b(0, B_OBS_B);
    stop_wait();
    printf("  obstacle ok\n");
}

/* 장애물 해제(b0): 상태 O·상한 50 %, 첫 수락부터 30 s 뒤 B, b0 유지로 다시 안 풀림, 내렸다 올리면 다시.
 * 데드맨·정지(S)가 해제를 취소한다 */
static void test_release(void)
{
    int16_t lim;

    boot();
    lim = (int16_t)((int32_t)P.jog_speed * REMOTE_RELEASE_PCT / 100);
    raw_b(B_OBS_F, 0);
    tick();
    enter();
    assert(j('D', 100, 100, 1) && st('O', '0'));
    hold(100, 100, 1, 1000);
    assert((D.remote_rpm[0] == lim) && (D.remote_rpm[1] == lim));           /* 해제 중 상한 */
    assert(j('D', 100, 100, 1) && st('O', '0'));
    hold(100, 100, 1, REMOTE_RELEASE_TICKS - 1000 - 20);                    /* 첫 수락부터 30 s 직전 */
    assert(j('D', 100, 100, 1) && st('O', '0'));
    hold(100, 100, 1, 40);
    assert(j('D', 100, 100, 1) && st('B', '0'));                            /* 만료 */
    hold(100, 100, 1, 600);
    assert((D.remote_rpm[0] == 0) && j('D', 100, 100, 1) && st('B', '0'));  /* b0 유지: 다시 안 풀림 */
    assert(j('D', 0, 0, 0) && st('B', '0'));
    assert(j('D', 100, 100, 1) && st('O', '0'));                            /* 내렸다 올림: 다시 */

    ticks(REMOTE_DEADMAN_TICKS + 5);                                         /* 데드맨이 취소 */
    assert(j('D', 100, 100, 1) && st('B', '0'));
    assert(j('D', 0, 0, 0) && j('D', 100, 100, 1) && st('O', '0'));
    assert(j('S', 0, 0, 0) && st('B', '0'));                                /* 정지가 취소 */
    assert(j('D', 100, 100, 1) && st('B', '0'));
    raw_b(0, B_OBS_F);
    printf("  release ok\n");
}

/* 비상정지·범퍼·앰프: 출력 차단, 상태 H, 해제 무효. STOP: DCC 경사로 선 뒤 종료 */
static void test_safety(void)
{
    int16_t top;

    boot();
    raw_b(B_OBS_F, 0);
    tick();
    enter();
    hold(100, 100, 1, 300);                                                  /* 해제 중 주행 */
    assert(j('D', 100, 100, 1) && st('O', '0') && (D.remote_rpm[0] > 0));
    raw_b(0, B_ESTOP);
    tick();
    assert(D.estop && (D.remote_rpm[0] == 0) && (D.remote_rpm[1] == 0));
    assert((host.dac[0] == 0) && (host.dac[1] == 0) && !(host.bus_out[BUS_AMP] & AMP_RUN));
    assert(j('D', 100, 100, 1) && st('H', '6') && remote_active());
    hold(100, 100, 1, 100);
    assert((D.remote_rpm[0] == 0) && (host.dac[0] == 0));
    raw_b(B_ESTOP, 0);
    assert(j('D', 100, 100, 1) && st('H', '6'));                            /* 리셋 전 */
    press(RAW_STOP);                                                         /* 리셋 + 종료 */
    ticks(2);
    assert(!remote_active() && (D.ui_mode == UI_AUTO) && !D.estop);
    assert(j('D', 100, 100, 0) && st('N', '2'));
    raw_b(0, B_OBS_F);

    boot();                                                                  /* 범퍼 */
    enter();
    hold(50, 50, 0, 300);
    raw_a(0, A_BUMP1);
    tick();
    assert((D.system_err == ERR_BUMPER) && (D.remote_rpm[0] == 0) && (host.dac[0] == 0));
    assert(j('D', 50, 50, 0) && st('H', '6'));
    raw_a(A_BUMP1, 0);

    boot();                                                                  /* 앰프 과부하 */
    enter();
    hold(50, 50, 0, 300);
    raw_a(A_AMP_L, 0);
    tick();
    assert((D.system_err == ERR_AMP_L_OVERLOAD) && (D.remote_rpm[0] == 0) && !(host.bus_out[BUS_AMP] & AMP_RUN));
    assert(j('D', 50, 50, 0) && st('H', '8'));
    raw_a(0, A_AMP_L);

    boot();                                                                  /* STOP 스위치: 감속 뒤 종료 */
    top = P.jog_speed;
    enter();
    hold(100, 100, 0, 1000);
    assert(D.remote_rpm[0] == top);
    raw_a(RAW_STOP, 0);
    assert(j('D', 100, 100, 0));
    assert(D.remote_rpm[0] == run_ramp(top, 0));
    assert(j('D', 100, 100, 0) && st('H', '6'));
    hold(100, 100, 0, 1000);
    assert(!remote_active() && (D.ui_mode == UI_AUTO) && (D.remote_rpm[0] == 0));
    raw_a(0, RAW_STOP);
    ticks(5);
    printf("  safety ok\n");
}

/* 크기 101·CRC 불일치·플래그 b2: 응답 없음, 데드맨 진행 */
static void test_bad_frames(void)
{
    int16_t half;
    int k;

    boot();
    half = (int16_t)((int32_t)P.jog_speed * 50 / 100);
    enter();
    hold(50, 50, 0, 600);
    assert(j('D', 50, 50, 0) && (D.remote_rpm[0] == half));
    for (k = 1; k < REMOTE_DEADMAN_TICKS; k++) {
        host.sci[HAL_SCI_A].tx_len = 0;
        send_raw('D', (k % 3 == 0) ? 101 : 50, 50, (k % 3 == 2) ? 4 : 0, k % 3 == 1);
        tick();
        assert(!got_reply() && (D.remote_rpm[0] == half));
    }
    tick();
    assert(D.remote_rpm[0] < half);
    printf("  bad frames ok\n");
}

/* 무통신 30 s → 진입 전 모드 */
static void test_idle_exit(void)
{
    boot();
    key(KEY_MODE);
    enter();
    ticks(REMOTE_IDLE_TICKS - 10);
    assert(remote_active());
    ticks(20);
    assert(!remote_active() && (D.ui_mode == UI_JOG) && (D.control == RUN_JOG));

    boot();                                                                  /* 주행 중 끊김: 데드맨 정지 뒤 종료 */
    enter();
    hold(100, 100, 0, 600);
    ticks(REMOTE_DEADMAN_TICKS + 500);
    assert(remote_active() && (D.remote_rpm[0] == 0));
    ticks(REMOTE_IDLE_TICKS);
    assert(!remote_active() && (D.ui_mode == UI_AUTO));
    printf("  idle exit ok\n");
}

/* FND rE, 황색 점멸. 식별(J I)은 모드 그대로 황색 점멸 10 s */
static void test_display(void)
{
    int k, on = 0, off = 0;

    boot();
    for (k = 0; k < 200; k++) { tick(); if (lamp_y()) { on++; } }
    assert(on == 0);
    enter();
    ticks(5);
    assert(shows("RE   "));
    for (k = 0; k < 200; k++) { tick(); if (lamp_y()) { on++; } else { off++; } }
    assert((on > 0) && (off > 0));
    assert(j('X', 0, 0, 0) && !remote_active());

    assert(j('I', 0, 0, 0) && st('N', '0') && (D.ui_mode == UI_AUTO));
    on = off = 0;
    for (k = 0; k < REMOTE_IDENT_TICKS - 100; k++) { tick(); if (lamp_y()) { on++; } else { off++; } }
    assert((on > 0) && (off > 0) && remote_ident());
    ticks(200);
    assert(!remote_ident());
    on = 0;
    for (k = 0; k < 200; k++) { tick(); if (lamp_y()) { on++; } }
    assert(on == 0);
    printf("  display ok\n");
}

/* ACS 프레임 하나(본문 = 종류부터 BCC 앞까지) */
static void acs_frame(const char *body)
{
    uint16_t f[24];
    int i, n = (int)strlen(body);

    f[0] = FRAME_STX;
    for (i = 0; i < n; i++) { f[1 + i] = (uint16_t)body[i]; }
    f[1 + n] = frame_checksum(&f[1], (uint16_t)n);
    f[2 + n] = FRAME_ETX;
    for (i = 0; i < n + 3; i++) { sys_scia_rx(f[i]); }
}
static int tx_has(uint16_t type, uint16_t info)
{
    host_sci_t *a = &host.sci[HAL_SCI_A];
    int i;
    for (i = 0; i + 19 < a->tx_len; i++) {
        if ((a->tx[i] == FRAME_STX) && (a->tx[i + 1] == type) && (a->tx[i + 6] == info)) { return 1; }
    }
    return 0;
}

/* 시퀀스가 쓰는 출력(외부 1~16·IF 1·2). 램프는 모드 표시라 뺀다 */
static uint32_t seq_out(void) { return io_out_mask() & (0xFFFFUL | (1UL << OUT_IF_1) | (1UL << OUT_IF_2)); }

/* 원격 중 태그('E'): ACK 만, 동작 없음(회전·시퀀스·교차로). 나간 뒤 300틱 자동이 무명령 동작 없음 */
static void test_tags(void)
{
    char b[32];
    uint32_t out;
    int k;

    boot();
    (void)param_set_ram(P_TURN_FORBACK, 11);                                 /* 회전 모드 1, 전후진 1 */
    (void)param_set_ram(P_CROSS_MODE, 1);
    out = seq_out();
    enter();
    hold(50, 50, 0, 300);
    assert(D.vin_out > 3);                                                   /* 회전 거부 조건(서 있음) 밖 */
    host.sci[HAL_SCI_A].tx_len = 0;
    sprintf(b, "E0A%02dT03300000000", AGV_ID);                               /* 회전 태그 33 */
    acs_frame(b);
    tick();
    assert(tx_has('A', 'E'));                                                /* ACK 는 보낸다 */
    sprintf(b, "E0B%02dT00400000000", AGV_ID);                               /* 시퀀스 태그 4 */
    acs_frame(b);
    tick();
    sprintf(b, "E1C%02dI01200000000", AGV_ID);                               /* 교차로 IN */
    acs_frame(b);
    tick();
    assert((D.turn_motion == 0) && (D.turn_pulses == 0) && !seq_request_flag[SEQ_LOAD] && !D.cross_in_flag);
    hold(50, 50, 0, 100);
    stop_wait();
    assert(j('X', 0, 0, 0) && !remote_active() && (D.ui_mode == UI_AUTO));
    for (k = 0; k < 300; k++) {
        tick();
        assert(!D.flag_turn && (D.control != RUN_TURN) && !seq_is_active() && !D.flag_ready && !D.flag_run);
        assert((host.dac[0] == 0) && (host.dac[1] == 0) && (seq_out() == out));
    }
    assert(!D.cross_in_flag && (D.cross_pulses == 0) && run_is_idle());
    printf("  tags ok\n");
}

/* 원격 중 남은 예약(회전·방향 전환·시퀀스 요청·출발 대기)은 나갈 때 버린다: ACS 'C'·'N'·'W' 경로 대신 직접 건다 */
static void test_leave_discards(void)
{
    uint32_t out;
    int16_t back;
    int k;

    boot();
    (void)param_set_ram(P_TURN_FORBACK, 11);
    out = seq_out();
    back = D.backward;
    enter();
    hold(50, 50, 0, 300);
    D.turn_motion = MOTION_CW;
    D.turn_pulses = 712;
    D.flag_stopping = 1;
    run_dir_change(2);
    seq_request(SEQ_LOAD);
    run_wait_start();
    stop_wait();
    assert(j('X', 0, 0, 0) && !remote_active());
    for (k = 0; k < 300; k++) {
        tick();
        assert(!D.flag_turn && !seq_is_active() && !D.flag_ready && !D.flag_run && (D.backward == back));
        assert((host.dac[0] == 0) && (host.dac[1] == 0) && (seq_out() == out));
    }
    assert((D.turn_motion == 0) && (D.turn_pulses == 0) && !seq_request_flag[SEQ_LOAD] && (run_wait_left() < 0));
    printf("  leave discards ok\n");
}

/* STOP 짧게 누른 뒤 'J E': 종료 취소 안 됨. 선 뒤 원격 끝 */
static void test_stop_then_enter(void)
{
    boot();
    enter();
    hold(100, 100, 0, 1000);
    assert(D.remote_rpm[0] == P.jog_speed);
    press(RAW_STOP);
    assert(j('E', 0, 0, 0));
    hold(100, 100, 0, 1000);
    assert(!remote_active() && (D.ui_mode == UI_AUTO) && (D.remote_rpm[0] == 0) && (D.vin_out == 0));
    printf("  stop then enter ok\n");
}

/* 원격 중 한쪽 엔코더 고착: 기존 오류 경로(202), 출력 차단, 상태 H */
static void test_stall(void)
{
    int32_t period;
    int k;

    boot();
    (void)param_set_ram(P_ENC_STALL_TICKS, 50);
    period = RPM_CONST / (P.min_speed + 200);
    enter();
    for (k = 0; (k < 1500) && (D.system_err == 0); k++) {
        if (k % 10 == 0) { assert(j('D', 50, 50, 0)); } else { tick(); }
        run_encoder(1, (uint32_t)period);                                    /* 오른쪽만 펄스 */
    }
    assert(D.system_err == ERR_ENC_L_STALL);
    tick();
    assert((D.remote_rpm[0] == 0) && (host.dac[0] == 0) && (host.dac[1] == 0));
    assert(j('D', 50, 50, 0) && st('H', '8') && remote_active());
    printf("  stall ok\n");
}

/* 'h' 응답 하나(16칸). bad = 체크섬 변조 */
static void guide_led(uint16_t leds, int bad)
{
    static const char hex[] = "0123456789abcdef";
    host_sci_t *g = &host.sci[HAL_SCI_B];
    uint16_t f[8], sum = 0;
    int i;

    if (g->rx_pos == g->rx_len) { g->rx_len = g->rx_pos = 0; }
    f[0] = FRAME_STX;
    f[1] = 'h';
    for (i = 0; i < 4; i++) { f[2 + i] = (uint16_t)hex[(leds >> (i * 4)) & 0xFu]; }
    for (i = 1; i <= 5; i++) { sum = (uint16_t)(sum + f[i]); }
    f[6] = (uint16_t)hex[(sum + (bad ? 1u : 0u)) & 0xFu];
    f[7] = FRAME_ETX;
    for (i = 0; i < 8; i++) { g->rx[g->rx_len++] = f[i]; }
}
static int guide_sent_h(void)
{
    host_sci_t *g = &host.sci[HAL_SCI_B];
    int i;
    for (i = 0; i + 3 < g->tx_len; i++) {
        if ((g->tx[i] == FRAME_STX) && (g->tx[i + 1] == 'H')) { return 1; }
    }
    return 0;
}

/* 원격 중 'H' 요청 → 응답 가이드 칸·편차(D.guide_pos). 선 없음 00 00 +00. 깨진 응답·무응답은 오류 아님(원격 유지, 나간 뒤도) */
static void test_guide(void)
{
    int k;

    boot();
    host.sci[HAL_SCI_B].tx_len = 0;
    ticks(10);
    assert(!guide_sent_h());                                                 /* 대기 중 요청 없음 */
    enter();
    tick();
    assert(guide_sent_h());
    guide_led(0x0180, 0);                                                    /* 칸 8~9 */
    tick();
    assert(j('D', 0, 0, 0) && st('R', '0') && (s_gs == 8) && (s_ge == 9) && (s_gpos == 0));
    guide_led(0x0C00, 0);                                                    /* 칸 11~12 */
    tick();
    assert(j('D', 0, 0, 0) && (s_gs == 11) && (s_ge == 12) && (s_gpos == D.guide_pos) && ((s_gpos == 6) || (s_gpos == -6)));
    guide_led(0x0000, 0);                                                    /* 선 없음 */
    tick();
    assert(j('D', 0, 0, 0) && st('R', '0') && (s_gs == 0));
    for (k = 0; k < 50; k++) {                                               /* 깨진 응답 연속 */
        host.sci[HAL_SCI_B].tx_len = 0;
        guide_led(0x0180, 1);
        tick();
    }
    for (k = 0; k < 300; k++) {                                              /* 무응답 */
        host.sci[HAL_SCI_B].tx_len = 0;
        if (k % 10 == 0) { assert(j('D', 0, 0, 0)); } else { tick(); }
    }
    assert((D.stop_err == 0) && (D.system_err == 0) && st('R', '0') && remote_active());
    for (k = 0; k < 30000; k++) { run_encoder(0, 20000); }                   /* 선 밖으로 멀리 옮김 */
    guide_led(0x0000, 0);                                                    /* 마지막 요청의 응답(선 없음)이 나간 뒤 처리된다 */
    assert(j('X', 0, 0, 0) && !remote_active());
    ticks(50);
    assert((D.stop_err == 0) && (D.system_err == 0));
    printf("  guide ok\n");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    test_entry();
    test_ramp();
    test_deadman();
    test_reverse();
    test_spin();
    test_obstacle();
    test_release();
    test_safety();
    test_bad_frames();
    test_idle_exit();
    test_display();
    test_tags();
    test_leave_discards();
    test_stop_then_enter();
    test_stall();
    test_guide();
    printf("test_remote: all passed\n");
    return 0;
}
