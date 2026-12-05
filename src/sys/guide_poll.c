/* guide_poll.c - SCI-B 응답 처리, 요청 송신, 가이드 오류 판정. 10 ms */
#include "agv/tune.h"
#include "agv/guide.h"
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/gresp.h"
#include "agv/hal.h"
#include "agv/log.h"
#include "agv/param.h"
#include "agv/remote.h"
#include "agv/run.h"

#define D agv_drive
#define P param_dv

#define COMM_ERR_LIMIT 10      /* 형식 오류·'S' 연속 횟수 */

enum { PREV_UNKNOWN = -1 };

static int16_t s_prev_back = PREV_UNKNOWN;
static int16_t s_ready_cnt;
static int16_t s_err_cnt;       /* gComm_Error_Cnt */
static float   s_trk_mm;        /* 가장자리 고정·유지로 달린 거리 mm */

void guide_poll_reset(void)
{
    s_prev_back = PREV_UNKNOWN;
    s_ready_cnt = 0;
    s_err_cnt = 0;
    guide_reset();
}

void guide_poll_start(void)
{
    s_ready_cnt = 0;
    s_err_cnt = 0;
    s_trk_mm = 0.0f;
    D.guide_track = GUIDE_TRK_NORMAL;
    D.guide_all_on = D.guide_all_off = 0;
    guide_on_run_start();
}

static void ok_clear(void)
{
    s_err_cnt = 0;
    run_rail_cut_clear();
    D.guide_all_on = D.guide_all_off = 0;
}

/* 값이 나쁘면 횟수·거리로 확정한다. 전부 꺼짐은 위치 0 으로 두고 거리로만 확정한다.
 * 'S'·형식 오류는 선 잃음이 아니다: 확정 전(최대 10번)만 위치를 지난 값 그대로 둔다. 확정하면 0(낡은 위치로 조향하며 서지 않게) */
static void range_error(int16_t code, int16_t all_off)
{
    if ((s_err_cnt >= COMM_ERR_LIMIT) || (run_rail_cut() > 2L * P.tag_pulse[6])) {
        D.stop_err = code;
        s_err_cnt = 0;
        run_rail_cut_clear();
        D.guide_all_on = D.guide_all_off = 0;
        D.guide_pos = 0;
    }
    if (!all_off) { s_err_cnt++; }
    else          { D.guide_pos = 0; }
}

static void apply_status(int16_t status, int16_t pos)
{
    if (status == GUIDE_LOST) {
        D.guide_all_off = 1;
        range_error(ERR_GUIDE_RANGE, 1);
    }
    else if (status == GUIDE_ALL_ON) {
        D.guide_pos = 0;
        D.guide_all_on = 1;
    }
    else {
        D.guide_pos = pos;
        ok_clear();
    }
}

static void store_led(const guide_rx_t *rx)
{
    if (rx->wide) { D.guide_led32 = guide_lateral(rx); }
    else          { D.guide_led = (uint16_t)rx->led_lo; }
}

/* 1 = guide_track 을 불러 out 을 채웠다('h' 전용 소스). 같은 응답에 다시 부르면 추적 상태가 두 번 바뀐다 */
static int on_led(const guide_rx_t *rx, guide_out_t *out)
{
    store_led(rx);
    if (guide_source_led()) {   /* 위치를 'a' 단위로 바꾼다. 배율은 튜닝 모드가 잰 h_scale(기본 1) */
        float v;
        guide_track_drive(rx, D.branch_start, D.backward, out);
        D.guide_track = out->track;
        if (out->track == GUIDE_TRK_NORMAL) { s_trk_mm = 0.0f; }
        else {      /* vin_out 은 모터 rpm 이다. rpm × (m/min)/rpm × 10 ms = mm × 6 */
            s_trk_mm += (float)((D.vin_out >= 0) ? D.vin_out : -D.vin_out) * P.one_rpm_meter / 6.0f;
            if (s_trk_mm >= (float)((out->track == GUIDE_TRK_HOLD) ? GUIDE_HOLD_LIMIT_MM : GUIDE_EDGE_LIMIT_MM)) {
                s_trk_mm = 0.0f;
                guide_track_release();
            }
        }
        v = (float)out->pos * guide_h_scale();
        D.guide_span = out->width;
        apply_status(out->status, (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f)));
        run_tape_rx(out->s, out->e);
        return 1;
    }
    run_tape_rx(0u, 0u);
    /* 'a' 소스 중 분기·테이프 구간. 패턴이 전부 꺼짐·켜짐일 때만 위치 상태를 고친다 */
    {
        int16_t v = guide_h_position(rx, D.guide_pos);
        int16_t off = rx->wide ? 33 : 17;
        int16_t on = rx->wide ? 32 : 16;
        if (v == off)     { apply_status(GUIDE_LOST, 0); }
        else if (v == on) { apply_status(GUIDE_ALL_ON, 0); }
        else              { apply_status(GUIDE_NORMAL, v); }
    }
    return 0;
}

/* 정렬 회전은 라인이 사라지는 것이 정상이다. 오류로 치지 않고 위치와 상태만 고친다 */
static void on_turn_led(const guide_rx_t *rx)
{
    guide_out_t out;

    store_led(rx);
    guide_track(rx, 0, D.backward, &out);
    D.guide_all_off = (int16_t)(out.status == GUIDE_LOST);
    D.guide_all_on = (int16_t)(out.status == GUIDE_ALL_ON);
    if (out.status == GUIDE_NORMAL) { D.guide_pos = out.pos; }
}

/* 원격 조종: 'J' 응답 가이드 칸·편차만 고친다. 오류 판정·추적 상태·출발 판정 없음(원격은 가이드로 조향하지 않는다) */
static void on_remote_led(const guide_rx_t *rx)
{
    guide_out_t out;
    float v;

    store_led(rx);
    guide_track(rx, 0, D.backward, &out);
    v = (float)out.pos * guide_h_scale();
    D.guide_pos = (out.s == 0u) ? 0 : (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
    remote_guide(out.s, out.e);
}

static void on_rx(const guide_rx_t *rx)
{
    /* 'h' 전용 소스의 'a' 는 튜닝 배율 짝에만 쓴다. 조향 위치·오류 판정·추적 상태는 'h' 그대로 */
    int a_pair_only = (rx->kind == GUIDE_RX_POSITION) && guide_source_led();
    guide_out_t out;

    /* 나쁜 응답('S'·체크섬·형식)은 센서 폭·추적 상태를 덮지 않는다(폭은 그 응답에 없다) */
    if ((rx->kind == GUIDE_RX_POSITION) || (rx->kind == GUIDE_RX_LED)) {
        D.guide_wide = rx->wide;
        if ((rx->kind == GUIDE_RX_POSITION) && !a_pair_only) { D.guide_track = GUIDE_TRK_NORMAL; }
    }
    if (remote_active()) {
        if (rx->kind == GUIDE_RX_LED) { on_remote_led(rx); }
        return;
    }
    /* 정렬 회전 중 'S' 같은 응답은 오류로 세지 않는다. 라인이 없으면 회전이 258 로 끝난다 */
    if (D.tape_align && D.flag_turn) {
        if (rx->kind == GUIDE_RX_LED) { on_turn_led(rx); }
        return;
    }
    switch (rx->kind) {
    case GUIDE_RX_POSITION:
        D.guide_vert = rx->vert;
        if (!a_pair_only) { apply_status(rx->status, rx->pos); }
        if (tune_active()) { tune_on_a(rx->status, rx->pos); }
        break;
    case GUIDE_RX_LED:
        if (on_led(rx, &out)) { if (tune_active()) { tune_on_h(rx, &out); } }
        else if (tune_active()) { tune_on_h(rx, 0); }
        break;
    case GUIDE_RX_SENSOR_ERR:
        range_error(ERR_GUIDE_SENSOR, 0);
        break;
    case GUIDE_RX_BAD_FORMAT:
        range_error(ERR_GUIDE_COMM, 0);
        break;
    default:
        return;                     /* 체크섬 실패는 guide 모듈이 센다 */
    }
    /* 첫 유효 응답이 주행 시작 신호다 */
    if (D.flag_ready) {
#if AGV_DEV_TESTS
        if (param_get(P_DEV_TEST) != 0) { param_tst_apply(); }   /* TST 시험을 주행마다 다시 건다(0 은 시험 스위치를 건드리지 않는다) */
        if (tune_active()) { param_tst = 0; }    /* TST 시험은 튜닝 주행에 걸지 않는다 */
#endif
        D.control = RUN_DRIVE;
        D.flag_run = 1;
        D.flag_ready = 0;
    }
}

static void send_cmd(uint16_t c)
{
    uint16_t buf[4];

    buf[0] = FRAME_STX;
    buf[1] = c;
    buf[2] = frame_checksum(&buf[1], 1);
    buf[3] = FRAME_ETX;
    (void)hal_sci_send(HAL_SCI_B, buf, 4);
}

static void send_request(void)
{
    uint16_t tape = (uint16_t)((D.tape_stop_kind != 0) || (D.tape_turn_dir != 0) || D.tape_align || run_move_tape_on());
    uint16_t branch = (uint16_t)((D.branch_start != 0) && (D.branch_step != 3));
    int h;

    /* 테이프·분기는 'H' 우선. 튜닝 측정 중에는 위치 소스와 무관하게 'A'/'H' 를 번갈아 배율 짝을 만든다 */
    if (tape || branch)                      { h = 1; }
    else if (tune_active() && tune_measuring()) { h = tune_want_h(); }
    else                                     { h = guide_want_h(D.branch_start, D.branch_step); }
    send_cmd(h ? 'H' : 'A');
    if (guide_on_request() != 0) { D.stop_err = ERR_GUIDE_COMM; }
}

void guide_poll(void)
{
    uint16_t byte, n;
    guide_rx_t rx;

    /* 정렬 회전은 좌우 크기가 같아 보인다. 직진으로 치지 않는다 */
    (void)guide_straight_tick(D.rpm[0], D.rpm[1], D.flag_turn ? 0x7FFF : P.min_speed);
    if (D.backward != s_prev_back) {
        if (s_prev_back != PREV_UNKNOWN) { guide_on_sensor_switch(); }
        s_prev_back = D.backward;
    }
    if (gresp_busy()) { return; }    /* 응답 시험(t3.7)·스캔 주기 시험 라인 확인(t3.8)이 SCI-B 를 쓴다. 끝나면 평상시대로 */
    if (gscan_fast()) {              /* t3.8 회전: 시험이 바로 재요청한다. 마지막 응답 하나로 평상시처럼 제어한다 */
        if (gscan_take(&rx)) { on_rx(&rx); }
        return;
    }
    n = hal_sci_take_errors(HAL_SCI_B);
    if (n != 0u) { log_event(LOG_SCI_ERROR, HAL_SCI_B, (int16_t)n); }

    while (hal_sci_rx(HAL_SCI_B, &byte)) {
        if (D.ui_mode == UI_PARAM)       { (void)link_send(&byte, 1); }   /* PC 설정 도구 중계 */
        else if (guide_feed(byte, &rx))  { on_rx(&rx); }
    }
    if ((guide_comm_error() != 0) && !remote_active()) { D.stop_err = ERR_GUIDE_COMM; }   /* 원격 중 받은 깨진 응답은 나갈 때 지운다 */

    if (D.flag_ready && (D.turn_pulses == 0)) {
        s_ready_cnt++;
        if (s_ready_cnt >= RUN_READY_TIMEOUT) { D.stop_err = ERR_GUIDE_RANGE; }
    }
    if (D.flag_ready || D.flag_run || (D.flag_turn && D.tape_align)) { send_request(); }
    else if (remote_active()) { send_cmd('H'); }   /* 원격: 'J' 응답 가이드 칸. 두절 감시 없음(가이드 없이도 조종) */
}
