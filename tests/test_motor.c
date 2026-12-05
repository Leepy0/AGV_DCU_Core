/* test_motor.c - rpm 피드백, 속도 PI, S커브, 주행 단계 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "agv/branch.h"
#include "agv/guide.h"
#include "agv/motor.h"
#include "agv/steer.h"
#include "agv/stop.h"
#include "fakes.h"

#define D agv_drive
#define P param_dv

static void setup(void)
{
    fake_reset();
    fake_params();
    memset(&D, 0, sizeof(D));
    motor_reset();
    stop_reset();
    steer_reset();
    { guide_cfg_t gc; guide_cfg_default(&gc); guide_configure(&gc); }   /* h 배율 1(부팅과 같게) */
    D.ui_mode = UI_AUTO;
    D.control = RUN_DRIVE;
    D.step = DRIVE_CHANGE_SPEED;
    D.flag_run = 1;
    D.speed_cmd = P.low_speed;
}

/* 바퀴 모형 (가)(앱 analysis/speedloop 맞춤, test_curve·test_stop 의 토크 모형): 0.64 rpm/DAC, τ 10.7 ms, 순수 지연 6.2 ms.
 * tau 는 관성 배율(speedloop Plant.scaled)을 건 시정수. 1 ms 칸으로 적분하고 모터 12펄스/회전마다 주기를 넣는다 */
static struct { float x[2], tq[2], acc[2], tau; } s_wh;

static void wheel_tick(void)
{
    for (uint16_t i = 0; i < 2; i++) {
        float tq = (float)D.tq_cmd[i];
        for (int m = 0; m < 10; m++) {
            s_wh.x[i] += (0.64f * ((m < 6) ? s_wh.tq[i] : tq) - s_wh.x[i]) * (0.001f / s_wh.tau);
            if (s_wh.x[i] <= 5.0f) { continue; }
            s_wh.acc[i] += s_wh.x[i] * (12.0f / 60000.0f);
            while (s_wh.acc[i] >= 1.0f) {
                s_wh.acc[i] -= 1.0f;
                motor_encoder_pulse(i);
                D.period[i] = (int32_t)(500000000.0f / s_wh.x[i]);
            }
        }
        s_wh.tq[i] = tq;
    }
}

/* 합 포화(PI + FF·지령을 [0, 4000] 으로 자름)를 모형 (가)로 본다.
 * kind 0(τ 10.7 ms): 1800 rpm 직진에서 바깥 바퀴(왼쪽) 지령을 틱당 50 씩 2800 까지(모형 최고 2560 위) 올려 0.5 s 두고 틱당 50 씩 내린다.
 *   stuck = 내리기 시작한 뒤 토크 4000 틱 수, rel = 내리기 시작부터 처음 4000 아래가 될 때까지 틱(지령이 2560 아래로 오는 데 5틱)
 * kind 1: 2363 rpm(25 m/min)에서 틱당 60 rpm(DCC 60) 일정 감속으로 바닥 150 에 닿아 머문다. 맞춘 τ 10.7 ms 로는 합이 0 아래로
 *   잘리지 않아(감속 20~60, 고치기 전후 토크 0 틱 0) 관성 9.3배(τ 0.1 s, test_curve 기본 바퀴 시정수)로 본다.
 *   stuck = 감속 시작부터 토크 0 틱 수, rel = 바닥에 닿은 뒤 토크 0 틱 수, vmin = 바닥에 닿은 뒤 바퀴 최저 rpm */
static void sat_run(int kind, int *stuck, int *rel, float *vmin)
{
    int16_t v = kind ? 2363 : 1800, add = 0;
    int t, t0 = kind ? 150 : 220, on = -1;
    setup();
    memset(&s_wh, 0, sizeof(s_wh));
    s_wh.tau = kind ? 0.1f : 0.0107f;
    D.control = kind ? RUN_TURN : RUN_DRIVE;
    *stuck = 0;
    *rel = 0;
    *vmin = 1e9f;
    for (t = 0; t < 450; t++) {
        if (kind == 0) {
            if ((t >= 150) && (t < 170))     { add = (int16_t)(add + 50); }
            else if ((t >= t0) && (add > 0)) { add = (int16_t)(add - 50); }
            D.add_speed_l = add;
        }
        else if (t >= t0) { v = (int16_t)((v > 210) ? (v - 60) : 150); }
        wheel_tick();
        motor_feedback_update();
        motor_speed_pi(v);
        if (t < t0) { continue; }
        if (kind == 0) {
            if (D.tq_cmd[0] == 4000) { (*stuck)++; }
            else if (on < 0) { on = t; *rel = t - t0; }
        }
        else {
            if (D.tq_cmd[0] == 0) { (*stuck)++; }
            if ((v == 150) && (on < 0)) { on = t; }
            if (on >= 0) {
                if (D.tq_cmd[0] == 0) { (*rel)++; }
                if (s_wh.x[0] < *vmin) { *vmin = s_wh.x[0]; }
            }
        }
    }
}

#if AGV_DEV_TESTS
/* 조향 여유 확보(motor.h motor_hr, 개발 이미지만) 모의. 주행 단계(motor_drive_step)·S커브·속도 PI 는 실제 코드, 조향은 열린 고리(add_speed_l = +add, _r = -add).
 * 바퀴 kind 0 = 지령 1차 지연 tau + 최고 rpm vmax(전압 상한: 그 위로 못 간다, 토크 지령은 안 본다),
 *      kind 1 = 모형 (가)(0.64 × g rpm/DAC, tau, 순수 지연 6.2 ms. 최고 = 0.64 × g × 4000). 1 ms 칸, 펄스마다 rpm 잡음 ±noise(고른 분포).
 * slew 0 아니면 kind 0 바퀴 가속 한계 rpm/s(무거운 짐·전류 한계) */
static struct { int kind; float x[2], tq[2], acc[2], tau, g, vmax, noise, slew; uint32_t rnd, hash; int sat; } s_hm;

static float hm_rand(void) { s_hm.rnd = s_hm.rnd * 1103515245u + 12345u; return (float)((s_hm.rnd >> 8) & 0xFFFFu) / 32768.0f - 1.0f; }

static void hm_setup(int kind, int16_t speed, int16_t v0, int16_t off)
{
    setup();
    memset(&s_hm, 0, sizeof(s_hm));
    s_hm.kind = kind;
    s_hm.tau = kind ? 0.0107f : 0.1f;
    s_hm.g = 1.0f;
    s_hm.vmax = 1e9f;
    s_hm.rnd = 1u;
    s_hm.hash = 2166136261u;
    motor_hr_off = off;
    D.p_kp = (float)param_gain(P_STEER_KP);   /* 부팅·주행 시작이 넣는 값(60). setup 이 D 를 지웠다 */
    D.speed_cmd = speed;
    if (v0 > 0) {               /* 순항에서 시작: 바퀴도 그 속도 */
        D.step = DRIVE_CRUISE;
        D.vin_out = D.last_input = D.cur_speed = v0;
        s_hm.x[0] = s_hm.x[1] = (float)v0;
    }
}

static void hm_tick(int16_t add)
{
    for (uint16_t i = 0; i < 2; i++) {
        float tq = (float)D.tq_cmd[i];
        for (int m = 0; m < 10; m++) {
            if (s_hm.kind == 0) {
                float d = ((float)D.w_cmd[i] - s_hm.x[i]) * (0.001f / s_hm.tau);
                if ((s_hm.slew > 0.0f) && (d > s_hm.slew * 0.001f)) { d = s_hm.slew * 0.001f; }
                s_hm.x[i] += d;
                if (s_hm.x[i] > s_hm.vmax) { s_hm.x[i] = s_hm.vmax; }
            }
            else { s_hm.x[i] += (0.64f * s_hm.g * ((m < 6) ? s_hm.tq[i] : tq) - s_hm.x[i]) * (0.001f / s_hm.tau); }
            if (s_hm.x[i] <= 5.0f) { continue; }
            s_hm.acc[i] += s_hm.x[i] * (12.0f / 60000.0f);
            while (s_hm.acc[i] >= 1.0f) {
                s_hm.acc[i] -= 1.0f;
                motor_encoder_pulse(i);
                D.period[i] = (int32_t)(500000000.0f / (s_hm.x[i] + ((s_hm.x[i] > 600.0f) ? s_hm.noise * hm_rand() : 0.0f)));
            }
        }
        s_hm.tq[i] = tq;
    }
    motor_feedback_update();
    D.add_speed_l = add;
    D.add_speed_r = (int16_t)-add;
    motor_drive_step();
    for (int i = 0; i < 2; i++) {
        s_hm.hash = (s_hm.hash ^ (uint16_t)D.w_cmd[i]) * 16777619u;
        s_hm.hash = (s_hm.hash ^ (uint16_t)D.tq_cmd[i]) * 16777619u;
        if (D.tq_cmd[i] >= 4000) { s_hm.sat++; }
    }
}

#endif

int main(void)
{
    int16_t v, a;

    /* 피드백: 주기 → rpm, 평균, IIR */
    setup();
    D.period[0] = 500000;
    D.period[1] = 250000;
    for (int i = 0; i < 6; i++) {
        motor_encoder_pulse(0);
        motor_encoder_pulse(1);
        motor_feedback_update();
        assert(motor_idle_ticks(0) == 0 && motor_fresh_pulse(1) == 1);
    }
    assert(D.rpm[0] == 1000 && D.rpm[1] == 2000);
    assert(D.rpm_avg[0] == 1000 && D.rpm_avg[1] == 2000);
    /* 펄스가 끊기면 경과 틱 상한으로 내려간다 */
    motor_feedback_update();
    assert(motor_idle_ticks(0) == 1 && motor_fresh_pulse(0) == 0);
    assert(D.rpm[0] == 500);            /* min(1000, 500/1) */
    motor_feedback_update();
    assert(D.rpm[0] == 250);
    for (int i = 0; i < 12; i++) { motor_feedback_update(); }
    assert(motor_idle_ticks(0) == 14 && D.rpm[0] == 35);
    motor_feedback_update();
    assert(D.rpm[0] == 0);              /* QUIET 15 틱 */
    /* 스파이크는 직전값 유지. 3500 은 통과 */
    motor_encoder_pulse(0);
    D.period[0] = 142857;               /* 3500 */
    motor_feedback_update();
    assert(D.rpm[0] == 3500);
    motor_encoder_pulse(0);
    D.period[0] = 142000;
    motor_feedback_update();
    assert(D.rpm[0] == 3500);
    /* 주기 0 이면 0 */
    motor_encoder_pulse(0);
    D.period[0] = 0;
    motor_feedback_update();
    assert(D.rpm[0] == 0);
    /* 유휴 카운터 상한 */
    for (int i = 0; i < 1100; i++) { motor_feedback_update(); }
    assert(motor_idle_ticks(0) == 1000);
    /* 스파이크 컷 = max(3500, 지령 × 5/4 + 600): 곡선 바깥 바퀴 지령 3562 에서 3600 은 쓰고 9000 은 버린다 */
    setup();
    D.w_cmd[0] = 3562;
    motor_encoder_pulse(0); D.period[0] = 138888; motor_feedback_update();     /* 3600 */
    assert(D.rpm[0] == 3600);
    motor_encoder_pulse(0); D.period[0] = 55555;  motor_feedback_update();     /* 9000 */
    assert(D.rpm[0] == 3600 && motor_raw_rpm(0) == 9000);
    motor_spike_set(3550);                                                     /* 시험이 준 컷은 지령과 무관 */
    motor_encoder_pulse(0); D.period[0] = 135135; motor_feedback_update();     /* 3700 */
    assert(D.rpm[0] == 3600);
    motor_spike_set(0);
    D.w_cmd[0] = 0;                                                            /* 지령 0 이면 바닥 3500 */
    motor_encoder_pulse(0); D.period[0] = 166666; motor_feedback_update();     /* 3000 */
    assert(D.rpm[0] == 3000);
    motor_encoder_pulse(0); D.period[0] = 138888; motor_feedback_update();     /* 3600 */
    assert(D.rpm[0] == 3000);

    /* 속도 PI(기본: 1표본 되먹임, 피드포워드 고정): 게인, 토크 상한 4000, 음수 없음. 되먹임은 feedback_update 가 쓴다 */
    setup();
    D.control = RUN_TURN;
    motor_feedback_update();                    /* 되먹임 0 */
    motor_speed_pi(100);
    assert(D.w_cmd[0] == 100 && D.w_err[0] == 100);
    assert(D.iref_it[0] == MOTOR_SPEED_KI * 100.0f);
    assert(D.tq_cmd[0] == (int16_t)((MOTOR_SPEED_KP * 100.0f + D.iref_it[0]) + MOTOR_SPEED_FF * 100.0f));
    for (int i = 0; i < 3000; i++) { motor_speed_pi(3000); }
    /* 합 포화: PI 몫은 4000 - FF·지령까지(v0.48.0, 예전은 PI 단독 4000) */
    assert(D.tq_cmd[0] == 4000 && D.tq_cmd[1] == 4000 && D.w_pi_out[0] == 4000.0f - MOTOR_SPEED_FF * 3000.0f);
    /* 포화 해소 뒤 적분이 묶여 있어 곧 내려온다 (anti-windup) */
    motor_encoder_pulse(0);
    D.period[0] = 166666;                       /* 3000 rpm */
    motor_feedback_update();
    for (int i = 0; i < 200; i++) { motor_speed_pi(10); }
    assert(D.tq_cmd[0] == 0);
    /* 지령 0 이면 PI 초기화 */
    motor_speed_pi(0);
    assert(D.iref_it[0] == 0.0f && D.w_pi_out[0] == 0.0f && D.w_err[0] == 0);
    /* 주행은 Add_speed 합산, 음수는 0 */
    D.control = RUN_DRIVE;
    D.add_speed_l = 50;
    D.add_speed_r = -300;
    motor_speed_pi(200);
    assert(D.w_cmd[0] == 250 && D.w_cmd[1] == 0);
    /* 준비 상태는 w_cmd 를 건드리지 않는다 */
    D.control = RUN_READY;
    D.w_cmd[0] = 77;
    motor_speed_pi(200);
    assert(D.w_cmd[0] == 77);

    /* 조그 분기 */
    setup();
    D.control = RUN_JOG;
    D.jog_bits = 0xB;
    D.add_speed_l = 0;
    D.add_speed_r = 120;
    D.rpm_avg[0] = 55;
    motor_speed_pi(500);
    assert(D.w_cmd[0] == 0 && D.rpm_avg[0] == 0 && D.w_cmd[1] == 120);
    D.jog_bits = 0x7;
    D.add_speed_l = 90;
    D.add_speed_r = 0;
    motor_speed_pi(500);
    assert(D.w_cmd[0] == 90 && D.w_cmd[1] == 0);
    D.jog_bits = 0xE;
    D.add_speed_l = 10;
    D.add_speed_r = 20;
    motor_speed_pi(500);
    assert(D.w_cmd[0] == 510 && D.w_cmd[1] == 520);
    D.jog_left_only = 1;
    D.jog_stopping = 1;
    motor_speed_pi(500);
    assert(D.w_cmd[0] == 0 && D.w_cmd[1] == 520);

    /* S커브 예전 저크(SCV_JERK_OLD, 위험 감속. 레거시와 같은 출력): 저속 가속 상한 ACC/2, 목표 도달, 오버슈트 없음, 가속도 연속 */
    setup();
    v = 0; a = 0;
    { int16_t prev_a = 0;
      for (int i = 0; i < 5000 && v != 2000; i++) {
          int16_t before = v;
          motor_scv_core(2000, &v, 60, 60, 500, 300, 300, SCV_JERK_OLD, &a);
          assert(v <= 2000 && v >= before);
          if (v != 2000) { assert((a - prev_a <= 7) && (a - prev_a >= -7)); }     /* jerk = 60/8 */
          if (before <= 500) { assert(a <= 30); }
          prev_a = a;
      }
      assert(v == 2000 && a == 0); }
    /* 감속 저속 구간 상한 20, Vin 0 이면 바닥 아래에서 0 */
    { int16_t max_dec_low = 0;
      for (int i = 0; i < 5000 && v != 0; i++) {
          int16_t before = v;
          motor_scv_core(0, &v, 60, 60, 500, 300, 300, SCV_JERK_OLD, &a);
          if (before <= 600 && (before - v) > max_dec_low && v != 0) { max_dec_low = (int16_t)(before - v); }
          assert(v >= 0);
      }
      assert(v == 0 && a == 0);
      assert(max_dec_low <= 60); }
    /* 바닥 아래 0 으로 한 번에(예전 계단)는 v0.40.0 에서 뺐다: 예전 저크도 감속도를 풀며 0 에 닿는다 */
    v = 299; a = -3;
    motor_scv_core(0, &v, 10, 20, 500, 100, 300, SCV_JERK_OLD, &a);
    assert(v > 0 && v < 299);
    /* 정지 상태에서 가속도 리셋 */
    v = 0; a = 40;
    motor_scv_core(100, &v, 8, 20, 500, 100, 0, SCV_JERK_OLD, &a);
    assert(a == 1);
    /* 저속 구간 가속 한계 max(5, ACC/2): ACC 50·LOS 31 에서 0 → 400 rpm 이 예전(5) 의 1/3 이하, 첫 틱은 저크로 오른다 */
    { int16_t llow = (int16_t)(31.0f * P.one_meter_rpm / 2.0f);
      int t_new = 0, t_old = 0;
      assert(llow > 400);
      v = 0; a = 0;
      for (; t_new < 1000 && v < 400; t_new++) {
          int16_t prev_a = a;
          motor_scv_core(2000, &v, 50, 50, llow, 300, 300, SCV_JERK_OLD, &a);
          assert(a - prev_a <= 50 / 2 / 8 && a <= 25);   /* 저크 = (ACC/2)/8, 급발진 없음 */
          if (t_new == 0) { assert(a <= 3); }
      }
      v = 0; a = 0;
      for (; t_old < 1000 && v < 400; t_old++) { motor_scv_core(2000, &v, 5, 50, llow, 300, 300, SCV_JERK_OLD, &a); }
      printf("scv 0->400 rpm: ACC 50 %d ticks, low 5 %d ticks\n", t_new, t_old);
      assert(v >= 400 && t_new * 3 <= t_old);
      /* 작은 ACC(4)는 그대로 4 */
      v = 0; a = 0;
      for (int i = 0; i < 200; i++) { motor_scv_core(2000, &v, 4, 50, llow, 300, 300, SCV_JERK_OLD, &a); assert(a <= 4); }
      assert(a == 4);
      /* LG b10(QUIRK_LOW_ACC): 예전처럼 저속 구간 5 */
      assert(param_set(P_LEGACY_QUIRKS, QUIRK_LOW_ACC) == 0);
      v = 0; a = 0;
      for (int i = 0; i < 40; i++) { motor_scv_core(2000, &v, 50, 50, llow, 300, 300, SCV_JERK_OLD, &a); assert(a <= 5); }
      assert(param_set(P_LEGACY_QUIRKS, 0) == 0); }

    /* 새 저크(기본): 2.4 rpm/틱² 고정, DCC 는 상한. 31 m/min(2930 rpm) 은 25틱 만에 60, 6 m/min(567) 은 상한 전에 풀려 √(2.4 × 567) ≈ 37,
     * 목표 0 이면 바닥에서 뛰지 않고 감속도를 풀며 0 에 닿는다(stop_floor 300 이어도). LG b11 로 되살리던 예전 저크는 버렸다 */
    for (int q = 0; q < 1; q++) {
        static const int16_t dv[3] = { 567, 2930, 189 };
        for (int c = 0; c < 3; c++) {
            int16_t peak = 0, prev_a = 0, jmax = 0, last = 0;
            int t = 0, t60 = -1;
            v = dv[c]; a = 0;
            for (; (t < 500) && (v != 0); t++) {
                int16_t before = v;
                motor_scv_core(0, &v, 60, 60, 500, 300, 300, 0, &a);
                assert(v >= 0 && v <= before);
                if (abs(a - prev_a) > jmax) { jmax = (int16_t)abs(a - prev_a); }
                if (-a > peak) { peak = (int16_t)(-a); }
                if ((t60 < 0) && (a == -60)) { t60 = t; }
                last = (int16_t)(before - v);
                prev_a = a;
            }
            printf("scv %s %4d -> 0 rpm: %d ticks, peak %d, jerk %d, end step %d\n", q ? "old" : "new", dv[c], t, peak, jmax, last);
            assert(v == 0 && a == 0);
            if (q) { assert(last > 100); continue; }       /* 예전: 바닥(300) 아래에서 0 으로 한 번에 */
            assert(jmax <= 3 && last <= 3);
            if (c == 0) { assert(peak >= 34 && peak <= 41); }
            if (c == 1) { assert(peak == 60 && t60 >= 23 && t60 <= 26); }
        }
        /* 가속도 같다: 0 → 2000, 저속 구간(llow 500 아래) 상한 ACC/2 = 30 */
        v = 0; a = 0;
        { int16_t prev_a = 0;
          for (int i = 0; (i < 500) && (v != 2000); i++) {
              int16_t before = v;
              motor_scv_core(2000, &v, 60, 60, 500, 300, 300, 0, &a);
              assert(v >= before && v <= 2000 && a - prev_a <= (q ? 7 : 3));
              if (before <= 500) { assert(a <= 30); }
              prev_a = a;
          } }
        assert(v == 2000 && a == 0);
    }
    assert(param_set(P_LEGACY_QUIRKS, 0) == 0);
    /* 주행 저크 = min(2.4, 예전 한계/8): 0 ↔ 2930 rpm(31 m/min), llow 500. 어느 한계에서도 최고 저크가 예전 이하 */
    { static const int16_t lims[7] = { 8, 20, 37, 58, 20, 40, 60 };
      for (int c = 0; c < 7; c++) {
          int16_t jm[2] = { 0, 0 }, dec = (int16_t)(c >= 4);
          for (int q = 0; q < 2; q++) {
              int16_t prev_a = 0;
              v = dec ? 2930 : 0; a = 0;
              for (int i = 0; (i < 3000) && (v != (dec ? 0 : 2930)); i++) {
                  motor_scv_core(dec ? 0 : 2930, &v, lims[c], lims[c], 500, 300, 0, (int16_t)(q ? SCV_JERK_OLD : 0), &a);
                  if ((v != (dec ? 0 : 2930)) && (abs(a - prev_a) > jm[q])) { jm[q] = (int16_t)abs(a - prev_a); }
                  prev_a = a;
              }
              assert(v == (dec ? 0 : 2930));
          }
          printf("scv jerk %s %2d: old %d new %d\n", dec ? "DCC" : "ACC", lims[c], jm[1], jm[0]);
          assert(jm[0] <= jm[1]);
      } }

    /* 주행 단계: 400 → 401 정속 */
    setup();
    for (int i = 0; i < 5000 && D.step == DRIVE_CHANGE_SPEED; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_CRUISE && D.vin_out == D.speed_cmd);
    motor_drive_step();
    assert(D.last_input == D.speed_cmd && D.scv_accel == 0);

    /* 위험 감속 404: 트리거, 목표 Low×0.7, 재정렬 10틱, 405, 플래그 해제 */
    D.guide_pos = 10;
    motor_drive_step();
    assert(D.step == DRIVE_RISK_STOP && D.risk_stop == 1);
    /* 위험 감속은 예전 저크(DCC 60/8 = 7 rpm/틱²). 새 저크면 4틱 뒤 -9 */
    assert(D.scv_accel == -7);
    for (int i = 0; i < 3; i++) { motor_drive_step(); }
    assert(D.scv_accel == -28);
    for (int i = 0; i < 2000; i++) { motor_drive_step(); }
    assert(D.vin_out == (int16_t)((float)P.low_speed * 0.7f));
    D.guide_pos = 3;
    for (int i = 0; i < 9; i++) { motor_drive_step(); assert(D.step == DRIVE_RISK_STOP); }
    D.guide_pos = 4;
    motor_drive_step();
    assert(D.guide_realign_cnt == 0);          /* 끊기면 다시 센다 */
    D.guide_pos = -3;
    for (int i = 0; i < 10; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_RISK_RESUME);
    D.guide_pos = 0;
    for (int i = 0; i < 2000 && D.step == DRIVE_RISK_RESUME; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_CRUISE && D.risk_stop == 0 && D.vin_out == D.speed_cmd);

    /* 지령이 Low×0.7 보다 낮으면(예: Low 31, 지령 20 m/min) 위험 감속이 속도를 올리지 않고, 편차가 돌아오면 풀린다 */
    setup();
    D.speed_cmd = (int16_t)((long)P.low_speed * 20 / 31);
    assert(D.speed_cmd < (int16_t)((float)P.low_speed * 0.7f) && D.speed_cmd >= P.llow_speed);
    for (int i = 0; i < 5000 && D.step != DRIVE_CRUISE; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_CRUISE && D.vin_out == D.speed_cmd);
    D.guide_pos = 12;
    motor_drive_step();
    assert(D.step == DRIVE_RISK_STOP && D.risk_stop == 1);
    for (int i = 0; i < 2000; i++) { motor_drive_step(); assert(D.vin_out <= D.speed_cmd && D.step == DRIVE_RISK_STOP); }
    assert(D.vin_out == D.speed_cmd);
    D.guide_pos = 2;
    for (int i = 0; i < 2000 && D.step != DRIVE_CRUISE; i++) { motor_drive_step(); assert(D.vin_out <= D.speed_cmd); }
    assert(D.step == DRIVE_CRUISE && D.risk_stop == 0 && D.vin_out == D.speed_cmd);

    /* 위험 감속 중 선을 잃으면 위치 0 이라도 재정렬로 세지 않는다(선 없이 재가속하지 않는다) */
    setup();
    for (int i = 0; i < 5000 && D.step != DRIVE_CRUISE; i++) { motor_drive_step(); }
    D.guide_pos = 12;
    motor_drive_step();
    assert(D.step == DRIVE_RISK_STOP);
    D.guide_pos = 0;
    D.guide_all_off = 1;
    for (int i = 0; i < 100; i++) { motor_drive_step(); assert(D.step == DRIVE_RISK_STOP && D.guide_realign_cnt == 0); }
    D.guide_all_off = 0;
    for (int i = 0; i < 10; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_RISK_RESUME);

    /* 위험 감속·재가속 중 속도 지령(태그 속도·ACS·교차선 찾기: speed_cmd + DRIVE_CHANGE_SPEED)이 단계를 덮어도 편차가 돌아올 때까지
     * 위험 감속을 이어 가고 새 지령은 따른다. 편차 4~9단위(진입 10 아래, 재정렬 3 위)는 다시 들어가지 않으므로 덮이면 풀렸다.
     * 장애물·일시정지는 위험 감속 표시를 내린다 */
    setup();
    for (int i = 0; i < 5000 && D.step != DRIVE_CRUISE; i++) { motor_drive_step(); }
    D.guide_pos = 12;
    motor_drive_step();
    assert(D.step == DRIVE_RISK_STOP && D.risk_stop == 1);
    D.guide_pos = 6;
    D.speed_cmd = P.target_speed;
    D.step = DRIVE_CHANGE_SPEED;
    for (int i = 0; i < 2000; i++) {
        int16_t v = D.vin_out;
        motor_drive_step();
        assert(D.step == DRIVE_RISK_STOP && D.vin_out <= v);
    }
    assert(D.vin_out == (int16_t)((float)P.low_speed * 0.7f));
    D.guide_pos = 0;
    for (int i = 0; i < 10; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_RISK_RESUME && D.risk_stop);
    D.speed_cmd = P.low_speed;
    D.step = DRIVE_CHANGE_SPEED;
    motor_drive_step();
    assert(D.step == DRIVE_RISK_RESUME && D.risk_stop);
    for (int i = 0; i < 2000 && D.step == DRIVE_RISK_RESUME; i++) { motor_drive_step(); }
    assert(D.step == DRIVE_CRUISE && D.risk_stop == 0 && D.vin_out == P.low_speed);
    D.guide_pos = 12;
    motor_drive_step();
    assert(D.step == DRIVE_RISK_STOP && D.risk_stop == 1);
    D.pause_stop = 1;
    motor_drive_step();
    assert(D.step == DRIVE_OBS_STOP && D.risk_stop == 0);
    D.pause_stop = 0;
    stop_reset();

#if AGV_START_ALIGN
    /* 출발 정렬 단계: 속도 상한 = |위치| ≤ 3 LLOW, ≥ 10·선 없음 SPN, 사이는 곧게(늘 때는 2단위 늦게). 지령은 그대로, 위험 감속에 안 들어간다 */
    {
        static const struct { int16_t pos, off, num; } st[6] = {
            { 12, 0, -1 }, { 6, 0, 3 }, { 3, 0, 0 }, { 5, 0, 0 }, { 7, 0, 2 }, { 0, 1, -1 } };   /* num: (편차 - 3) 칸, -1 = SPN */
        setup();
        D.start_align = DRIVE_ALIGN_HOLD;
        D.vin_out = D.last_input = P.llow_speed;
        D.guide_pos = 12;
        motor_drive_step();
        assert((D.step != DRIVE_RISK_STOP) && !D.risk_stop);
        for (int k = 0; k < 6; k++) {
            int16_t want = (st[k].num < 0) ? P.min_speed
                         : (int16_t)(P.llow_speed - (int32_t)(P.llow_speed - P.min_speed) * st[k].num / 7);
            D.guide_pos = st[k].pos;
            D.guide_all_off = st[k].off;
            for (int i = 0; i < 2000; i++) { motor_drive_step(); assert((D.step != DRIVE_RISK_STOP) && (D.vin_out <= D.speed_cmd)); }
            assert((D.vin_out == want) && (D.speed_cmd == P.low_speed));
        }
        D.guide_all_off = 0;
        D.guide_pos = 0;
        D.start_align = 0;      /* 단계가 끝나면 지령까지 */
        for (int i = 0; i < 2000; i++) { motor_drive_step(); }
        assert(D.vin_out == P.low_speed);
    }
#endif

    /* 트리거 조건: 저속이면 위험 감속 안 함 */
    setup();
    D.vin_out = (int16_t)(P.llow_speed - 1);
    D.guide_pos = 12;
    motor_drive_step();
    assert(D.step != DRIVE_RISK_STOP);
    /* 정지 중이면 안 함 */
    setup();
    D.vin_out = P.low_speed;
    D.flag_stopping = 1;
    D.guide_pos = 12;
    motor_drive_step();
    assert(D.step != DRIVE_RISK_STOP);

    /* 장애물: 402 진입과 281, 해제 뒤 재출발 */
    setup();
    D.step = DRIVE_CRUISE;
    D.obs_use = 1;
    D.vin_out = D.last_input = P.low_speed;
    D.obs_f = 1;
    motor_drive_step();
    assert(D.step == DRIVE_OBS_STOP && D.obs_on == 1 && D.action_err == ERR_OBSTACLE);
    assert(stop_reason() == STOP_REASON_OBSTACLE);
    /* OBS_OFF_AUTO(2) 는 끈 것과 같다 */
    setup();
    D.step = DRIVE_CRUISE;
    D.obs_use = 2;
    D.vin_out = D.last_input = P.low_speed;
    D.obs_f = 1;
    motor_drive_step();
    assert(D.step != DRIVE_OBS_STOP && D.obs_on == 0 && D.action_err == 0 && stop_reason() != STOP_REASON_OBSTACLE);
    /* 전진 중 후방 센서는 무시 */
    setup();
    D.obs_use = 1;
    D.obs_b = 1;
    motor_drive_step();
    assert(D.obs_on == 0);
    /* 교차로 경보 285, ACK 오류 286, 일시정지 290 */
    setup();
    D.cross_in_on = 1;
    motor_drive_step();
    assert(D.action_err == ERR_CROSS_WAIT);
    setup();
    D.cross_in_on = 1;
    D.cross_ack_error = 1;
    motor_drive_step();
    assert(D.action_err == ERR_CROSS_NO_ACK);
    setup();
    D.pause_stop = 1;
    motor_drive_step();
    assert(D.action_err == ERR_PAUSE);

    /* 정렬 회전 Step 2 */
    setup();
    D.control = RUN_TURN;
    D.tape_step = 2;
    D.tape_align = 1;
    D.turn_pulses = 2000;
    D.tape_turned = 1900;
    D.tape_target_cnt = 2000.0f;
    D.tape_max = 100;
    D.guide_pos = -3;
    (void)motor_turn_adjust();
    assert(D.tape_align == 1);                    /* -3 은 중앙이 아니다 */
    D.guide_pos = 1;
    D.vin_out = P.turn_min;
    assert(motor_turn_adjust() == 0 && D.vin_out == 0);   /* 중앙에 든 틱에 지령 0 */
    assert(D.tape_step == TAPE_STEP_SETTLE && D.tape_align == 1 && D.turn_pulses == 2000);   /* 회전은 아직 안 끝났다 */
    /* 정지 뒤 보정. side = 새 라인이 다가온 쪽. 정착 뒤 편차 pos 를 보고 한 단계씩 */
    {
        static const struct { int16_t pos, rev; } fx[2] = { { 2, 0 }, { -2, 1 } };   /* 덜 옴 → 같은 방향, 지나침 → 반대 */
        for (int c = 0; c < 2; c++) {
            int32_t t0;
            setup();
            D.control = RUN_TURN;
            D.tape_step = 2;
            D.tape_align = 1;
            D.turn_90 = 900;                   /* 1도 10 펄스 */
            D.turn_pulses = 2000;
            D.tape_turned = t0 = 1900;
            D.tape_target_cnt = D.tape_end_cnt = 2000.0f;
            D.tape_max = 100;
            D.tape_fix_end = -1;
            D.guide_pos = 4;
            assert(motor_turn_adjust() > 0 && D.tape_side == 1);
            D.guide_pos = 0;
            assert(motor_turn_adjust() == 0);
            D.guide_pos = fx[c].pos;           /* 서는 동안 미끄러졌다 */
            for (int i = 0; i < 19; i++) { assert(motor_turn_adjust() == 0 && D.tape_step == TAPE_STEP_SETTLE); }
            D.rpm[0] = 30;                     /* 바퀴가 아직 돈다: 기다린다 */
            assert(motor_turn_adjust() == 0 && D.tape_step == TAPE_STEP_SETTLE);
            D.rpm[0] = 0;
            assert(motor_turn_adjust() > 0);
            assert(D.tape_step == TAPE_STEP_FIX && D.tape_fix_rev == fx[c].rev && D.tape_fix_cnt == 1);
            assert(D.tape_stop_pos == fx[c].pos && D.tape_align == 1 && D.turn_pulses == 2000);
            for (int i = 0; i < 30; i++) { assert(motor_turn_adjust() <= (P.turn_min > STOP_MIN_RPM ? P.turn_min : STOP_MIN_RPM)); }
            D.tape_fix_turned = 20;            /* 2도 */
            D.guide_pos = 0;                  /* 가운데 0 칸에서 선다(v0.35.0. 예전은 ±1단위) */
            assert(motor_turn_adjust() == 0 && D.vin_out == 0 && D.tape_step == TAPE_STEP_SETTLE);
            for (int i = 0; i < 19; i++) { (void)motor_turn_adjust(); }
            assert(D.tape_align == 1);
            assert(motor_turn_adjust() == 0);
            assert(D.tape_align == 0 && D.turn_pulses == 0 && D.tape_fix_rev == 0);
            assert(D.tape_fix_end == 0 && D.tape_fix_cnt == 1 && D.tape_final_pos == 0);
            assert(D.tape_turned == t0 && D.system_err == 0);
        }
    }
    /* 보정 상한: 두 번 보정해도 중앙 밖이면 오류 없이 끝(1). 보정 각 5도를 넘으면 서고 끝(2). 보정 중 선을 잃으면 서고 끝(3) */
    for (int c = 1; c <= 3; c++) {
        setup();
        D.control = RUN_TURN;
        D.tape_step = TAPE_STEP_SETTLE;
        D.tape_align = 1;
        D.turn_90 = 900;
        D.turn_pulses = 2000;
        D.tape_side = 1;
        D.tape_fix_end = -1;
        D.guide_pos = 3;
        for (int k = 0; (k < 10) && D.tape_align; k++) {
            for (int i = 0; (i < 40) && (D.tape_step == TAPE_STEP_SETTLE); i++) { (void)motor_turn_adjust(); }
            if (!D.tape_align) { break; }
            assert(D.tape_step == TAPE_STEP_FIX && motor_turn_adjust() > 0);
            if (c == 1) {                     /* 중앙에 갔다가 서는 동안 다시 3 */
                D.guide_pos = 0;
                assert(motor_turn_adjust() == 0);
                D.guide_pos = 3;
            }
            else if (c == 2) {
                D.tape_fix_turned = 50;
                assert(motor_turn_adjust() > 0);
                D.tape_fix_turned = 51;
                assert(motor_turn_adjust() == 0 && D.vin_out == 0);
            }
            else {      /* 일시정지 뒤 재개처럼 몇 틱 선이 없다가 돌아오면 보정을 잇는다. 10틱 이어지면 끝 */
                D.guide_all_off = 1;
                for (int i = 0; i < 9; i++) { assert(motor_turn_adjust() > 0 && D.tape_step == TAPE_STEP_FIX); }
                D.guide_all_off = 0;
                assert(motor_turn_adjust() > 0);
                D.guide_all_off = 1;
                for (int i = 0; i < 9; i++) { assert(motor_turn_adjust() > 0 && D.tape_step == TAPE_STEP_FIX); }
                assert(motor_turn_adjust() == 0 && D.vin_out == 0 && D.tape_align == 1 && D.tape_fix_end == 3);
            }
        }
        assert(D.tape_align == 0 && D.turn_pulses == 0 && D.system_err == 0);
        assert(D.tape_fix_end == c && D.tape_fix_cnt == ((c == 1) ? 2 : 1));
    }
    /* 다가온 쪽을 모르면 보정하지 않는다(4). 정지 뒤 선이 없으면 끝(3) */
    for (int c = 0; c < 2; c++) {
        setup();
        D.control = RUN_TURN;
        D.tape_step = TAPE_STEP_SETTLE;
        D.tape_align = 1;
        D.turn_pulses = 2000;
        D.tape_fix_end = -1;
        D.guide_pos = 3;
        D.tape_side = (int16_t)c;
        D.guide_all_off = (int16_t)c;
        for (int i = 0; i < 20; i++) { assert(motor_turn_adjust() == 0); }
        if (c) {    /* 정착 뒤 선 없음도 10틱 이어져야 끝낸다 */
            assert(D.tape_align == 1 && D.tape_fix_end == -1);
            for (int i = 0; i < 9; i++) { assert(motor_turn_adjust() == 0); }
        }
        assert(D.tape_align == 0 && D.tape_fix_cnt == 0 && D.tape_fix_end == (c ? 3 : 4) && D.system_err == 0);
    }
    /* 정렬 회전 감속은 일반 회전과 같다(v0.36.0 부터 DCC). 감속 시작 각이 잡음 각보다 크면(DCC 20, 일반 센서) 라인을 보기 전에 엔코더로 미리 줄인다 */
    setup();
    (void)param_set(P_DCC, 20);
    D.control = RUN_TURN;
    D.tape_step = 1;
    D.tape_align = 1;
    D.turn_pulses = 2000;
    D.tape_total_pulse = 2000;
    D.tape_target_cnt = D.tape_end_cnt = 2000.0f;
    D.tape_max = 100;
    D.guide_all_off = 1;
    D.tape_turned = 0;
    D.vin_out = P.turn_speed;
    (void)motor_turn_adjust();
    assert(D.vin_out == P.turn_speed);
    D.tape_turned = 1990;
    { int16_t v0 = D.vin_out;
      for (int i = 0; i < 40; i++) {
          int16_t v1;
          (void)motor_turn_adjust();
          v1 = D.vin_out;
          assert((v0 - v1) <= stop_turn_dcc());
          v0 = v1;
      }
      assert(D.vin_out < P.turn_speed); }
    assert(stop_turn_dcc() == 20);
    /* 거리 감속: 회전 속도로 오다가 중앙 앞 2도 근처에서 최저 속도가 된다. 최저 속도 구간은 몇 도뿐이다 */
    {
        float rate, acc = 0.0f, at_min = -1.0f;
        int16_t vmin = 32767;
        setup();
        (void)param_set(P_DCC, 40);
        D.control = RUN_TURN;
        D.tape_step = 1;
        D.tape_align = 1;
        D.turn_90 = 2435;                     /* 휠 간격 205 cm 쯤 */
        rate = (float)D.turn_90 / 90.0f;
        D.turn_pulses = D.tape_total_pulse = 4870;
        D.tape_target_cnt = D.tape_end_cnt = 4870.0f;
        D.tape_max = (int16_t)(rate * 20.0f);
        D.guide_all_off = 1;
        D.vin_out = P.turn_speed;
        D.tape_turned = 3000;
        while (D.tape_turned < 4870) {
            (void)motor_turn_adjust();
            acc += (float)D.vin_out * (12.0f / 6000.0f) * 2.0f;   /* 두 바퀴 펄스 */
            while (acc >= 1.0f) { acc -= 1.0f; D.tape_turned++; }
            if ((at_min < 0.0f) && (D.vin_out <= P.turn_min)) { at_min = (float)D.tape_turned; }
            if (D.vin_out < vmin) { vmin = D.vin_out; }
        }
        /* v0.38.0: 엔코더 끝점으로 바닥까지 한 번에 줄이고, 그때까지 라인이 없으면 v_잡음으로 찾는다(tape_plan_min -1) */
        printf("  정렬 회전 라인 못 봄: 최저 %d rpm, 끝 속도 %d rpm(회전 속도 %d)\n", vmin, D.vin_out, P.turn_speed);
        /* 새 저크(2.4)는 바닥까지 마지막 S커브가 느려 v_잡음으로 바뀌기 전 최저가 바닥 + 21(예전 + 8) */
        assert((vmin <= stop_min_rpm() + 30) && (D.tape_plan_min == -1) && (D.vin_out > stop_min_rpm()) && (D.vin_out < P.turn_speed));
    }
    /* 편차 → 각 환산: atan(편차 mm / GD). 1단위 = 6.89 / 2 mm. GD 250, 1도 10 펄스 */
    { static const struct { int16_t pos; float lo, hi; } cv[2] = { { 15, 115.0f, 118.0f }, { 31, 229.0f, 233.0f } };
      for (int c = 0; c < 2; c++) {
          setup();
          guide_reset();
          D.control = RUN_TURN;
          D.tape_step = 1;
          D.tape_align = 1;
          D.turn_90 = 900;
          D.turn_pulses = D.tape_total_pulse = 1800;
          D.tape_target_cnt = D.tape_end_cnt = 1800.0f;
          D.tape_max = 400;
          D.tape_turned = 1500;
          D.guide_pos = cv[c].pos;                  /* 일반 15단위 약 11.7도, wide 31단위 약 23.1도 */
          (void)motor_turn_adjust();
          printf("  편차 %d단위 → %.1f 도\n", cv[c].pos, (D.tape_end_cnt - 1500.0f) / 10.0f);
          assert(D.tape_end_cnt - 1500.0f >= cv[c].lo && D.tape_end_cnt - 1500.0f <= cv[c].hi);
      } }
    /* 재가속 없음: 감속 중 새 라인이 센서 끝(일반 15, wide 31단위)에 들어와 끝점이 멀어져도 속도 지령은 올라가지 않는다.
     * 실제 라인 중앙은 목표의 1.05 배. 위치는 atan 모형으로 준다 */
    for (int c = 0; c < 2; c++) {
        int16_t edge = c ? 31 : 15;
        float rate, acc = 0.0f, center;
        int16_t prev = 0, seen = 0, down = 0;
        setup();
        guide_reset();
        (void)param_set(P_DCC, 40);
        D.control = RUN_TURN;
        D.tape_step = 1;
        D.tape_align = 1;
        D.turn_90 = 2435;
        rate = (float)D.turn_90 / 90.0f;
        D.turn_pulses = D.tape_total_pulse = 4870;
        D.tape_target_cnt = D.tape_end_cnt = 4870.0f;
        D.tape_max = (int16_t)(rate * 20.0f);
        center = 4870.0f * 1.05f;
        D.guide_all_off = 1;
        D.vin_out = P.turn_speed;
        D.tape_turned = 3000;
        while (D.tape_align && (D.tape_turned < 6000)) {
            float deg = (center - (float)D.tape_turned) / rate;
            float u = 250.0f * tanf(deg * 3.14159265f / 180.0f) / (6.89f / 2.0f);
            int16_t on = (int16_t)(fabsf(u) <= (float)edge + 0.5f);
            int16_t v;
            D.guide_all_off = (int16_t)!on;
            if (on) { D.guide_pos = (int16_t)lroundf(u); }
            (void)motor_turn_adjust();
            v = D.vin_out;
            if (on && !seen) {
                printf("  %s 라인 진입: 남은 %.1f 도, 속도 %d → %d\n", c ? "wide" : "일반", deg, prev, v);
                assert(v <= prev);                   /* 들어오는 순간 올라가지 않는다 */
                seen = 1;
            }
            if (v < prev) { down = 1; }
            if (down && D.tape_align) { assert(v <= prev); }   /* 끝난 틱 제외. 감속을 시작한 뒤에는 한 번도 올라가지 않는다 */
            prev = v;
            acc += (float)D.vin_out * (12.0f / 6000.0f) * 2.0f;
            while (acc >= 1.0f) { acc -= 1.0f; D.tape_turned++; }
        }
        assert(seen && down && !D.tape_align && D.system_err == 0);
        assert(fabsf((float)D.tape_turned - center) < rate * 1.5f);   /* 중앙 판정(1단위 안, 약 1.1도 반올림) 안에서 끝 */
    }
    /* 슬립: 출발 라인과의 차로 재고 최소제곱으로 계속 고친다. 가장자리(12칸 밖)는 버린다. 범위 ±25% */
    setup();
    guide_reset();                            /* 'h' 배율 1 */
    D.control = RUN_TURN;
    D.tape_step = 0;
    D.tape_align = 1;
    D.turn_90 = 900;                          /* 1도 10 펄스 */
    D.turn_pulses = 2000;
    D.tape_total_pulse = 2000;
    D.tape_target_cnt = D.tape_end_cnt = 2000.0f;
    D.tape_max = 200;
    D.tape_slip_ratio = 1.0f;
    D.guide_pos = 5;
    (void)motor_turn_adjust();
    assert(D.tape_origin_ok == 1 && D.tape_origin == 5);
    D.tape_turned = 50;
    D.guide_pos = 12;                         /* 7단위 = 24.1 mm, GD 250 이면 5.5도 = 55 펄스 */
    (void)motor_turn_adjust();
    assert(D.tape_slip_ratio > 1.09f && D.tape_slip_ratio < 1.11f);
    assert(D.tape_target_cnt > 1810.0f && D.tape_target_cnt < 1830.0f && D.tape_end_cnt == D.tape_target_cnt);
    D.tape_turned = 120;
    D.guide_pos = 15;                         /* 가장자리: 버린다 */
    (void)motor_turn_adjust();
    assert(D.tape_slip_ratio > 1.09f && D.tape_slip_ratio < 1.11f);
    D.tape_turned = 31;                       /* 같은 55 펄스를 31 에서 보면 비가 커진다: (55·50 + 55·31) / (50² + 31²) = 1.29 */
    D.guide_pos = 12;
    (void)motor_turn_adjust();
    assert(D.tape_slip_ratio == 1.25f);
    assert(D.tape_target_cnt == 1600.0f);
    D.tape_turned = 300;
    D.tape_lost_cnt = 6;
    D.guide_all_off = 1;
    (void)motor_turn_adjust();
    assert(D.tape_step == 1);
    /* 탐색 범위는 보정 전(2000)·후(1600) 목표를 둘 다 덮는다: 1400 ~ 2200 */
    D.guide_all_off = 0;
    D.guide_pos = 3;
    D.tape_turned = 1390;
    (void)motor_turn_adjust();
    assert(D.tape_step == 1);                 /* 범위 밖 라인은 무시 */
    D.tape_turned = 2150;
    (void)motor_turn_adjust();
    assert(D.tape_step == 2 && D.system_err == 0);
    assert(D.tape_end_cnt > 2150.0f + 20.0f && D.tape_end_cnt < 2150.0f + 26.0f);   /* 3단위 = 10.3 mm = 2.4도 남음 */
    D.tape_step = 1;
    D.guide_all_off = 1;
    D.tape_turned = 2201;
    (void)motor_turn_adjust();
    assert(D.system_err == ERR_GUIDE_SENSOR && D.tape_align == 0);
    /* 일반 회전은 가이드를 보지 않는다 */
    setup();
    D.control = RUN_TURN;
    D.turn_pulses = 500;
    D.guide_all_off = 1;
    for (int i = 0; i < 20; i++) { (void)motor_turn_adjust(); }
    assert(D.turn_pulses == 500 && D.tape_step == 0);
    /* 단계 2: 라인 위치로 남은 각을 알고 그 끝에서 0 이 되는 등감속(바닥 아래는 바닥) */
    setup();
    D.control = RUN_TURN;
    D.tape_step = 2; D.tape_align = 1; D.turn_pulses = 2000; D.tape_turned = 1900;
    D.tape_total_pulse = 2000;
    D.tape_target_cnt = D.tape_end_cnt = 2000.0f; D.tape_max = 100;
    D.guide_pos = 4;                          /* 4단위 = 13.8 mm = 3.2도 남음. 9단위(7.1도)는 아직 감속 전(필요 감속도 < 0.85 × DCC) */
    D.vin_out = P.turn_speed;
    for (int i = 0; i < 3; i++) { (void)motor_turn_adjust(); }   /* v0.38.0: 지령을 직접 줄인다. 차가 안 움직이는 이 시험에서 오래 돌리면 바닥까지 간다 */
    assert(D.tape_align == 1 && D.vin_out > stop_min_rpm() && D.vin_out < P.turn_speed);   /* 3도 앞: 등감속 중 */
    D.guide_all_off = 1;                      /* 라인이 잠깐 안 보이면 마지막 예상을 쓴다 */
    D.tape_end_cnt = (float)D.tape_turned + (float)P.turn_90 / 90.0f;
    for (int i = 0; i < 2000; i++) { (void)motor_turn_adjust(); }
    assert((D.vin_out <= P.turn_min) && (D.vin_out >= stop_min_rpm()));   /* 1도 앞: 등감속, 다시 올리지 않는다 */
    /* 라인 위(단계 2)에서 2도 안: 가이드 위치로 남은 각에 비례해 정지 바닥까지 낮춘다 */
    D.guide_all_off = 0;
    D.guide_pos = 2;                          /* 2단위 = 6.9 mm = 1.6도 */
    for (int i = 0; i < 300; i++) { (void)motor_turn_adjust(); }
    assert((D.tape_step == 2) && (D.vin_out < P.turn_min) && (D.vin_out >= stop_min_rpm()));

    /* motor_run: 플래그가 없으면 리셋 분기. 위험 표시 해제(LG 1 에 남은 b0 은 무시한다) */
    setup();
    (void)param_set(P_LEGACY_QUIRKS, 1);
    D.flag_run = 0;
    D.risk_stop = 1;
    D.stop_pulses = 100;
    D.tq_cmd[0] = 500;
    motor_run();
    assert(D.risk_stop == 0 && D.stop_pulses == 0 && D.tq_cmd[0] == 0 && D.speed_cmd == P.low_speed);
    assert(D.step == DRIVE_CHANGE_SPEED);
    (void)param_set(P_LEGACY_QUIRKS, 0);

    /* 시스템 오류면 비상 정지로 들어간다 */
    setup();
    D.system_err = 200;
    motor_run();
    assert(stop_reason() == STOP_REASON_EMERGENCY && D.tq_cmd[0] == 0 && D.flag_run == 0);

    /* 277 은 정지 거리를 보존한다 */
    setup();
    D.flag_run = 0;
    D.stop_err = ERR_STOP_APPROACH;
    D.stop_pulses = 55;
    motor_run();
    assert(D.stop_pulses == 55);

    /* 분기: 준비 → 시작 거리 → 4-LED 창 세 번 → 중앙 복귀 지령 → 종료 */
    setup();
    (void)param_set(P_BRANCH_OFFSET, 54);
    D.branch_ready = 1;
    D.cnt_branch_l = P.tag_pulse[8];
    D.cnt_branch_r = 0;
    D.tag_l = 1;                                   /* 태그 센서 위에서는 거리를 다시 잰다 */
    branch_run();
    assert(D.branch_start == 0 && D.cnt_branch_l == 0);
    D.tag_l = 0;
    D.cnt_branch_l = (int16_t)(P.tag_pulse[8] + 1);
    D.guide_led = 0xFFFF;
    branch_run();
    assert(D.branch_start == 1 && D.branch_ready == 0 && D.p_cmd == -4 && D.guide_led == 0);
    { static const uint16_t zone[3] = { 0xF000, 0x0F00, 0x00F0 };
      for (int z = 0; z < 3; z++) {
          D.guide_led = (uint16_t)(zone[z] >> 0);
          for (int i = 0; i < 9; i++) { branch_run(); assert(D.branch_step == z); }
          branch_run();
          assert(D.branch_step == z + 1);
      } }
    assert(D.p_cmd == 1);
    branch_run();
    assert(D.branch_start == 0 && D.p_cmd == 0);
    /* 오른쪽 창, wide */
    setup();
    D.branch_start = 2;
    D.guide_wide = 1;
    D.guide_led32 = 0x00000F00UL;
    for (int i = 0; i < 10; i++) { branch_run(); }
    assert(D.branch_step == 1 && D.p_cmd == 4);
    /* 거리 초과와 잘못된 방향은 265 */
    setup();
    D.branch_start = 1;
    D.cnt_branch_r = (int16_t)(P.straight_len + 1);
    branch_run();
    assert(D.stop_err == ERR_BRANCH_TIMEOUT && D.flag_stopping == 1 && D.branch_start == 0);
    setup();
    D.branch_ready = 7;
    branch_run();
    assert(D.stop_err == ERR_BRANCH_TIMEOUT);

    /* 소리, 앰프, 방향 */
    setup();
    motor_run();
    assert(D.amp_run == 1 && D.amp_dir == MOTION_FWD);
    D.backward = 1;
    D.vin_out = 100;
    motor_run();
    assert(D.amp_dir == MOTION_BACK && D.sound_on == 1);
    /* DAC 고정(바닥 rpm 시험)은 제어 상태와 상관없이 폐루프 주행과 같은 D.backward 방향이다 */
    D.control = RUN_READY;
    motor_dac_force(300, 300);
    motor_run();
    assert(D.amp_dir == MOTION_BACK && D.motion == MOTION_BACK && D.tq_cmd[0] == 300 && D.tq_cmd[1] == 300);
    D.backward = 0;
    D.control = RUN_DRIVE;
    motor_run();
    assert(D.amp_dir == MOTION_FWD);
    motor_dac_release();

    /* 조향 주기: 기본은 motor_run 마다(10 ms), QUIRK_STEER_20MS 는 두 번에 한 번 */
    setup();
    D.guide_pos = 3;
    motor_run();
    assert(D.guide_kf_init == 1);
    setup();
    (void)param_set(P_LEGACY_QUIRKS, QUIRK_STEER_20MS);
    D.guide_pos = 3;
    motor_run();
    assert(D.guide_kf_init == 0);
    motor_run();
    assert(D.guide_kf_init == 1);
    (void)param_set(P_LEGACY_QUIRKS, 0);

#if AGV_DEV_TESTS
    /* 예전 속도 루프(TST 2)의 피드포워드 = FF 파라미터: 오차 0 이어도 지령에 비례한 토크. 기본 루프는 FF 파라미터를 쓰지 않는다 */
    setup();
    assert(!param_tst_speed_old && motor_speed_ff() == MOTOR_SPEED_FF);
    param_tst_speed_old = 1;
    D.control = RUN_TURN;
    D.rpm_avg[0] = D.rpm_avg[1] = 1000;
    motor_speed_pi(1000);
    assert(D.tq_cmd[0] == 0);
    (void)param_set(P_SPEED_FF, 100);
    motor_speed_pi(1000);
    assert(D.tq_cmd[0] == 100 && D.tq_cmd[1] == 100);
    (void)param_set(P_SPEED_FF, 0);
    param_tst_speed_old = 0;
#endif

    /* 속도 루프: 폐루프 수열을 참조 식과 한 비트까지 맞춘다. 줄 0 = 예전(TST 2, 53차 TST 0) 상수, 줄 1 = 기본(현장 이미지,
     * 53차 새1). 되먹임 선택·ka(포화로 확인)·FF 계수, D.rpm_avg 는 줄과 무관하게 6표본 평균 */
    {
        static const struct { int fb; float kp, ki, ka, ff; } row[2] = {
            { 0, 2.2f, 0.2f,  1.0f / 2.2f, -1.0f },   /* 예전: ka = 1/MOTOR_SPEED_KP_OLD, FF 파라미터 */
            { 1, 0.8f, 0.16f, 1.0f / 0.8f, 0.999f }
        };
        for (int r = (AGV_DEV_TESTS ? 0 : 1); r < 2; r++) {
            float it[2] = { 0 }, fbk[2] = { 0 }, out[2] = { 0 }, plant[2] = { 0 };
            int16_t h[2][5] = { { 0 } };
            setup();
            (void)param_set_ram(P_SPEED_FF, 250);
#if AGV_DEV_TESTS
            assert(!param_tst_speed_old);                   /* 기본 */
            param_tst_speed_old = (int16_t)(r == 0);
            assert(motor_speed_ff() == ((r == 0) ? P.speed_ff : 0.999f));
#else
            assert(motor_speed_ff() == 0.999f);
#endif
            D.add_speed_l = 120;
            for (int t = 0; t < 400; t++) {
                int16_t in = (t < 40) ? (int16_t)(t * 50) : ((t < 150) ? 2000 : ((t < 200) ? 0 : ((t < 260) ? 3500 : 900)));
                motor_feedback_update();
                motor_speed_pi(in);
                for (int i = 0; i < 2; i++) {
                    int16_t cmd = (int16_t)(in + ((i == 0) ? 120 : 0));
                    int16_t avg6 = (int16_t)((D.rpm[i] + h[i][0] + h[i][1] + h[i][2] + h[i][3] + h[i][4]) / 6);
                    int16_t fv = (row[r].fb == 0) ? avg6 : D.rpm[i];
                    float ff = (row[r].ff < 0.0f) ? 0.25f : row[r].ff, tq;
                    int16_t err = (int16_t)(cmd - fv);
                    if (cmd == 0) { err = 0; out[i] = it[i] = fbk[i] = 0.0f; }
                    it[i] += row[r].ki * ((float)err - row[r].ka * (fbk[i] - out[i]));
                    fbk[i] = row[r].kp * (float)err + it[i];
                    out[i] = (fbk[i] > 4000.0f) ? 4000.0f : fbk[i];
                    tq = out[i] + (ff * (float)cmd);
                    if (tq > 4000.0f) { tq = 4000.0f; }
                    if (row[r].fb == 1) {       /* 기본(v0.48.0): 합 포화를 PI 몫 [-FF·지령, 4000 - FF·지령] 으로 되돌린다. 토크는 같다 */
                        float s = fbk[i] + (ff * (float)cmd);
                        out[i] = (s > 4000.0f) ? (4000.0f - (ff * (float)cmd)) : ((s < 0.0f) ? -(ff * (float)cmd) : fbk[i]);
                    }
                    assert(D.w_cmd[i] == cmd && D.w_err[i] == err && D.iref_it[i] == it[i] && D.w_pi_out[i] == out[i]);
                    assert(D.tq_cmd[i] == ((tq > 0.0f) ? (int16_t)tq : 0));
                    assert(D.rpm_avg[i] == avg6);                       /* 다른 곳이 보는 값은 늘 6표본 평균 */
                    memmove(&h[i][1], &h[i][0], 4 * sizeof(int16_t));
                    h[i][0] = D.rpm[i];
                    /* 바퀴: rpm/DAC 0.64, 1차 지연. 100 rpm 아래면 펄스 없음 */
                    plant[i] += 0.3f * (0.64f * (float)D.tq_cmd[i] - plant[i]);
                    if (plant[i] >= 100.0f) { D.period[i] = (int32_t)(500000000.0f / plant[i]); motor_encoder_pulse((uint16_t)i); }
                }
                if (t == 255) { assert(D.tq_cmd[1] == 4000 && D.w_pi_out[1] < D.iref_fb[1]); }    /* 3500 rpm 지령: 포화(역계산 ka 가 쓰인다) */
            }
            (void)param_set_ram(P_SPEED_FF, 0);
        }
#if AGV_DEV_TESTS
        param_tst_speed_old = 0;
#endif
    }

#if AGV_DEV_TESTS
    /* TST 6·7·8 속도 루프 좌우 차 비례: 줄 따라가기 중(두 바퀴 rpm 600 이상·지령 0 아님, 정지 중·정지 제동·분기·출발 정렬·GD 조향 고정 아님)이면
     * 좌우 차의 반 오차 ed, 아니면 0 을 0.1 s 로 거른 값 s(s += (입력 − s) × 0.1) × Kp × 3(6·8)·7(7) 을 왼쪽 PI 에 +, 오른쪽에 −(±450, 지령 0 인 바퀴는 빼고).
     * 꺼져도 s 를 지우지 않아 한 틱에 다 빠지지 않는다: rpm 599·1000 을 오가면 더하는 양의 틱당 변화 ≤ 0.1 × Kp × 배수 × |ed|. 적분은 TST 0 과 같다.
     * 회전·다른 TST 는 그대로. cond: 1 정지 제동, 2 정지 중, 3 분기, 4 출발 정렬, 5 GD 조향 고정. seq: 0 그대로, 1 셋째 틱만 rpm 599, 2 틱마다 599·1000, 3 넷째 틱부터 정지 제동 */
    { static const struct { int16_t tst, ctl, l, r, r0, r1, cond, seq; float k; int16_t in; } cs[] = {   /* in 0 = 1000 rpm 지령 */
          { 6, RUN_DRIVE, 100, -100, 1000, 1000, 0, 1, 3.0f }, { 7, RUN_DRIVE, 100, -100, 1000, 1000, 0, 1, 7.0f }, { 8, RUN_DRIVE, 100, -100, 1000, 1000, 0, 1, 3.0f },
          { 6, RUN_DRIVE, -100, 100, 1050, 950, 0, 1, 3.0f }, { 7, RUN_DRIVE, 0, 0, 900, 1100, 0, 1, 7.0f },
          { 7, RUN_DRIVE, 100, -100, 1600, 2400, 0, 0, 7.0f, 2000 },                           /* ed 500: ×8 은 450 에 묶인다(토크는 포화 안 됨) */
          { 6, RUN_DRIVE, 100, -100, 1000, 1000, 0, 2, 3.0f }, { 7, RUN_DRIVE, 100, -100, 1000, 1000, 0, 2, 7.0f },   /* rpm 599·1000 오감 */
          { 7, RUN_DRIVE, 100, -100, 1000, 1000, 0, 3, 7.0f },                                 /* 정지 제동이 걸리면 0 으로 빠진다 */
          { 6, RUN_DRIVE, 100, -100, 1000, 1000, 1, 0, 3.0f }, { 6, RUN_DRIVE, 100, -100, 1000, 1000, 2, 0, 3.0f },
          { 6, RUN_DRIVE, 100, -100, 1000, 1000, 3, 0, 3.0f }, { 6, RUN_DRIVE, 100, -100, 1000, 1000, 4, 0, 3.0f }, { 7, RUN_DRIVE, 100, -100, 1000, 1000, 5, 0, 7.0f },
          { 6, RUN_DRIVE, 100, -100, 599, 1000, 0, 0, 3.0f }, { 6, RUN_DRIVE, 100, -100, 1000, 599, 0, 0, 3.0f }, { 6, RUN_DRIVE, 100, -1100, 1000, 1000, 0, 0, 3.0f },
          { 6, RUN_TURN, 100, -100, 1000, 1000, 0, 0, 0.0f }, { 3, RUN_DRIVE, 100, -100, 1000, 1000, 0, 0, 0.0f }, { 4, RUN_DRIVE, 100, -100, 1000, 1000, 0, 0, 0.0f },
          { 5, RUN_DRIVE, 100, -100, 1000, 1000, 0, 0, 0.0f } };
      int c, t, m;
      for (c = 0; c < (int)(sizeof(cs) / sizeof(cs[0])); c++) {
          float fb[2][12][2], it[2][12][2];
          int16_t in = (int16_t)(cs[c].in ? cs[c].in : 1000), w0 = (int16_t)(in + cs[c].l), w1 = (int16_t)(in + cs[c].r);
          for (m = 0; m < 2; m++) {
              setup();
              (void)param_set_ram(P_DEV_TEST, (int16_t)(m ? cs[c].tst : 0));
              assert(param_tst == (m ? cs[c].tst : 0));
              D.control = cs[c].ctl;
              D.add_speed_l = cs[c].l;
              D.add_speed_r = cs[c].r;
              D.last_input = 1000;
              D.flag_stopping = (int16_t)(cs[c].cond == 2);
              D.branch_start = (int16_t)(cs[c].cond == 3);
              D.start_align = (int16_t)((cs[c].cond == 4) ? 5 : 0);
              D.steer_hold = (int16_t)(cs[c].cond == 5);
              if (cs[c].cond == 1) { stop_begin_runtime(STOP_REASON_COMMAND); assert(stop_is_braking()); }
              for (t = 0; t < 12; t++) {
                  if ((cs[c].seq == 3) && (t == 3)) { stop_begin_runtime(STOP_REASON_COMMAND); assert(stop_is_braking()); }
                  D.rpm[0] = (int16_t)((((cs[c].seq == 1) && (t == 2)) || ((cs[c].seq == 2) && (t & 1))) ? 599 : cs[c].r0);
                  D.rpm[1] = cs[c].r1;
                  motor_speed_pi(in);
                  for (int i = 0; i < 2; i++) { fb[m][t][i] = D.iref_fb[i]; it[m][t][i] = D.iref_it[i]; }
              }
          }
          {
              float ed = 0.5f * ((float)(w0 - cs[c].r0) - (float)(w1 - cs[c].r1)), s = 0.0f, xp = 0.0f;
              for (t = 0; t < 12; t++) {
                  int on = (cs[c].cond == 0) && (cs[c].k > 0.0f) && (w0 > 0) && (w1 > 0) && (cs[c].r1 >= 600) && !((cs[c].seq == 3) && (t >= 3))
                        && ((((cs[c].seq == 1) && (t == 2)) || ((cs[c].seq == 2) && (t & 1))) ? 0 : (cs[c].r0 >= 600));
                  float x;
                  s += ((on ? ed : 0.0f) - s) * 0.1f;
                  x = MOTOR_SPEED_KP * cs[c].k * s;
                  if (x > 450.0f) { x = 450.0f; } else if (x < -450.0f) { x = -450.0f; }
                  assert(fabsf(fb[1][t][0] - fb[0][t][0] - ((w0 > 0) ? x : 0.0f)) < 1e-2f && fabsf(fb[1][t][1] - fb[0][t][1] + ((w1 > 0) ? x : 0.0f)) < 1e-2f);
                  assert(it[1][t][0] == it[0][t][0] && it[1][t][1] == it[0][t][1]);
                  assert(fabsf(x - xp) <= 0.1f * MOTOR_SPEED_KP * cs[c].k * fabsf(ed) + 1e-3f);   /* 더하는 양의 틱당 변화 */
                  xp = x;
              }
              if (cs[c].seq == 3) { assert((fabsf(xp) > 0.0f) && (fabsf(xp) < 0.5f * MOTOR_SPEED_KP * cs[c].k * fabsf(ed))); }   /* 제동 9틱 뒤에도 0.9^9 배가 남아 있다 */
          }
      }
      (void)param_set_ram(P_DEV_TEST, 0);
      stop_reset();
      printf("  TST 6·7·8 좌우 차 비례 ok\n"); }
#endif

#if AGV_DEV_TESTS
    {   /* 조향 여유 확보 1: 저장 최고 2993 rpm·24.2 V, 지금 22.0 V → 바퀴 최고 2721(= 2993 × 22.0 / 24.2). 기준 2600 + 조향 250.
         * 끔(motor_hr_off)·TST 9 는 바깥 바퀴가 2721 에 붙어 좌우 차가 준다. 켬·TST 10 은 기준 속도를 2721 − (4 × 60 + 250) 으로 DCC 안에서 낮춰 좌우 차를 지킨다 */
        float ratio[4];
        for (int m = 0; m < 4; m++) {   /* 0 끔, 1 켬, 2 TST 9(끔), 3 TST 10(회전 기록, 켬과 같다) */
            float sd = 0.0f, sc = 0.0f;
            int16_t prev, drop = 0;
            hm_setup(0, 2600, 2600, (int16_t)(m == 0));
            if (m >= 2) { (void)param_set_ram(P_DEV_TEST, (int16_t)((m == 2) ? 9 : 10)); }
            motor_hr_base(2993, 242);
            (void)param_set_ram(P_BAT_DV, 220);
            s_hm.vmax = 2993.0f * 220.0f / 242.0f;
            prev = D.vin_out;
            for (int t = 0; t < 1000; t++) {
                hm_tick(250);
                if (prev - D.vin_out > drop) { drop = (int16_t)(prev - D.vin_out); }
                prev = D.vin_out;
                if (t >= 800) { sd += s_hm.x[0] - s_hm.x[1]; sc += (float)(D.w_cmd[0] - D.w_cmd[1]); }
            }
            ratio[m] = sd / sc;
            printf("  여유 확보 %s: 좌우 차 실제/지령 %.3f, 기준 %d rpm(예측 %d), 틱당 최대 감속 %d\n",
                   (m == 1) ? "켬" : ((m == 0) ? "끔" : ((m == 2) ? "TST 9" : "TST 10")), ratio[m], D.vin_out, motor_hr.avail, drop);
            if ((m == 0) || (m == 2)) { assert((D.vin_out == 2600) && (ratio[m] < 0.8f)); }
            else { assert((ratio[m] > 0.98f) && (D.vin_out == motor_hr_cmd()) && (motor_hr.avail == 2720) && (D.vin_out == 2720 - 490) && (drop <= P.dcc) && (D.speed_cmd == 2600)); }   /* 2993 × 220 / 242 = 2720.9 를 버림 */
        }
        (void)param_set_ram(P_DEV_TEST, 0);
    }
    {   /* 2 저장값 없음·범위 밖(최고 7000, 전압 15.0 V, 0): 같은 낮은 전압·조향에서 바퀴 지령·토크 수열이 끔과 한 비트까지 같다 */
        static const int16_t bt[4][2] = { { 0, 0 }, { 7000, 242 }, { 2993, 150 }, { 400, 242 } };
        uint32_t h0 = 0;
        for (int k = 0; k < 5; k++) {
            hm_setup(0, 2600, 2600, (int16_t)(k == 0));
            if (k > 0) { motor_hr_base(bt[k - 1][0], bt[k - 1][1]); }
            (void)param_set_ram(P_BAT_DV, 220);
            s_hm.vmax = 2721.0f;
            for (int t = 0; t < 1000; t++) { hm_tick(250); }
            if (k == 0) { h0 = s_hm.hash; }
            else        { assert((s_hm.hash == h0) && (motor_hr.top == 0) && (motor_hr_cmd() == 2600)); }
        }
        printf("  여유 확보 저장값 없음·범위 밖 4판: 수열이 끔과 같음\n");
    }
    {   /* 3 전압 충분(저장 2993 rpm·24.2 V, 지금 24.2 V, 기준 2363): 느린 구동기(모형 (가) τ 1·2·3 s × ACC 8·20·40 × 최고 2560·3200),
         * 짐(지령 1차 0.1 s + 가속 한계 400·800 rpm/s), 사행(±100·200·300 × 주기 1.5·3 s, τ 0.1·1·3 s), rpm 잡음 ±100 에서 속도가 바뀌지 않는다:
         * 바퀴 지령·토크 수열이 끔과 한 비트까지 같다 */
        static const float taus[3] = { 1.0f, 2.0f, 3.0f }, gs[2] = { 1.0f, 1.25f }, sls[2] = { 400.0f, 800.0f }, stau[3] = { 0.1f, 1.0f, 3.0f };
        static const int16_t accs[3] = { 8, 20, 40 }, amps[3] = { 100, 200, 300 };
        int runs = 0, same = 0;
        for (int c = 0; c < 18 + 6 + 18; c++) {
            uint32_t h[2];
            for (int m = 0; m < 2; m++) {
                int sway = (c >= 24);
                hm_setup((c < 18) || sway ? 1 : 0, 2363, (int16_t)(sway ? 2363 : 0), (int16_t)m);
                motor_hr_base(2993, 242);
                (void)param_set_ram(P_BAT_DV, 242);
                s_hm.noise = 100.0f;
                if (c < 18)     { (void)param_set_ram(P_ACC, accs[c % 3]); s_hm.tau = taus[(c / 3) % 3]; s_hm.g = gs[c / 9]; }
                else if (!sway) { (void)param_set_ram(P_ACC, accs[(c - 18) % 3]); s_hm.slew = sls[(c - 18) / 3]; }
                else            { s_hm.g = 1.25f; s_hm.tau = stau[(c - 24) % 3]; s_hm.tq[0] = s_hm.tq[1] = 2363.0f / (0.64f * 1.25f); }
                for (int t = 0; t < 4000; t++) {
                    int16_t add = sway ? (int16_t)((float)amps[((c - 24) / 3) % 3] * sinf(6.2831853f * (float)t / (((c - 24) / 9) ? 300.0f : 150.0f))) : 0;
                    hm_tick(add);
                }
                h[m] = s_hm.hash;
                if (m == 0) { assert(motor_hr.avail == 2993); }
            }
            runs++;
            if (h[0] == h[1]) { same++; } else { printf("  여유 확보 전압 충분 다름 c %d\n", c); }
        }
        printf("  여유 확보 전압 충분(느린 구동기 18·짐 6·사행 18판, 잡음 ±100): %d판 중 수열 같음 %d판\n", runs, same);
        assert(same == runs);
    }
    {   /* 4 전압 24.2 → 22.4 V(60 s) → 유지 10 s → 24.2 V(60 s) → 유지 40 s, 바퀴 최고 = 2993 × V / 24.2, 기준 2600, 조향 100.
         * 상한이 전압을 따라 내려갔다 올라오고(방향 바뀜 1) 원래 속도로 돌아온다. 24.2 V 에서는 상한(2993 − 340)이 기준보다 높아 아무것도 안 바뀐다 */
        int16_t vs[400], lo = 32767;
        int nv = 0, flips = 0, dir = 0, back = -1;
        hm_setup(0, 2600, 2600, 0);
        motor_hr_base(2993, 242);
        for (int t = 0; t < 17000; t++) {
            float v = (t < 6000) ? (242.0f - 18.0f * (float)t / 6000.0f) : ((t < 7000) ? 224.0f : ((t < 13000) ? (224.0f + 18.0f * (float)(t - 7000) / 6000.0f) : 242.0f));
            (void)param_set_ram(P_BAT_DV, (int16_t)(v + 0.5f));
            s_hm.vmax = 2993.0f * v / 242.0f;
            hm_tick(100);
            if (D.vin_out < lo) { lo = D.vin_out; }
            if (D.vin_out < 2600) { back = t + 1; }
            if ((t % 50) == 0) { vs[nv++] = D.vin_out; }
        }
        for (int k = 1; k < nv; k++) {      /* 0.5 s 간격 증감 방향 바뀜 */
            int d = (vs[k] > vs[k - 1]) ? 1 : ((vs[k] < vs[k - 1]) ? -1 : 0);
            if (d && dir && (d != dir)) { flips++; }
            if (d) { dir = d; }
        }
        printf("  여유 확보 전압 내림·올림: 최저 %d rpm, 방향 바뀜 %d, 원래 속도 %.1f s(전압 24.2 V 뒤 %.1f s)\n",
               lo, flips, (float)back * 0.01f, (float)(back - 13000) * 0.01f);
        assert((flips == 1) && (lo > 2400) && (lo < 2460) && (back > 7000) && (back < 13000 + 300) && (D.vin_out == 2600));
    }
    {   /* 5 전압 처짐이 속도에 따름: V = 23.0 V − 처짐 × (바퀴 평균 − 2300) / 500, 처짐 0·0.3·0.6·1.0·1.5 V. 기준 2822, 조향 150, 120 s.
         * 상한이 낮추면 전압이 올라 상한이 오르는 고리(이득 = 124 rpm/V × 처짐/500 < 0.4)가 자리 잡는다: 끝 20 s 기준 변화 ≤ 2 rpm */
        static const float sag[5] = { 0.0f, 3.0f, 6.0f, 10.0f, 15.0f };
        for (int k = 0; k < 5; k++) {
            int16_t lo = 32767, hi = 0;
            int flips = 0, dir = 0;
            int16_t prev = 0;
            hm_setup(0, 2822, 2822, 0);
            motor_hr_base(2993, 242);
            for (int t = 0; t < 12000; t++) {
                float v = 230.0f - sag[k] * (0.5f * (s_hm.x[0] + s_hm.x[1]) - 2300.0f) / 500.0f;
                (void)param_set_ram(P_BAT_DV, (int16_t)(v + 0.5f));
                s_hm.vmax = 2993.0f * v / 242.0f;
                hm_tick(150);
                if (t >= 10000) { if (D.vin_out < lo) { lo = D.vin_out; } if (D.vin_out > hi) { hi = D.vin_out; } }
                if ((t % 50) == 0) {
                    int d = (D.vin_out > prev) ? 1 : ((D.vin_out < prev) ? -1 : 0);
                    if (d && dir && (d != dir)) { flips++; }
                    if (d) { dir = d; }
                    prev = D.vin_out;
                }
            }
            printf("  여유 확보 전압 처짐 %.1f V/500 rpm: 끝 20 s 기준 %d~%d, 방향 바뀜 %d\n", sag[k] * 0.1f, lo, hi, flips);
            assert((hi - lo <= 2) && (flips <= 2) && (lo < 2822));
        }
    }
    {   /* 6 전압 0.1 V 칸 떨림: 23.0·23.1 V 가 고르게 번갈아도(60 s) 자리 잡은 뒤 기준 속도가 그대로다 */
        int16_t v0 = 0;
        int moves = 0;
        hm_setup(0, 2822, 2822, 0);
        motor_hr_base(2993, 242);
        for (int t = 0; t < 6000; t++) {
            (void)param_set_ram(P_BAT_DV, (int16_t)((hm_rand() > 0.0f) ? 231 : 230));
            s_hm.vmax = 2993.0f * 230.5f / 242.0f;
            hm_tick(100);
            if (t == 1000) { v0 = D.vin_out; }
            if ((t > 1000) && (D.vin_out != v0)) { moves++; }
        }
        printf("  여유 확보 전압 칸 떨림 23.0·23.1 V: 기준 %d, 10 s 뒤 바뀐 틱 %d\n", v0, moves);
        assert((moves == 0) && (v0 < 2822));
    }
    {   /* 7 하한: 저장 1600 rpm·24.2 V, 지금 22.0 V(예측 1454)면 상한이 하한 max(SPN, 지령/2) = 1300 에 멈추고 차는 계속 간다 */
        hm_setup(0, 2600, 2600, 0);
        motor_hr_base(1600, 242);
        (void)param_set_ram(P_BAT_DV, 220);
        s_hm.vmax = 1000.0f;
        for (int t = 0; t < 1000; t++) { hm_tick(100); }
        printf("  여유 확보 하한: 기준 %d rpm(예측 %d), 바퀴 %.0f\n", D.vin_out, motor_hr.avail, s_hm.x[0]);
        assert((D.vin_out == ((P.min_speed > 1300) ? P.min_speed : 1300)) && (motor_hr_cmd() == D.vin_out) && (s_hm.x[1] > 900.0f));
    }
    {   /* 8 상한이 걸린 채 지령 바꿈(22.0 V, 상한 2230): 2600 → 1500(상한 위라 그대로 1500) → 2600(바로 상한으로) */
        int16_t v1;
        hm_setup(0, 2600, 2600, 0);
        motor_hr_base(2993, 242);
        (void)param_set_ram(P_BAT_DV, 220);
        s_hm.vmax = 2721.0f;
        for (int t = 0; t < 500; t++) { hm_tick(250); }
        assert(D.vin_out == 2230);
        D.speed_cmd = 1500;
        for (int t = 0; t < 500; t++) { hm_tick(250); }
        v1 = D.vin_out;
        D.speed_cmd = 2600;
        for (int t = 0; t < 500; t++) { hm_tick(250); }
        printf("  여유 확보 지령 바꿈: 2600 → 1500 에서 %d → 2600 에서 %d\n", v1, D.vin_out);
        assert((v1 == 1500) && (D.vin_out == 2230));
    }
    {   /* 9 조향 봉우리: 곡선(조향 400 을 3 s) 동안 상한이 내려가고, 끝나고 3 s 뒤부터 봉우리가 줄어 틱당 1 rpm 으로 돌아온다(22.0 V, 기준 2600) */
        int16_t in = 0;
        hm_setup(0, 2600, 2600, 0);
        motor_hr_base(2993, 242);
        (void)param_set_ram(P_BAT_DV, 220);
        s_hm.vmax = 2721.0f;
        for (int t = 0; t < 2000; t++) {
            hm_tick((int16_t)(((t >= 300) && (t < 600)) ? 400 : 100));
            if (t == 599) { in = D.vin_out; }
        }
        printf("  여유 확보 조향 봉우리: 곡선 중 %d, 곡선 뒤 14 s %d\n", in, D.vin_out);
        assert((in == 2720 - 640) && (D.vin_out <= 2720 - 340) && (D.vin_out >= 2720 - 340 - 30));   /* 올림 문턱 30 안 */
    }
    {   /* 10 전압 측정 이상: 주행 중 전압이 1 s·3 s 동안 0 으로 읽혀도 기준 속도가 그대로다(24.2 V 는 묶지 않음 2600, 22.0 V 는 상한 2380).
         * 서 있을 때(flag_run 0) 0 으로 읽혀도 거른 전압이 그대로다 */
        static const int16_t bv[2] = { 242, 220 }, want[2] = { 2600, 2720 - 340 };
        for (int k = 0; k < 2; k++) {
            int moved = 0;
            int32_t vf;
            hm_setup(0, 2600, 2600, 0);
            motor_hr_base(2993, 242);
            s_hm.vmax = 2993.0f * (float)bv[k] / 242.0f;
            for (int t = 0; t < 1200; t++) {
                assert(param_set_ram(P_BAT_DV, (int16_t)((((t >= 500) && (t < 600)) || (t >= 900)) ? 0 : bv[k])) == 0);   /* 0 을 1 s, 다시 3 s */
                hm_tick(100);
                if ((t >= 450) && (D.vin_out != want[k])) { moved++; }
            }
            vf = motor_hr.vf;
            D.flag_run = 0;
            motor_feedback_update();
            printf("  여유 확보 전압 0 읽힘 %.1f V: 1 s·3 s 동안 기준 %d, 바뀐 틱 %d\n", (float)bv[k] * 0.1f, D.vin_out, moved);
            assert((moved == 0) && (D.vin_out == want[k]) && (motor_hr.vf == vf) && (vf == (int32_t)bv[k] * 256L));
        }
    }
    {   /* 11 하한이 오름: 저장 1500 rpm·24.2 V(상한 1500 − 340 = 1160 < 지령 1575), 지령 1575 → 2835 면
         * 상한이 하한 2835 / 2 = 1417 로 바로 오르고(올림 이력 없이) 그 아래로 가지 않는다 */
        int16_t lo = 32767;
        hm_setup(0, 1575, 1575, 0);
        motor_hr_base(1500, 242);
        (void)param_set_ram(P_BAT_DV, 242);
        for (int t = 0; t < 500; t++) { hm_tick(100); }
        assert(motor_hr_cmd() == 1500 - 340);
        D.speed_cmd = 2835;
        for (int t = 0; t < 1000; t++) {
            hm_tick(100);
            if (motor_hr_cmd() < lo) { lo = motor_hr_cmd(); }
        }
        printf("  여유 확보 하한 오름: 지령 1575 → 2835, 상한 최저 %d, 끝 기준 %d\n", lo, D.vin_out);
        assert((lo == 2835 / 2) && (D.vin_out == 2835 / 2));
    }
    motor_hr_off = 0;
#endif

    {   /* 합 포화 되돌림(v0.48.0): 모형 (가)에서 고치기 전(v0.47.0, PI 단독 4000 만 봄)보다 4000·0 에 덜 붙는다 */
        int st, rl;
        float vm;
        sat_run(0, &st, &rl, &vm);
        printf("  합 포화 위: 내린 뒤 토크 4000 %d틱, 풀림 %d틱\n", st, rl);
        assert(st <= 5 && rl <= 5);                     /* 고치기 전 18틱·18틱 */
        sat_run(1, &st, &rl, &vm);
        printf("  합 포화 아래: 감속부터 토크 0 %d틱, 바닥 뒤 토크 0 %d틱, 바닥 뒤 최저 %.0f rpm\n", st, rl, vm);
        assert(st <= 25 && rl <= 20 && vm > 50.0f);     /* 고치기 전 47틱·42틱·6 rpm */
    }

    /* 엔코더 고착: 지령 바닥 이상, 오른쪽만 펄스, 왼쪽은 N 틱 무펄스 */
    setup();
    D.amp_run = 1;
    D.w_cmd[0] = D.w_cmd[1] = 500;
    for (int i = 0; i < 20; i++) { motor_encoder_pulse(1); motor_feedback_update(); motor_stall_check(); }
    assert(D.system_err == 0);                     /* 꺼져 있다 */
    (void)param_set(P_ENC_STALL_TICKS, 5);
    for (int i = 0; i < 4; i++) { motor_encoder_pulse(1); motor_feedback_update(); motor_stall_check(); }
    assert(D.system_err == 0);
    motor_encoder_pulse(1); motor_feedback_update(); motor_stall_check();
    assert(D.system_err == ERR_ENC_L_STALL);
    setup();
    D.amp_run = 1;
    D.w_cmd[0] = D.w_cmd[1] = 500;
    for (int i = 0; i < 20; i++) { motor_feedback_update(); motor_stall_check(); }
    assert(D.system_err == 0);                     /* 둘 다 멈추면 고착이 아니다 (정지 상태) */
    (void)param_set(P_ENC_STALL_TICKS, 0);

    puts("test_motor ok");
    return 0;
}
