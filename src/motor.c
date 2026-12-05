/* motor.c - rpm 피드백, 속도 PI, S커브, 주행 단계 400~405 */
#include "agv/motor.h"
#include "agv/branch.h"
#include "agv/drive.h"
#include "agv/guide.h"
#include "agv/param.h"
#include "agv/steer.h"
#include "agv/stop.h"
#include "agv/tune.h"     /* AGV_DEV_TESTS */

float sqrtf(float x);
float atanf(float x);

#define D agv_drive
#define P param_dv

#define RPM_CONST            500000000L    /* SYSCLK 100 MHz, 12 PPR */
#define TCNT_SYSCLK_PER_TICK 1000000L
#define IDLE_TICKS_MAX       1000
/* 저속(LOS/2 아래)은 엔코더 펄스가 드물어(1회전 12펄스) 속도 제어가 계단처럼 거칠다. 가속 때 그 구간 체류를 줄인다 */
#define SCV_LOW_ACC_DIV      2
#define SCV_LOW_ACC_MIN      5
#define GUIDE_RISK_DCC       60
#define GUIDE_RISK_ACC       20
#define GUIDE_RISK_THRESHOLD 10
#define GUIDE_REALIGN_RANGE  3
#define GUIDE_REALIGN_TICKS  10
#define TAPE_SLIP_MIN_DEG    3.0f    /* 이만큼 돈 뒤에 슬립비를 잰다. 초반 잡음을 뺀다 */
/* 슬립 보정 범위 ±25%. 탐색 범위는 보정 전·후 목표를 함께 덮으므로 측정이 틀려도 라인이 범위 밖으로 나가지 않는다 */
#define TAPE_SLIP_LOW        0.8f
#define TAPE_SLIP_HIGH       1.25f
#define TAPE_SLIP_POS        12      /* 출발 라인이 이 안일 때만 슬립을 잰다. 센서 가장자리는 위치가 포화한다 */
#define TAPE_LOST_TICKS      5       /* 라인이 이 틱을 넘게 안 보이면 출발 라인을 벗어난 것 */
#define TAPE_SLOW_POS        12      /* 새 라인이 이 안에 들면 라인을 잡은 것(단계 2) */
#define TAPE_CENTER_POS      1       /* 이 안이면 회전을 끝낸다 */
/* 회전 끝 한 번의 등감속(v0.38.0, tape_brake). 지령이 v 에서 0 으로 가는 동안 실제가 더 가는 거리 = τ·v_실제(1차 지연·순수 지연 모두) */
#ifndef TAPE_LAG_TICKS
#define TAPE_LAG_TICKS       20      /* τ: 지령 → 실제 회전 지연 틱(바퀴 + 센서 10 ms + 응답 1.6 ms) */
#endif
#ifndef TAPE_LEFT_SLEW_DEG
#define TAPE_LEFT_SLEW_DEG   0.07f   /* 감속에 쓰는 남은 각이 가이드 측정값 쪽으로 한 틱에 옮겨 가는 상한(도). 칸이 바뀔 때 계단을 없앤다. 모의: 0.05 각 오차 평균 0.62도, 0.1 감속 20% 넘게 꺼짐 14번 */
#endif
#define TAPE_PLAN_SHARE      0.85f   /* 정속에서 필요 감속도가 회전 감속(DCC) × 이 값에 닿으면 감속을 시작한다. 나머지는 늦은 추정 보정 여유 */
#ifndef TAPE_NOISE_MARGIN
#define TAPE_NOISE_MARGIN    4       /* 잡음 각: 센서 끝 이만큼 단위 안쪽(가장자리 포화·덩어리 판정 여유) */
#endif
#define TAPE_SETTLE_TICKS    20      /* 중앙에서 선 뒤 0.2 s 기다리고 바퀴가 서면 편차를 본다 */
#define TAPE_SETTLE_MAX      100     /* 바퀴가 안 서도 1 s 면 본다 */
#define TAPE_FIX_MAX         2       /* 보정 횟수 상한 */
#define TAPE_FIX_DEG         5.0f    /* 보정 한 번의 회전각 상한 */
#define TAPE_FIX_LOST_TICKS  10      /* 정착·보정 중 선 잃음은 이만큼 이어져야 인정한다. 일시정지 뒤 재개 첫 틱은 선 없음으로 시작한다 */
#define PI_F                 3.14159265f

agv_drive_t agv_drive;
#if AGV_DEV_TESTS
float motor_speed_ff(void) { return param_tst_speed_old ? P.speed_ff : MOTOR_SPEED_FF; }

/* TST 6·7·8 속도 루프 좌우 차 비례(v0.65.0, 주행 중만). 긴 차 모의에서 좌우 차 공진(0.5 Hz, 감쇠비 0.14)의 감쇠를 올린다.
 * 좌우 차의 반 오차 ((지령 − rpm)왼쪽 − (지령 − rpm)오른쪽) / 2 를 1차 지연 0.1 s 로 걸러 Kp × (배수 − 1) 배를 왼쪽 PI 에 +, 오른쪽에 −.
 * 평균 몫·적분은 그대로라 가감속 추종은 같다. 거르지 않은 Kp ×4·×8 은 빠른 바퀴(토크 모형 10.7 ms)에서 틱마다 뒤집히는 토크 진동을 냈다(모의).
 * 줄 따라가기 중에만 오차를 넣는다: 두 바퀴 rpm TST_RPM_MIN 이상(틱마다 새 주기)·지령 0 아님, 정지 중·정지 제동·분기·출발 정렬·GD 구간 조향 고정 아님.
 * 그 밖에는 0 을 넣어 같은 0.1 s 로 빠진다(한 틱에 다 빠지지 않는다). 더하는 양은 ±MOTOR_DIFF_MAX */
#define MOTOR_DIFF_LPF 0.1f      /* 10 ms / 0.1 s */
#define MOTOR_DIFF_MAX 450.0f    /* 맞춘 긴 차 모형 직선(6 m 뒤, 20·30 m/min, 바퀴 지연 ±50 %)에서 나온 최대 225(×8)의 2배 */
static float s_edf;
static float diff_p(int16_t input)
{
    int16_t c0 = (int16_t)(D.add_speed_l + input), c1 = (int16_t)(D.add_speed_r + input);
    float e = 0.0f;
    if ((c0 > 0) && (c1 > 0) && (D.rpm[0] >= TST_RPM_MIN) && (D.rpm[1] >= TST_RPM_MIN) && !D.flag_stopping && !stop_is_braking()
        && (D.branch_start == 0) && (D.start_align == 0) && !D.steer_hold) {
        e = 0.5f * (float)((int32_t)c0 - D.rpm[0] - c1 + D.rpm[1]);
    }
    s_edf += (e - s_edf) * MOTOR_DIFF_LPF;
    e = ((param_tst == 7) ? (MOTOR_SPEED_KP * 7.0f) : (MOTOR_SPEED_KP * 3.0f)) * s_edf;   /* 7 은 ×8, 6·8 은 ×4 */
    return (e > MOTOR_DIFF_MAX) ? MOTOR_DIFF_MAX : ((e < -MOTOR_DIFF_MAX) ? -MOTOR_DIFF_MAX : e);
}
#endif

static struct {
    volatile uint16_t pulse_seq[2];
    uint16_t observed_seq[2];
    int16_t  idle[2];
    int16_t  fresh[2];
    int16_t  pre_rpm[2];
    int16_t  hist[2][5];       /* w_rpm_flt_add1~5 */
    int16_t  steer_gate;       /* CntTimer50ms */
    int16_t  stall_cnt[2];     /* 지령이 바닥 속도 이상인 연속 틱 */
    int16_t  raw[2];           /* 스파이크 컷 전 rpm */
    int16_t  force[2], forcing;
    int16_t  spike;            /* 스파이크 컷. 0 = MOTOR_RPM_SPIKE */
} s_motor;

/* 정렬 회전 끝: 라인을 잡은 뒤 남은 각(tape_left_guide) */
static struct { int16_t have, prev; int32_t at; float left; } s_tr;
/* 정렬 회전 끝: 이번 틱 지령을 tape_brake 가 직접 정했다(S커브를 거치지 않는다) */
static int16_t s_direct;
/* 정렬 회전 끝: 감속에 쓰는 남은 각(tape_left_filter). 엔코더로 돈 만큼 매 틱 빼고 측정값과의 차는 TAPE_LEFT_SLEW_DEG 까지 */
static struct { int16_t ok; int32_t turned; float left; } s_lf;

#if AGV_DEV_TESTS
/* 조향 여유 확보(motor.h, 개발 이미지만). 상수 근거 */
#define HR_TOP_LO   500      /* 저장 최고 rpm 이 이 범위 밖이면 기능 없음: 지령 상한 4095·스파이크 컷 6000(ident.h TOP_*) 안의 상식 범위 */
#define HR_TOP_UP   6000
#define HR_BAT_LO   200      /* 저장 전압 20.0~30.0 V(24 V 계통. 낮음 23.0·높음 28.0 경보 둘레) 밖이면 기능 없음 */
#define HR_BAT_UP   300
#define HR_UNITS    4        /* 여유 편차: Kp 가 오르기 시작하는 편차(steer.c GUIDE_KP_RAMP_LO). 그 안이 평소 줄 따라가기 */
#define HR_MIN      150      /* 여유 최소 rpm: rpm 1표본 잡음 ±100 + 추종 ±40 */
#define HR_HYS      30       /* 올림 문턱 rpm: 전압 0.1 V 칸(24 V 에서 약 12 rpm)보다 커서 일정한 조건에서 상한이 그대로다 */
#define HR_DHYS     10       /* 내림 문턱 rpm: 0.1 V 칸을 오가는 전압을 2.56 s 로 거른 떨림(σ 약 3 rpm)으로 상한이 조금씩 내려앉지 않게 */
#define HR_PK_HOLD  300      /* 조향 봉우리를 3 s 잡아 둔다: 주기 6 s 까지의 사행은 봉우리 사이에서 상한이 오르내리지 않는다. 그 뒤 틱당 1 rpm 줄어든다 */

motor_hr_t motor_hr;
int16_t motor_hr_off;

static int16_t hr_off(void) { return (int16_t)(motor_hr_off || (param_tst == 9)); }   /* TST 9: 비교 시험용으로 끈다 */

void motor_hr_base(int16_t top_rpm, int16_t bat_dv)
{
    int16_t ok = (int16_t)((top_rpm >= HR_TOP_LO) && (top_rpm <= HR_TOP_UP) && (bat_dv >= HR_BAT_LO) && (bat_dv <= HR_BAT_UP));
    motor_hr.top = ok ? top_rpm : 0;
    motor_hr.vbase = ok ? bat_dv : 0;
}

/* 매 틱(motor_feedback_update). 전압 dV × 256. 주행 중(flag_run)은 1/256 = 2.56 s 로 거르고(부하 처짐·잡음),
 * 주행 밖(서 있음)은 그대로 따른다: 부팅 직후·충전·교체 뒤 출발 첫 틱에 상한이 바로 맞는다.
 * 20.0 V(HR_BAT_LO) 아래로 읽힌 틱은 측정 이상으로 보고 거르지도 따르지도 않는다(vf 그대로, 처음부터면 기능 없음) */
static void hr_volt(void)
{
    int32_t v = (int32_t)param_get(P_BAT_DV) * 256L;
    if (v < (int32_t)HR_BAT_LO * 256L) { return; }
    motor_hr.vf = ((motor_hr.vf > 0) && D.flag_run) ? (motor_hr.vf + ((v - motor_hr.vf) >> 8)) : v;
}

/* 상한의 하한 max(SPN, 지령/2): 차가 서지 않게. 하한에서도 모자라면 예전대로 간다 */
static int16_t hr_floor(void) { return (D.speed_cmd / 2 > P.min_speed) ? (int16_t)(D.speed_cmd / 2) : P.min_speed; }

int16_t motor_hr_cmd(void)
{
    int16_t c = D.speed_cmd, lim = motor_hr.cap;
    if ((lim >= c) || hr_off()) { return c; }
    return lim;
}

/* 주행 단계 한 틱(motor_drive_step). 예측 = 저장 최고 rpm × 거른 전압 / 저장 전압(int32), 상한 = 예측 − 여유 */
static void hr_tick(void)
{
    motor_hr_t *h = &motor_hr;
    int16_t a = (D.add_speed_l >= 0) ? D.add_speed_l : (int16_t)(-D.add_speed_l), fl = hr_floor(), gd = param_get(P_GUIDE_DIST_MM);
    int32_t x, m;

    if ((h->top <= 0) || (h->vf <= 0)) { h->avail = 0; h->cap = 0x7FFF; return; }    /* 저장값·전압 없음: 기능 없음 */
    /* 조향 봉우리는 줄 따라가기 중에만: 분기·정지·위험 감속·출발 정렬·GD 조향 고정의 일부러 건 조향은 넣지 않는다 */
    if (D.flag_run && !D.flag_stopping && !D.risk_stop && !D.obs_on && (D.branch_start == 0) && !D.steer_hold && (D.start_align == 0)) {
        if (a >= h->pk)       { h->pk = a; h->pkh = HR_PK_HOLD; }
        else if (h->pkh > 0)  { h->pkh--; }
        else                  { h->pk--; }
    }
    x = ((int32_t)h->top * h->vf) / ((int32_t)h->vbase * 256L);
    h->avail = (int16_t)((x > 0x7FFE) ? 0x7FFE : x);
    x = h->avail;                       /* 자른 값으로 잇는다: 아래 cap++ 이 int16 을 넘지 않는다 */
    m =(int32_t)HR_UNITS * (int32_t)D.p_kp * 250L / ((gd > 0) ? gd : 250) + h->pk;   /* 조향 P = K_P × 편차 × 250 / GD(steer.c STEER_GUIDE_REF_MM) */
    x -= (m > HR_MIN) ? m : HR_MIN;
    if (x < fl) { x = fl; }
    if (h->cap < fl) { h->cap = fl; }   /* 하한은 올림 이력을 타지 않는다: 지령이 올라 하한이 오르면 바로 하한으로 */
    if (x < (int32_t)h->cap - HR_DHYS)     { h->cap = (int16_t)x; }   /* 내림은 바로(램프가 S커브·DCC 로 따라간다) */
    else if (x > (int32_t)h->cap + HR_HYS)  { h->cap++; }              /* 올림은 틱당 1 rpm */
}
#endif

void motor_reset(void)
{
    uint16_t i, k;
    for (i = 0; i < 2; i++) {
        s_motor.pulse_seq[i] = 0;
        s_motor.observed_seq[i] = 0;
        s_motor.idle[i] = IDLE_TICKS_MAX;
        s_motor.fresh[i] = 0;
        s_motor.pre_rpm[i] = 0;
        for (k = 0; k < 5; k++) { s_motor.hist[i][k] = 0; }
    }
    s_motor.steer_gate = 0;
    s_motor.stall_cnt[0] = s_motor.stall_cnt[1] = 0;
    s_motor.raw[0] = s_motor.raw[1] = 0;
    s_motor.forcing = 0;
    s_motor.spike = 0;
    s_tr.have = 0;
    s_lf.ok = 0;
#if AGV_DEV_TESTS
    {   /* 전원 투입: 저장값은 부팅이 motor_hr_base 로 다시 넣는다 */
        static const motor_hr_t hr0 = { 0, 0, 0, 0x7FFF };
        motor_hr = hr0;
    }
#endif
}

static int16_t dac_clamp(int16_t v) { return (v < 0) ? 0 : ((v > MOTOR_DAC_MAX) ? MOTOR_DAC_MAX : v); }

void motor_dac_force(int16_t left, int16_t right)
{
    s_motor.force[0] = dac_clamp(left);
    s_motor.force[1] = dac_clamp(right);
    s_motor.forcing = 1;
}

void    motor_dac_release(void)             { s_motor.forcing = 0; }
int16_t motor_dac_forced(void)              { return s_motor.forcing; }
int16_t motor_raw_rpm(uint16_t wheel)       { return s_motor.raw[wheel]; }
void    motor_spike_set(int16_t rpm)        { s_motor.spike = (rpm > 0) ? rpm : 0; }
int16_t motor_spike(void)                   { return (s_motor.spike > 0) ? s_motor.spike : MOTOR_RPM_SPIKE; }

void    motor_encoder_pulse(uint16_t wheel) { s_motor.pulse_seq[wheel]++; }
int16_t motor_idle_ticks(uint16_t wheel)    { return s_motor.idle[wheel]; }
int16_t motor_fresh_pulse(uint16_t wheel)   { return s_motor.fresh[wheel]; }
uint16_t motor_pulse_seq(uint16_t wheel)    { return s_motor.pulse_seq[wheel]; }

/* ---- rpm 피드백 ---- */

void motor_feedback_update(void)
{
    uint16_t i;

    for (i = 0; i < 2; i++) {
        uint16_t sequence = s_motor.pulse_seq[i];
        int32_t period = D.period[i];
        int32_t cur = 0;

        s_motor.fresh[i] = (sequence != s_motor.observed_seq[i]);
        s_motor.observed_seq[i] = sequence;
        if (s_motor.fresh[i]) { s_motor.idle[i] = 0; }
        else if (s_motor.idle[i] < IDLE_TICKS_MAX) { s_motor.idle[i]++; }

        if ((period > 0) && (s_motor.idle[i] < STOP_QUIET_TICKS)) {
            cur = RPM_CONST / period;
            /* 저속에서 캡처가 늦으면 값이 계단으로 남는다. 경과 틱으로 상한을 낮춘다 */
            if (s_motor.idle[i] > 0) {
                int32_t bound = RPM_CONST / ((int32_t)s_motor.idle[i] * TCNT_SYSCLK_PER_TICK);
                if (cur > bound) { cur = bound; }
            }
        }

        s_motor.raw[i] = (int16_t)((cur > 32767L) ? 32767L : cur);
        /* 컷 = max(MOTOR_RPM_SPIKE, 지령 × 5/4 + 600): 곡선 바깥 바퀴 지령이 3500 을 넘어도 실측을 쓴다. 시험이 준 컷은 그대로 */
        int32_t cut = (int32_t)D.w_cmd[i] * 5 / 4 + 600;
        if ((s_motor.spike > 0) || (cut < MOTOR_RPM_SPIKE)) { cut = motor_spike(); }
        if (cur > cut) { D.rpm[i] = s_motor.pre_rpm[i]; }
        else           { s_motor.pre_rpm[i] = D.rpm[i] = (int16_t)cur; }

        /* 합은 32비트: 컷이 지령 × 5/4 + 600 이라 표본이 5462 를 넘으면 여섯 합이 16비트 int 를 넘는다 */
        D.rpm_avg[i] = (int16_t)(((int32_t)D.rpm[i] + s_motor.hist[i][0] + s_motor.hist[i][1] + s_motor.hist[i][2]
                                  + s_motor.hist[i][3] + s_motor.hist[i][4]) / 6);
        D.rpm_flt[i] = (int16_t)(((float)D.rpm_flt[i] * 0.9f) + ((float)D.rpm_avg[i] * 0.1f));

        s_motor.hist[i][4] = s_motor.hist[i][3];
        s_motor.hist[i][3] = s_motor.hist[i][2];
        s_motor.hist[i][2] = s_motor.hist[i][1];
        s_motor.hist[i][1] = s_motor.hist[i][0];
        s_motor.hist[i][0] = D.rpm[i];
    }
    D.rpm_fit_sum = (int16_t)(D.rpm_flt[0] + D.rpm_flt[1]);
#if AGV_DEV_TESTS
    hr_volt();                  /* 조향 여유 확보 전압 거름: 매 틱, 서 있을 때도 */
#endif
}

/* 지령은 바닥 속도 이상인데 한쪽 바퀴만 펄스가 끊기면 엔코더·바퀴 이상이다.
 * 램프 구간은 지령 연속 틱으로, 정지 바닥 학습 구간은 제동 중 제외로 뺀다 */
void motor_stall_check(void)
{
    int16_t n = P.stall_ticks;
    uint16_t i;

    if ((n <= 0) || !D.amp_run || stop_is_braking() || ((D.control != RUN_DRIVE) && (D.control != RUN_TURN))) {
        s_motor.stall_cnt[0] = s_motor.stall_cnt[1] = 0;
        return;
    }
    for (i = 0; i < 2; i++) {
        if (D.w_cmd[i] >= stop_min_rpm()) { if (s_motor.stall_cnt[i] < IDLE_TICKS_MAX) { s_motor.stall_cnt[i]++; } }
        else                            { s_motor.stall_cnt[i] = 0; }
    }
    for (i = 0; i < 2; i++) {
        uint16_t other = 1u - i;
        if ((s_motor.stall_cnt[i] >= n) && (s_motor.idle[i] >= n) && (s_motor.idle[other] < n) && (D.system_err == 0)) {
            D.system_err = (i == 0) ? ERR_ENC_L_STALL : ERR_ENC_R_STALL;
        }
    }
}

/* ---- 속도 PI ---- */

static int16_t jog_wheel_cmd(uint16_t i, int16_t input)
{
    int16_t add_this  = (i == 0) ? D.add_speed_l : D.add_speed_r;
    int16_t add_other = (i == 0) ? D.add_speed_r : D.add_speed_l;
    int16_t only_this = (i == 0) ? D.jog_left_only : D.jog_right_only;
    uint16_t own_stop = (i == 0) ? 0xB : 0x7;     /* 이 키는 이 바퀴를 세우고 반대 바퀴만 돌린다 */
    uint16_t other_stop = (i == 0) ? 0x7 : 0xB;

    if ((add_this == 0) && ((uint16_t)D.jog_bits == own_stop)) {
        D.w_err[i] = 0;
        D.rpm_avg[i] = 0;
        return 0;
    }
    if ((add_other == 0) && ((uint16_t)D.jog_bits == other_stop)) {
        return add_this;
    }
    if ((only_this == 1) && (D.jog_stopping == 1)) {
        D.w_err[i] = 0;
        return 0;
    }
    return (int16_t)(add_this + input);
}

void motor_speed_pi(int16_t input)
{
    const float ff = motor_speed_ff();
#if AGV_DEV_TESTS   /* TST 2: 예전 루프(되먹임 6표본 평균, *_OLD 이득) */
    static const float ka_new = 1.0f / MOTOR_SPEED_KP, ka_old = 1.0f / MOTOR_SPEED_KP_OLD;
    const int16_t old = param_tst_speed_old;
    const float kp = old ? MOTOR_SPEED_KP_OLD : MOTOR_SPEED_KP, ki = old ? MOTOR_SPEED_KI_OLD : MOTOR_SPEED_KI, ka = old ? ka_old : ka_new;
#define PI_FB(i) (old ? D.rpm_avg[i] : D.rpm[i])
#else
    static const float ka = 1.0f / MOTOR_SPEED_KP;
    const float kp = MOTOR_SPEED_KP, ki = MOTOR_SPEED_KI;
#define PI_FB(i) (D.rpm[i])
#endif
    uint16_t i;
#if AGV_DEV_TESTS
    const int16_t dp = (int16_t)((D.control == RUN_DRIVE) && (param_tst >= 6) && (param_tst <= 8));
    float xd = 0.0f;
    if (dp) { xd = diff_p(input); } else { s_edf = 0.0f; }   /* 주행이 아니면(회전·조그·정지 상태) 지운다 */
#endif

    D.v_cmd = input;
    for (i = 0; i < 2; i++) {
        switch (D.control) {
        case RUN_JOG:   D.w_cmd[i] = jog_wheel_cmd(i, input); break;
        case RUN_DRIVE: D.w_cmd[i] = (int16_t)(((i == 0) ? D.add_speed_l : D.add_speed_r) + input); break;
        case RUN_TURN:  D.w_cmd[i] = input; break;
        default:        break;
        }
        if (D.w_cmd[i] < 0) { D.w_cmd[i] = 0; }
        D.w_err_1[i] = D.w_err[i];
        D.w_err[i] = (int16_t)(D.w_cmd[i] - PI_FB(i));
        if (D.w_cmd[i] == 0) {
            D.w_err[i] = 0;
            D.w_pi_out[i] = D.iref_it[i] = D.iref_fb[i] = 0.0f;
        }
        /* 역계산 anti-windup: 지난 틱에 PI 가 낼 수 있는 범위를 넘은 만큼(iref_fb - w_pi_out)을 적분에 되돌린다 */
        D.iref_it[i] += ki * ((float)D.w_err[i] - ka * (D.iref_fb[i] - D.w_pi_out[i]));
        D.iref_fb[i] = kp * (float)D.w_err[i] + D.iref_it[i];
#if AGV_DEV_TESTS
        if (dp && (D.w_cmd[i] != 0)) { D.iref_fb[i] += (i == 0) ? xd : -xd; }   /* 지령 0 인 바퀴(PI 를 지운다)에는 넣지 않는다 */
#endif
        D.w_pi_out[i] = D.iref_fb[i];
        {   /* 피드포워드: 지령 rpm 에 비례한 토크를 더해 PI 가 메울 몫을 줄인다 */
            float f = ff * (float)D.w_cmd[i], tq;
#if AGV_DEV_TESTS
            if (old) {      /* 예전 루프(TST 2)는 견줄 기준이라 그대로: PI 단독 상한만 본다 */
                if (D.w_pi_out[i] > MOTOR_TORQUE_LIMIT) { D.w_pi_out[i] = MOTOR_TORQUE_LIMIT; }
                tq = D.w_pi_out[i] + f;
                if (tq > MOTOR_TORQUE_LIMIT) { tq = MOTOR_TORQUE_LIMIT; }
                D.tq_cmd[i] = (tq > 0.0f) ? (int16_t)tq : 0;
                continue;
            }
#endif
            /* 출력 단은 합 PI + f 를 [0, 4000] 으로 자른다(w_cmd ≥ 0, 후진은 방향 출력이 맡는다).
             * 그래서 PI 가 낼 수 있는 범위는 [-f, 4000 - f]. 합이 묶이지 않으면 예전과 비트까지 같다 */
            tq = D.w_pi_out[i] + f;
            if (tq > MOTOR_TORQUE_LIMIT) { tq = MOTOR_TORQUE_LIMIT; D.w_pi_out[i] = MOTOR_TORQUE_LIMIT - f; }
            else if (tq < 0.0f)          { tq = 0.0f;               D.w_pi_out[i] = -f; }
            D.tq_cmd[i] = (int16_t)tq;
        }
    }
}

void motor_velocity(int16_t input)
{
    D.last_input = input;
    if (input == 0) {
        D.add_speed_l = D.add_speed_r = 0;
        D.offset_kp = 0;
        D.p_pi_out = 0.0f;
    }
    /* 평균 지령은 두고 두 바퀴 지령을 검증된 바닥 위에 둔다. 조향 권한은 바닥에서 0 이 된다.
     * 바닥이 150 이하면 바닥 아래 정지 꼬리도 0. 배운 바닥은 바닥 아래를 묶지 않는다 */
    int16_t fl = stop_floor_rpm();
    if (stop_is_braking() && ((input >= fl) || (fl <= STOP_FLOOR_RPM))) {
        int16_t limit = (int16_t)(input - fl);
        if (limit < 0) { limit = 0; }
        if (limit > STOP_COMMAND_MAX_RPM - input) { limit = (int16_t)(STOP_COMMAND_MAX_RPM - input); }
        D.add_speed_l = stop_clamp(D.add_speed_l, (int16_t)(-limit), limit);
        D.add_speed_r = stop_clamp(D.add_speed_r, (int16_t)(-limit), limit);
    }
    motor_speed_pi(input);
}

/* ---- S커브 ---- */

/* S커브 한 틱. 가속도 *accel 은 저크로만 바뀌고 한계(acc·dcc, 가감속도 상한)를 넘지 않는다.
 * 저크 고정 STOP_JERK_NUM/STOP_JERK_DEN = 2.4 rpm/틱²: 속도 변화가 작으면 한계 전에 풀려 최고 가감속도가 √(2.4 × 변화)쯤이 된다.
 * 예전(SCV_JERK_OLD, 위험 감속)은 한계/8(어느 속도든 8틱에 한계). 가속도·한계는 많아야 60 남짓이라 16비트로 계산한다.
 * 저속 구간 가속 상한(max(5, ACC/2))은 둔다: 저크는 오르는 빠르기만 정하고 엔코더가 드문 구간의 가속도 크기는 그대로 묶어야 한다.
 * 예전 저속 DCC 하한 20(flags b0, min_speed 2배 아래)은 뺐다: P_DCC 한계가 20~60 이라 늘 DCC 그대로였다(공차 값도 그 하한 아래면
 * 적재 값). 인자는 호출자(ident.c 등)를 위해 남긴다.
 * stop.c 의 정지 램프도 이 함수를 쓴다(llow -1, flags 0) */
int16_t motor_scv_core(int16_t vin, int16_t *vout, int16_t acc, int16_t dcc, int16_t llow,
                       int16_t min_speed, int16_t stop_floor, int16_t flags, int16_t *accel)
{
    int16_t low_acc = param_quirk(QUIRK_LOW_ACC) ? SCV_LOW_ACC_MIN : (int16_t)(acc / SCV_LOW_ACC_DIV);
    int16_t v = *vout, a, m, s = (vin >= v) ? 1 : -1, n, j = 1;
    int16_t lim = ((v >= 0) == (s > 0)) ? (((v > llow) || (acc < SCV_LOW_ACC_MIN)) ? acc
                : ((low_acc > SCV_LOW_ACC_MIN) ? low_acc : SCV_LOW_ACC_MIN)) : dcc;
    /* 주행 저크 = min(2.4, 예전 한계/8): 한계 24 미만(예전 저크 1·2)은 예전 저크 그대로라 출발이 예전보다 날카롭지 않다.
     * 정지 램프(llow -1)는 2.4 그대로: 위치 정지 끝 꼬리(STOP_TAIL_RPM_TICKS)가 저크 2.4 로 계산돼 있다.
     * SCV_JERK_OLD(위험 감속)는 늘 예전 저크. LG b11 로 예전 저크·바닥 계단을 되살리던 길은 버렸다(v0.40.0) */
    int16_t slow = (int16_t)((flags & SCV_JERK_OLD) || ((llow >= 0) && (lim < 3 * STOP_JERK_DIV)));

    (void)min_speed;
    (void)stop_floor;

    if (v == 0) { *accel = 0; }
    a = *accel;
    m = (a >= 0) ? a : (int16_t)(-a);
    if (slow) {         /* 예전: 지금 가속도를 0 까지 푸는 동안 바뀌는 속도(넉넉히) */
        j = (int16_t)(lim / STOP_JERK_DIV);
        if (j < 1) { j = 1; }
        n = (int16_t)((m + j - 1) / j);
        n = (int16_t)(m * (n + 1) / 2);
    }
    else {              /* 한 칸 더 올린 뒤 0 까지 푸는 동안 바뀌는 속도 ≈ (m + J)(m + 2J) / 2J. m(m + 10) / 2J 로 둔다:
                         * m 이 4 넘으면 넉넉하고(일찍 푼다), 0 이면 0 이라 남은 차가 있으면 다시 민다 */
        n = (int16_t)(m * (m + 10) * STOP_JERK_DEN / (2 * STOP_JERK_NUM));
    }
    /* 목표 가속도 n: 남은 차가 그 안이면 0 으로 푼다 */
    n = ((int16_t)((vin - v) * s) <= n) ? 0 : (int16_t)(lim * s);
    if (a != n) {
        int16_t up = (a < n) ? 1 : -1;
        if (slow) { a = (int16_t)(a + up * j); }
        else {      /* 가속도 칸 k = 가속도 ÷ 2.4 반올림. 한 칸씩 옮겨(2 또는 3) 평균 2.4 */
            j = (int16_t)((m * STOP_JERK_DEN + STOP_JERK_NUM / 2) / STOP_JERK_NUM);
            a = (int16_t)((((a < 0) ? -j : j) + up) * STOP_JERK_NUM / STOP_JERK_DEN);
        }
        if ((a - n) * up > 0) { a = n; }
    }
    v = (int16_t)(v + a);
    if ((v - vin) * s >= 0) {                             /* 목표에 닿거나 넘었다 */
        v = vin;
        a = 0;
    }
    *accel = a;
    *vout = v;
    return v;
}

int16_t motor_scv_speed(int16_t target, int16_t acc, int16_t dcc)
{
    /* 위험 감속은 늦어지면 안 된다: 예전 저크(DCC 60 이면 8틱에 한계)를 쓴다 */
    return motor_scv_core(target, &D.vin_out, acc, dcc, P.llow_speed, P.min_speed, P.min_speed,
                          (int16_t)((D.step == DRIVE_RISK_STOP) ? SCV_JERK_OLD : 0), &D.scv_accel);
}

#if AGV_START_ALIGN
static int16_t s_align_dev = -1;   /* 출발 정렬 속도 상한에 쓰는 편차. 정렬 단계 밖에서는 -1 */

/* 출발 정렬 속도 상한: |위치| ≤ DRIVE_ALIGN_DEV_LO 면 LLOW, ≥ DRIVE_ALIGN_DEV_HI 거나 선이 안 보이면 SPN, 사이는 곧게 잇는다.
 * 정렬이 나쁠수록 천천히 가서, 조향 상한(|v| × 1)이 같아도 차체가 도는 빠르기가 속도만큼 준다.
 * 편차가 줄면 바로, 늘면 DRIVE_ALIGN_DEV_HYS 늦게 따른다: 곡선을 따라가며 LED 한 칸(2단위)씩 오가는 위치에 목표가 오르내리지 않게 */
static int16_t motor_align_cap(void)
{
    int16_t dev = (D.guide_pos >= 0) ? D.guide_pos : (int16_t)(-D.guide_pos);
    if ((s_align_dev < 0) || (dev < s_align_dev))    { s_align_dev = dev; }
    else if (dev > s_align_dev + DRIVE_ALIGN_DEV_HYS) { s_align_dev = (int16_t)(dev - DRIVE_ALIGN_DEV_HYS); }
    dev = s_align_dev;
    if (D.guide_all_off || (dev >= DRIVE_ALIGN_DEV_HI)) { return P.min_speed; }
    if (dev <= DRIVE_ALIGN_DEV_LO) { return P.llow_speed; }
    return (int16_t)(P.llow_speed - (int32_t)(P.llow_speed - P.min_speed) * (dev - DRIVE_ALIGN_DEV_LO)
                                    / (DRIVE_ALIGN_DEV_HI - DRIVE_ALIGN_DEV_LO));
}
#endif

/* ---- 주행 단계 ---- */

static void step_change_speed(void)
{
    D.cur_speed = motor_scv_speed(D.speed_cmd, P.acc, P.dcc);
    motor_velocity(D.cur_speed);
    if (D.cur_speed == D.speed_cmd) { D.step = DRIVE_CRUISE; }
}

void motor_drive_step(void)
{
    int16_t obs_sensor = 0;

    if (D.drive_pre != 0) { D.drive_pre(); }

    if ((D.obs_use == 1) && !D.flag_stopping && !D.cross_in_flag && !D.cross_in_on
        && !D.cross_out_flag && !D.cross_out_on) {
        if (((P.for_obs > 0) && !D.backward && (D.obs_f || D.obs_f_ext)) ||
            ((P.back_obs > 0) && (D.backward == 1) && (D.obs_b || D.obs_b_ext))) {
            /* 시퀀스 이동(AGV_MOVE)은 위치 정지·교차선 찾기와 같이 감속 단계로 넘기지 않는다(장애물은 일시정지로 선다) */
            if ((D.tape_stop_kind == 0) && (D.tape_turn_dir == 0) && (D.turn_motion == 0) && (D.stop_pulses == 0) && (D.move_on == 0)) {
                obs_sensor = 1;
            }
        }
    }

    if (obs_sensor || D.pause_stop || D.cross_in_on || D.cross_out_on || D.ext_sen_on) {
        D.obs_on = 1;
        D.step = DRIVE_OBS_STOP;
        D.risk_stop = 0;           /* 위험 감속을 그친다. 다시 달릴 때 편차가 크면 다시 든다 */
        if (D.pause_stop) {
            D.action_err = ERR_PAUSE;
        }
        else if (D.cross_in_on || D.cross_out_on) {
            D.action_err = D.cross_ack_error ? ERR_CROSS_NO_ACK : ERR_CROSS_WAIT;
        }
        else if (obs_sensor) {
            D.action_err = ERR_OBSTACLE;
        }
    }
    else {
        D.obs_on = 0;
        if ((D.action_err == ERR_OBSTACLE) || (D.action_err == ERR_CROSS_WAIT) || (D.action_err == ERR_CROSS_NO_ACK)) {
            D.action_err = 0;
        }
    }

    if ((D.action_err == ERR_OBSTACLE) && D.pause_stop) { D.action_err = ERR_CROSS_WAIT; }

    /* 위험 감속(risk_stop 1)·재가속(2) 중 속도 지령(태그·ACS·교차선 찾기 등)이 단계를 DRIVE_CHANGE_SPEED 로
     * 덮었으면 그 위험 단계로 되돌린다. 새 지령은 위험 단계가 목표(motor_hr_cmd)로 따른다 */
    if (D.risk_stop && (D.step < DRIVE_RISK_STOP)) { D.step = (int16_t)(DRIVE_RISK_STOP - 1 + D.risk_stop); }

    if (!D.obs_on && !D.flag_stopping
        && ((D.step == DRIVE_CRUISE) || (D.step == DRIVE_CHANGE_SPEED) || (D.step == DRIVE_RISK_RESUME))) {
        if ((D.vin_out >= P.llow_speed)
            && ((D.guide_pos >= GUIDE_RISK_THRESHOLD) || (D.guide_pos <= -GUIDE_RISK_THRESHOLD))
#if AGV_START_ALIGN
            /* 출발 정렬 중은 이미 LLOW 아래다. 들어가면 목표가 0.7 × LOS 로 올라 속도 상한이 풀린다 */
            && (D.start_align != DRIVE_ALIGN_HOLD)
#endif
            ) {
            D.risk_stop = 1;
            D.guide_realign_cnt = 0;
            D.step = DRIVE_RISK_STOP;
        }
    }

    branch_run();
#if AGV_DEV_TESTS
    hr_tick();
#endif

#if AGV_START_ALIGN
    /* 출발 정렬 단계: 끝날 때까지 목표 = min(지령, 편차 상한 motor_align_cap). 지령은 그대로 두어 끝난 뒤 평소 S커브로 간다 */
    if (D.start_align != DRIVE_ALIGN_HOLD) { s_align_dev = -1; }
    if ((D.start_align == DRIVE_ALIGN_HOLD) && ((D.step == DRIVE_CRUISE) || (D.step == DRIVE_CHANGE_SPEED))) {
        int16_t cap = motor_align_cap();
        if (cap < D.speed_cmd) {
            D.step = DRIVE_CHANGE_SPEED;
            D.cur_speed = motor_scv_speed(cap, P.acc, P.dcc);
            motor_velocity(D.cur_speed);
            return;
        }
    }
#endif
#if AGV_DEV_TESTS
    /* 조향 여유 확보: 출발 정렬과 같이 지령은 두고 목표만 낮춘다. 낮출 때도 S커브(DCC)로. 위험 감속·재가속도 motor_hr_cmd 를 쓴다 */
    if ((motor_hr_cmd() < D.speed_cmd) && ((D.step == DRIVE_CRUISE) || (D.step == DRIVE_CHANGE_SPEED))) {
        D.step = DRIVE_CHANGE_SPEED;
        D.cur_speed = motor_scv_speed(motor_hr_cmd(), P.acc, P.dcc);
        motor_velocity(D.cur_speed);
        return;
    }
#endif
    switch (D.step) {
    case DRIVE_CHANGE_SPEED:
        step_change_speed();
        break;
    case DRIVE_CRUISE:
        D.vin_out = D.speed_cmd;
        D.scv_accel = 0;
        motor_velocity(D.speed_cmd);
        break;
    case DRIVE_OBS_STOP:
        if (D.obs_on) {
            stop_begin_runtime(stop_blocking_reason());
            (void)stop_run();
            break;
        }
        step_change_speed();
        break;
    case DRIVE_RISK_STOP: {
        /* 지령이 더 낮으면 지령 그대로다. 위험 감속이 속도를 올리지 않고, 아래 풀림 조건(cur_speed <= speed_cmd)이 성립한다 */
        int16_t risk = (int16_t)((float)P.low_speed * 0.7f);
        D.cur_speed = motor_scv_speed((risk < motor_hr_cmd()) ? risk : motor_hr_cmd(), GUIDE_RISK_ACC, GUIDE_RISK_DCC);
        motor_velocity(D.cur_speed);
        /* 선을 잃으면 위치가 0 이라 정렬로 보인다. 선이 보일 때만 센다(선 없이 재가속하지 않는다) */
        if ((D.cur_speed <= D.speed_cmd) && !D.guide_all_off
            && (D.guide_pos <= GUIDE_REALIGN_RANGE) && (D.guide_pos >= -GUIDE_REALIGN_RANGE)) {
            D.guide_realign_cnt++;
            if (D.guide_realign_cnt >= GUIDE_REALIGN_TICKS) {
                D.guide_realign_cnt = 0;
                D.risk_stop = 2;
                D.step = DRIVE_RISK_RESUME;
            }
        }
        else {
            D.guide_realign_cnt = 0;
        }
        break;
    }
    case DRIVE_RISK_RESUME:
        D.cur_speed = motor_scv_speed(motor_hr_cmd(), GUIDE_RISK_ACC, GUIDE_RISK_DCC);
        motor_velocity(D.cur_speed);
        if (D.cur_speed == motor_hr_cmd()) {
            D.risk_stop = 0;
            D.step = DRIVE_CRUISE;
        }
        break;
    default:
        break;
    }
}

/* ---- 테이프 회전 정렬 ---- */

/* 이 회전의 실제 1도당 두 바퀴 펄스. tagact_turn 이 넣은 turn_90(회전 보정비를 건 값), 없으면 휠 간격 값 */
static float tape_deg_pulse(void)
{
    return (float)((D.turn_90 > 0) ? D.turn_90 : P.turn_90) / 90.0f;
}

/* 센서 편차 → 회전각 펄스. 센서는 회전 중심에서 GD 앞이라 각 = atan(편차 / GD). 직선 근사는 큰 편차에서 각을 키운다 */
static int32_t guide_offset_to_pulse(int16_t guide)
{
    float offset_mm = (float)guide * guide_h_scale() * GUIDE_UNIT_MM;
    float angle_deg = atanf(offset_mm / P.guide_dist_mm) * (180.0f / PI_F);
    return (int32_t)(angle_deg * tape_deg_pulse());
}

static void tape_end(void)
{
    D.tape_step = 0;
    D.turn_pulses = 0;
    D.tape_align = 0;
    D.tape_fix_rev = 0;
    s_lf.ok = 0;
}

static int32_t abs32(int32_t v) { return (v < 0) ? -v : v; }

/* 편차(단위, 소수) → 회전각 펄스 */
static float guide_offset_to_pulse_f(float guide)
{
    return atanf(guide * guide_h_scale() * GUIDE_UNIT_MM / P.guide_dist_mm) * (180.0f / PI_F) * tape_deg_pulse();
}

/* 남은 펄스 left 에서 감속도 a = TAPE_PLAN_SHARE × 회전 감속, 지연 τ = TAPE_LAG_TICKS 로 설 수 있는 가장 큰 지령: v² = 2·a·(left/k - τ·v).
 * k = rpm·틱당 두 바퀴 펄스. 가운데 1단위 안에 들 때 바닥 속도가 되게 그만큼 뺀다. 보정 회전과 라인 찾기 속도(v_잡음)에 쓴다 */
static int16_t tape_decel(float left)
{
    float k = ((float)STOP_ENCODER_PPR / 6000.0f) * 2.0f;
    float a = TAPE_PLAN_SHARE * (float)stop_turn_dcc(), at = a * (float)TAPE_LAG_TICKS, v;
    int16_t vmax = stop_turn_vmax();
    left -= guide_offset_to_pulse_f((float)TAPE_CENTER_POS);
    v = (left > 0.0f) ? (sqrtf((at * at) + (2.0f * a * left / k)) - at) : 0.0f;
    if (v < (float)stop_min_rpm()) { return stop_min_rpm(); }
    return (v >= (float)vmax) ? vmax : (int16_t)v;
}

/* 정렬 회전 끝 한 번의 등감속. 매 틱 필요 감속도 a = v_지령² / (2·(left/k - τ·v_실제)), v_실제 = 두 바퀴 rpm 평균.
 * 정속에서 a 가 TAPE_PLAN_SHARE × 회전 감속에 닿으면 시작하고, 그 뒤는 지령을 a(0~회전 감속으로 묶음)만큼 직접 줄인다.
 * 다시 올리지 않고 정지 바닥 아래로 내리지 않는다. 바닥은 가운데 1단위 안에서 닿는다(left 에서 그만큼 뺀다).
 * 반환 -1 = 아직 감속 전. D.tape_plan_min: 0 감속 전, > 0 감속 중(마지막 지령), -1 라인 찾기(v_잡음) */
static float tape_left_filter(int32_t turned, float measured)
{
    float lim = TAPE_LEFT_SLEW_DEG * tape_deg_pulse(), e;

    if (!s_lf.ok || (turned < s_lf.turned)) {      /* 새 회전 */
        s_lf.left = measured;
        s_lf.ok = 1;
    }
    else {
        s_lf.left -= (float)(turned - s_lf.turned);
        e = measured - s_lf.left;
        s_lf.left += (e > lim) ? lim : ((e < -lim) ? -lim : e);
    }
    s_lf.turned = turned;
    return s_lf.left;
}

static int16_t tape_brake(float left)
{
    float k = ((float)STOP_ENCODER_PPR / 6000.0f) * 2.0f, dcc = (float)stop_turn_dcc();
    float vc = (float)D.vin_out, vr = 0.5f * (float)(abs32(D.rpm[0]) + abs32(D.rpm[1]));
    float d = (left - guide_offset_to_pulse_f((float)TAPE_CENTER_POS)) / k - (float)TAPE_LAG_TICKS * vr;
    float a = (d > 0.0f) ? ((vc * vc) / (2.0f * d)) : dcc;
    float v;

    if (D.tape_plan_min <= 0) {
        if (a < TAPE_PLAN_SHARE * dcc) { return -1; }
    }
    else if (vc > (float)D.tape_plan_min) { vc = (float)D.tape_plan_min; }
    v = vc - ((a > dcc) ? dcc : a) + 0.5f;
    if (v < (float)stop_min_rpm()) { v = (float)stop_min_rpm(); }
    D.tape_plan_min = (int16_t)v;
    return D.tape_plan_min;
}

static int16_t s_fix_side;   /* 보정 시작 때 편차 부호 */

/* 가운데에 왔다. 바닥 속도로 0 칸(또는 넘어 부호가 바뀐 때)에서 선다 */
static int16_t tape_centered(int32_t pos)
{
    int16_t side = (D.tape_step == TAPE_STEP_FIX) ? s_fix_side : D.tape_side;
    return (pos == 0) || ((side != 0) && (((D.guide_pos > 0) ? 1 : -1) != side));
}

/* 라인 찾기 속도 v_잡음: 새 라인이 센서에 보이기 시작하는 각 θ_잡음 = atan((센서 반폭 - 여유) / GD) 안에 설 수 있는 지령 */
static int16_t tape_noise_speed(void)
{
    return tape_decel(guide_offset_to_pulse_f((float)((D.guide_wide ? 32 : 16) - TAPE_NOISE_MARGIN)));
}

/* 라인을 잡은 뒤 남은 각: 위치가 바뀐 순간 두 칸 경계로 잡고, 그 사이는 엔코더로 뺀다(계단 없이). 지금 칸 ±0.5 안으로 묶는다 */

static float tape_left_guide(int32_t turned, int32_t pos)
{
    float lo, hi, l;
    if (!s_tr.have || (pos != s_tr.prev)) {
        s_tr.left = s_tr.have ? guide_offset_to_pulse_f(((float)pos + (float)s_tr.prev) * 0.5f) : guide_offset_to_pulse_f((float)pos);
        s_tr.at = turned;
        s_tr.prev = (int16_t)pos;
        s_tr.have = 1;
    }
    l = s_tr.left - (float)(turned - s_tr.at);
    lo = (pos > 0) ? guide_offset_to_pulse_f((float)pos - 0.5f) : 0.0f;
    hi = guide_offset_to_pulse_f((float)pos + 0.5f);
    return (l < lo) ? lo : ((l > hi) ? hi : l);
}

/* 새 라인이 보이면 위치로 남은 각을 알 수 있다. 중앙 예상을 고친다. 많아야 탐색 범위 끝 */
static void tape_refine(int32_t turned, int32_t pos, float hi)
{
    float end = (float)turned + tape_left_guide(turned, pos);
    D.tape_end_cnt = (end > hi) ? hi : end;
}

/* 지령 0 으로 바로 서고 정착을 기다린다 */
static int16_t tape_stop(void)
{
    D.tape_step = TAPE_STEP_SETTLE;
    D.tape_wait = 0;
    D.tape_lost_cnt = 0;
    D.vin_out = 0;
    D.scv_accel = 0;
    return 0;
}

/* 중앙에서 선 뒤. 정착하면 편차를 보고, 중앙 밖이면 최저 속도로 편차를 줄이는 쪽으로 돌다가 중앙에서 다시 선다.
 * 방향은 새 라인이 다가올 때의 위치 부호(tape_side)와 견준다: 같으면 덜 왔다(같은 방향), 다르면 지나쳤다(반대 방향).
 * 센서 부호 실측과 무관하다. 보정은 tape_turned 에 넣지 않는다(회전 보정비 측정). 오류로 만들지 않고 tape_fix_end 에 사유만 남긴다 */
static int16_t tape_after(int16_t seen, int32_t pos)
{
    if (D.tape_step == TAPE_STEP_FIX) {
        if (!D.guide_all_off)                 { D.tape_lost_cnt = 0; }
        else if (++D.tape_lost_cnt >= TAPE_FIX_LOST_TICKS) { D.tape_fix_end = 3; return tape_stop(); }
        if (seen && tape_centered(pos)) { return tape_stop(); }
        if ((float)D.tape_fix_turned > TAPE_FIX_DEG * tape_deg_pulse()) { D.tape_fix_end = 2; return tape_stop(); }
        {   /* 보정도 같은 등감속. 다시 가속하지 않는다 */
            int16_t v = seen ? tape_decel(tape_left_guide(D.tape_fix_turned, pos)) : stop_min_rpm();
            if ((D.tape_plan_min > 0) && (v > D.tape_plan_min)) { v = D.tape_plan_min; }
            D.tape_plan_min = v;
            return v;
        }
    }
    D.vin_out = 0;
    D.scv_accel = 0;
    D.tape_wait++;
    if ((D.tape_wait < TAPE_SETTLE_TICKS)
        || (((D.rpm[0] != 0) || (D.rpm[1] != 0)) && (D.tape_wait < TAPE_SETTLE_MAX))) {
        return 0;
    }
    if (!seen && (D.tape_fix_end < 0) && (++D.tape_lost_cnt < TAPE_FIX_LOST_TICKS)) { return 0; }
    if (D.tape_fix_cnt == 0) { D.tape_stop_pos = D.guide_pos; }
    D.tape_final_pos = D.guide_pos;
    if (D.tape_fix_end < 0) {
        if (!seen)                               { D.tape_fix_end = 3; }
        else if (pos <= TAPE_CENTER_POS)         { D.tape_fix_end = 0; }
        else if (D.tape_side == 0)               { D.tape_fix_end = 4; }
        else if (D.tape_fix_cnt >= TAPE_FIX_MAX) { D.tape_fix_end = 1; }
        else {
            D.tape_fix_cnt++;
            D.tape_fix_rev = (int16_t)(((D.guide_pos > 0) ? 1 : -1) != D.tape_side);
            D.tape_fix_turned = 0;
            D.tape_lost_cnt = 0;
            D.tape_step = TAPE_STEP_FIX;
            D.vin_out = stop_min_rpm();   /* 바닥 아래 구간을 건너뛴다(회전 시작과 같다) */
            s_tr.have = 0;
            D.tape_plan_min = 0;
            s_fix_side = (D.guide_pos > 0) ? 1 : -1;
            return tape_decel(tape_left_guide(0, abs32(D.guide_pos)));
        }
    }
    tape_end();
    return 0;
}

/* 정렬 회전 한 틱. 가이드는 회전 중 'h' 로만 받는다. 중앙까지는 위치 부호를 보지 않아 실측 전에도 쓴다.
 * 목표 = 휠 간격·회전 보정비로 잡은 펄스 ÷ 슬립비(출발 라인이 보이는 동안 최소제곱으로 계속 고침).
 * 탐색 범위 = 보정 전·후 목표 둘 다 ± tape_max. 라인을 보면 위치로 중앙 예상(tape_end_cnt)을 고치고 거기까지 거리로 감속한다 */
static int16_t tape_adjust(void)
{
    int16_t speed = D.tape_slow ? P.turn_min : stop_turn_vmax();
    int32_t turned = D.tape_turned;
    float   total = (float)D.tape_total_pulse;
    float   lo = ((D.tape_target_cnt < total) ? D.tape_target_cnt : total) - (float)D.tape_max;
    float   hi = ((D.tape_target_cnt > total) ? D.tape_target_cnt : total) + (float)D.tape_max;
    int32_t pos = abs32(D.guide_pos);
    int16_t seen = (int16_t)(!D.guide_all_off && !D.guide_all_on);
    int16_t in_win = (int16_t)((float)turned >= lo);

    switch (D.tape_step) {
    case 0:     /* 출발 라인에서 멀어지는 동안 슬립비를 잰다 */
        s_tr.have = 0;
        s_lf.ok = 0;
        if (!D.guide_all_off) {
            D.tape_lost_cnt = 0;
            if (!D.tape_origin_ok) {
                D.tape_origin = D.guide_pos;
                D.tape_origin_ok = 1;
            }
            if (seen && (pos <= TAPE_SLIP_POS) && ((float)turned > tape_deg_pulse() * TAPE_SLIP_MIN_DEG)) {
                float m = (float)abs32(guide_offset_to_pulse((int16_t)(D.guide_pos - D.tape_origin)));
                float t = (float)turned;
                if (m > 0.0f) {      /* 원점을 지나는 직선 m = 비 × t 에 맞춘다. 많이 돈 표본일수록 무겁다 */
                    D.tape_sum_mt += m * t;
                    D.tape_sum_tt += t * t;
                    D.tape_slip_ratio = D.tape_sum_mt / D.tape_sum_tt;
                    if (D.tape_slip_ratio < TAPE_SLIP_LOW)  { D.tape_slip_ratio = TAPE_SLIP_LOW; }
                    if (D.tape_slip_ratio > TAPE_SLIP_HIGH) { D.tape_slip_ratio = TAPE_SLIP_HIGH; }
                    D.tape_target_cnt = D.tape_end_cnt = total / D.tape_slip_ratio;
                }
            }
        }
        else {
            D.tape_lost_cnt++;
        }
        /* 라인이 끝내 안 사라져도 목표각 앞에서는 찾기로 넘어간다 */
        if ((D.tape_lost_cnt > TAPE_LOST_TICKS) || in_win) {
            D.tape_step = 1;
        }
        break;
    case 1:     /* 탐색 범위에서만 새 라인을 찾는다 */
        if ((float)turned > hi) {
            D.system_err = ERR_GUIDE_SENSOR;
            tape_end();
        }
        else if (seen && in_win) {
            tape_refine(turned, pos, hi);
            if (pos > TAPE_CENTER_POS) { D.tape_side = (D.guide_pos > 0) ? 1 : -1; }
            if (pos <= TAPE_SLOW_POS) { D.tape_step = 2; }
        }
        break;
    case 2:     /* 라인을 잡았다. 중앙까지. 중앙이면 지령 0 으로 바로 선다(각도 우선) */
        if (seen) { tape_refine(turned, pos, hi); }
        if (seen && (pos > TAPE_CENTER_POS)) { D.tape_side = (D.guide_pos > 0) ? 1 : -1; }
        if (seen && tape_centered(pos)) { return tape_stop(); }
        if ((float)turned > hi) { tape_end(); }
        break;
    case TAPE_STEP_SETTLE:
    case TAPE_STEP_FIX:
        return tape_after(seen, pos);
    default:
        break;
    }
    if (D.tape_align) {
        /* 남은 각: 라인 전 엔코더 끝점(회전 보정비·출발 라인 슬립비), 라인 뒤 가이드 경계 + 엔코더 보간(tape_refine) */
        int16_t v;
        if ((D.tape_plan_min < 0) && !s_tr.have) {          /* 라인 찾기: 바닥까지 줄었는데 라인을 못 봤다. v_잡음으로 */
            v = tape_noise_speed();
            return (v < speed) ? v : speed;
        }
        if (D.tape_plan_min < 0) { D.tape_plan_min = 0; }   /* 찾았다. 같은 식으로 감속한다 */
        v = tape_brake(tape_left_filter(turned, D.tape_end_cnt - (float)turned));
        if (v < 0) { return speed; }
        if ((v <= stop_min_rpm()) && !s_tr.have && (D.tape_step <= 1)) {
            D.tape_plan_min = -1;                            /* 대비: 끝점까지 줄었는데 라인이 없다 */
            return stop_min_rpm();
        }
        D.vin_out = v;
        D.scv_accel = 0;
        s_direct = 1;
        return v;
    }
    return speed;
}

int16_t motor_turn_adjust(void)
{
    int16_t aligning = D.tape_align, speed;

    s_direct = 0;
    speed = aligning ? tape_adjust() : stop_turn_vmax();

    if ((D.turn_obs_use == 1)
        && (((P.for_obs == 1) && !D.backward && D.obs_f) || ((P.back_obs == 1) && (D.backward == 1) && D.obs_b))) {
        return stop_alignment_speed(0);
    }
    if (s_direct) { return speed; }          /* 등감속 지령은 S커브를 거치지 않는다 */
    return aligning ? stop_turn_speed(speed) : stop_alignment_speed(speed);
}

/* ---- 10 ms 본체 ---- */

static void run_reset_branch(void)
{
    uint16_t i, k;

    D.vin_out = 0;
    D.scv_accel = 0;
#if AGV_DEV_TESTS
    /* 조향 여유 확보: 주행이 끝나면(서서 주행 깃발이 다 내려감) 상한·조향 봉우리를 지운다. 다음 출발은 지금 전압으로 첫 틱에 다시 잡는다.
     * 일시정지(장애물·PAUSE·교차 대기)는 flag_run 이 남아 여기 오지 않는다. 거른 전압은 서 있을 때도 돈다 */
    motor_hr.cap = 0x7FFF;
    motor_hr.pk = motor_hr.pkh = 0;
#endif
    if (D.system_err || D.estop) {
        if (stop_reason() != STOP_REASON_EMERGENCY) { stop_begin_runtime(STOP_REASON_EMERGENCY); }
        stop_invalidate_paused();
    }
    else if (D.stop_err != ERR_STOP_APPROACH) {
        stop_clear();
    }
    stop_clear_request();
    D.last_input = 0;
    D.flag_ready = D.flag_run = D.flag_jog_on = D.flag_turn = 0;
    D.step = DRIVE_CHANGE_SPEED;
    D.flag_stopping = 0;
    for (i = 0; i < 2; i++) {
        D.tq_cmd[i] = 0;
        D.w_pi_out[i] = 0.0f;
        D.w_err[i] = D.w_err_1[i] = 0;
        D.w_cmd[i] = 0;
        D.rpm[i] = 0;
        D.iref_it[i] = D.iref_fb[i] = 0.0f;
        for (k = 0; k < 5; k++) { s_motor.hist[i][k] = 0; }
    }
    D.add_speed_l = D.add_speed_r = 0;
    D.p_err = D.p_err_1 = 0;
    D.p_pi_out = 0.0f;
    D.speed_cmd = P.low_speed;
    D.drive_start_cnt = 0;
    D.restart_cnt = 100;
    D.risk_stop = 0;
    if (D.stop_err != ERR_STOP_APPROACH) { D.stop_pulses = 0; }
    D.sound_on = 0;
}

void motor_run(void)
{
    if (!D.flag_stopping && (stop_phase() == STOP_PHASE_IDLE)) { D.immediate_stop = 0; }
    motor_feedback_update();
    motor_stall_check();

    if (s_motor.forcing) {      /* 바닥 rpm 시험: 주행·조향·정지 제어를 모두 건너뛴다 */
        uint16_t i;
        int16_t ok = (int16_t)(!D.system_err && !D.estop);
        D.amp_run = ok;
        D.motion = D.amp_dir = D.backward;   /* 폐루프 주행(RUN_DRIVE)이 낼 방향 그대로. 제어 상태로 바꾸지 않는다 */
        D.vin_out = 0;
        for (i = 0; i < 2; i++) {
            D.w_cmd[i] = 0;
            D.tq_cmd[i] = ok ? s_motor.force[i] : 0;
        }
        return;
    }

    s_motor.steer_gate++;
    if (!param_quirk(QUIRK_STEER_20MS) || (s_motor.steer_gate > 1)) {
        int16_t tuning = (D.vin_out > P.low_speed) ? 2 : 1;
        D.offset_kp = (int16_t)((float)D.w_cmd[0] * 0.0001f * (float)param_get(P_STEER_RPM_OFFSET));
        steer_run(tuning);
        s_motor.steer_gate = 0;
    }

    if (!D.system_err && !D.estop && (D.flag_ready || D.flag_run || D.flag_jog_on || D.flag_turn)) {
        D.amp_run = 1;
        D.sound_on = (param_get(P_SOUND) == 1) && (D.vin_out > 0);
        if (!stop_run()) {
            switch (D.control) {
            case RUN_JOG:
                motor_velocity(D.jog_rpm);
                break;
            case RUN_DRIVE:
                D.motion = D.backward;
                D.amp_dir = D.motion;
                motor_drive_step();
                break;
            case RUN_TURN:   /* 지나친 뒤 보정은 반대 방향(CCW 2 ↔ CW 3) */
                D.motion = (D.tape_align && D.tape_fix_rev) ? (int16_t)(D.turn_motion ^ 1) : D.turn_motion;
                D.amp_dir = D.motion;
                motor_velocity(motor_turn_adjust());
                break;
            case RUN_READY:
                break;
            default:
                D.tq_cmd[0] = D.tq_cmd[1] = 0;
                D.w_cmd[0] = D.w_cmd[1] = 0;
                break;
            }
        }
    }
    else {
        run_reset_branch();
    }
}
