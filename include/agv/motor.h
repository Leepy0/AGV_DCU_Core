/*
 * motor.h - rpm 피드백, 속도 PI, S커브, 주행 단계. 결과는 agv_drive 에 남고
 * tq_cmd·amp_run·amp_dir·sound_on 을 HAL 이 내보낸다. rpm 은 모터축 값이다.
 */
#ifndef AGV_MOTOR_H
#define AGV_MOTOR_H

#include "agv/types.h"
#include "agv/param.h"      /* AGV_DEV_TESTS 기본값, motor_speed_ff */

#define MOTOR_TORQUE_LIMIT   4000.0f
/* 속도 PI(54차부터 기본, 53차 시험 새1): 되먹임 1표본(D.rpm), 피드포워드 고정(FF 파라미터는 쓰지 않는다). 역계산 이득 1/Kp,
 * 포화 기준은 PI + 피드포워드 합 [0, 4000](v0.48.0. 예전 루프 TST 1·2 는 PI 단독 4000) */
#define MOTOR_SPEED_KP       0.8f
#define MOTOR_SPEED_KI       0.16f
#define MOTOR_SPEED_FF       0.999f
#define MOTOR_SPEED_KP_OLD   2.2f       /* 예전(TST 1·2): 되먹임 D.rpm_avg(6표본), 피드포워드 = FF 파라미터 */
#define MOTOR_SPEED_KI_OLD   0.2f
#define MOTOR_RPM_SPIKE      3500

void    motor_reset(void);
void    motor_encoder_pulse(uint16_t wheel);    /* eCAP ISR */
int16_t motor_idle_ticks(uint16_t wheel);       /* 마지막 펄스 뒤 틱 */
int16_t motor_fresh_pulse(uint16_t wheel);      /* 이번 틱에 펄스가 있었으면 1 */
uint16_t motor_pulse_seq(uint16_t wheel);       /* 누적 펄스. 16비트로 돈다. 차로만 쓴다 */
void    motor_stall_check(void);                /* P_ENC_STALL_TICKS. 한쪽 엔코더 고착이면 202·203 */

void    motor_feedback_update(void);            /* MotorFeedback_Update */
void    motor_speed_pi(int16_t input);          /* Set_Velocity */
void    motor_velocity(int16_t input);          /* velocity */
int16_t motor_scv_speed(int16_t target, int16_t acc, int16_t dcc);    /* DA_SCV_Speed */
void    motor_drive_step(void);                 /* Driving_auto */
int16_t motor_turn_adjust(void);                /* DA_Tape_Turn_Angle_Adj */
void    motor_run(void);                        /* Motor_Run_Process. 오류 판정과 수동 동작은 호출자 몫 */

/* 바닥 rpm 시험. 속도 PI 를 거치지 않고 두 바퀴 DAC 를 고정한다. 오류·E-STOP 이면 0 */
#define MOTOR_DAC_MAX        4095
void    motor_dac_force(int16_t left, int16_t right);
void    motor_dac_release(void);
int16_t motor_dac_forced(void);               /* 1 = 고정 중 */
int16_t motor_raw_rpm(uint16_t wheel);          /* 스파이크 컷 전 rpm. 32767 에서 자른다 */
void    motor_spike_set(int16_t rpm);           /* 측정 rpm 스파이크 컷. 0 = 기본 MOTOR_RPM_SPIKE */
int16_t motor_spike(void);

/* 조향 여유 확보(속도 자동 낮춤). 개발 이미지(AGV_DEV_TESTS)만: 실차 확인 뒤 현장 이미지에 넣는다(현장 이미지는 코드가 없어 v0.66.0 과 같다).
 * 예측: 낼 수 있는 rpm = t1 저장 최고 rpm(EEPROM 111) × 거른 전압 / 저장 전압(119). 전압은 P_BAT_DV 를 매 틱(서 있을 때도) 2.56 s 로 거른다.
 *   부팅이 motor_hr_base 로 넣는다(기준값 검사 칸이 맞을 때만). 저장값이 없거나 범위(500~6000 rpm, 20.0~30.0 V) 밖이면 기능 없음.
 * 상한 = 예측 − 조향 여유, 여유 = max(150, 4단위 × K_P × 250/GD + 조향 바퀴 몫 봉우리). 봉우리는 줄 따라가기 중에만 잡고 3 s 둔 뒤 틱당 1 rpm 줄인다.
 *   하한 max(SPN, 지령/2). 내릴 때는 바로(램프가 S커브·DCC 로 따라간다), 올릴 때는 30 rpm 넘게 높아야 틱당 1 rpm.
 * 기준 속도 = min(D.speed_cmd, 상한): 지령이 상한 이하이면 아무것도 바꾸지 않는다. RUN_DRIVE 주행 단계·위험 감속 재가속과 정지 순항 상한만 쓴다.
 * 튜닝 주행(sys.c 가 매 틱 motor_hr_off)·TST 9 는 끔. 주행이 끝나면(motor_run 정지 분기) 상한과 봉우리를 지운다 */
#if AGV_DEV_TESTS
typedef struct {
    int16_t  top, vbase;     /* 저장 최고 rpm·그때 전압(0.1 V). 0 = 없음(기능 없음) */
    int16_t  avail;          /* 지금 예측 rpm. 0 = 없음 */
    int16_t  cap;            /* 속도 상한 rpm. 0x7FFF = 없음 */
    int32_t  vf;             /* 거른 전압 × 256(0.1 V 단위). 0 = 아직 */
    int16_t  pk, pkh;        /* |조향 바퀴 몫(add_speed_l)| 봉우리 rpm, 남은 잡음 틱 */
} motor_hr_t;
extern motor_hr_t motor_hr;
extern int16_t motor_hr_off;                    /* 1 = 끔(튜닝 주행). sys.c 가 매 틱 쓴다 */
int16_t motor_hr_cmd(void);                     /* 지금 기준 속도 지령. 상한이 안 걸리면 D.speed_cmd */
void    motor_hr_base(int16_t top_rpm, int16_t bat_dv);   /* 저장 최고 rpm·전압. 범위 밖이면 없음으로 둔다 */
#else
#include "agv/drive.h"
#define motor_hr_cmd() (agv_drive.speed_cmd)   /* 현장 이미지: 기능 없음 */
#endif

/* 속도 루프는 기본(위 MOTOR_SPEED_*). 개발 이미지 TST 1·2(param_tst_speed_old)만 예전(PI 되먹임 D.rpm_avg, *_OLD 이득, FF 파라미터).
 * D.rpm_avg 는 어느 쪽이든 6표본 평균이다 */
#if AGV_DEV_TESTS
float   motor_speed_ff(void);                   /* 지금 쓰는 피드포워드 계수(rpm 당 토크). 예전(TST 1·2)만 FF 파라미터 */
#else
#define motor_speed_ff() (MOTOR_SPEED_FF)
#endif

/* DA_SCV_Speed_Core. 상태를 인자로 받는 순수 함수. 저크 min(2.4, 한계/8) rpm/틱²(정지 램프 llow -1 은 2.4), acc·dcc 는 가감속도 상한.
 * flags SCV_JERK_OLD = 예전 저크(한계/8, 위험 감속). b0(예전 DCC 하한 20)·min_speed·stop_floor 는 쓰지 않는다:
 * P_DCC 한계가 20~60 이라 늘 DCC 그대로였고, 바닥 아래 0 으로 한 번에(예전 계단)는 버렸다(v0.40.0) */
#define SCV_JERK_OLD         0x02
int16_t motor_scv_core(int16_t vin, int16_t *vout, int16_t acc, int16_t dcc, int16_t llow,
                       int16_t min_speed, int16_t stop_floor, int16_t flags, int16_t *accel);

#endif /* AGV_MOTOR_H */
