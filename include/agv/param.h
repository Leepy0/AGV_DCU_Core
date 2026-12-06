/*
 * param.h - 파라미터 표, 한계, 기본값, 파생값, EEPROM 저장
 *
 * 번호는 EEPROM 주소와 같고 바꾸지 않는다. 주소 0 은 1~45 의 합, 46~49 는 런타임 값이다.
 * 이름 대응: docs/02_네이밍_표준.md 4절
 */
#ifndef AGV_PARAM_H
#define AGV_PARAM_H

#include "agv/types.h"

#ifndef AGV_DEV_TESTS
#define AGV_DEV_TESTS 1      /* tune.h 와 같은 기본값. P_DEV_TEST 가 이것으로 갈린다 */
#endif

enum {
    P_SPEED_HIGH = 1, P_SPEED_LOW, P_SPEED_TURN, P_AUTO_DRIVE_MODE, P_INTERFACE_MODE, P_SOUND,
    P_BUMPER_USE, P_OBS_USE, P_DISPLAY_MODE, P_BAT_OFFSET_DV, P_SPEED_JOG, P_ACC, P_DCC,
    P_AUTO_START_SEC, P_STATION_NO,
    P_BRANCH_MODE,          /* BRM: 미사용. 값이 남아 있어도 무시한다. 번호·EEPROM 자리는 유지.
                               레거시에서는 스테이션 태그의 정지/분기 방식이었다. 그런 사이트를 옮길 때 사이트 코드가 읽는다 */
    P_TURN_FORBACK,
    P_TAG_DIGITS,           /* TAG: 미사용. 값이 남아 있어도 무시한다. 번호·EEPROM 자리는 유지 */
    P_STOP_LEN_CM,          /* SL: 정지 거리 cm. v0.58.0 에서 _MM 이름을 바꿨다(값 단위는 예전부터 cm) */
    P_STEER_KP, P_STEER_KI, P_WHEEL_DIA_MM, P_GEAR_RATIO, P_WHEEL_BASE_MM, P_AGV_ID, P_AGV_TYPE,
    P_LAMP_EXT_USE, P_SPEED_MIN, P_SWITCH_START_NUM, P_TAG_TYPE,
    P_COMM_LINK,            /* 31: 0 지그비, 1 WiFi 브릿지 */
    P_STOP_LEN_FWD_CM, P_ACS_STANDBY, P_BRANCH_OFFSET,   /* FL: 전진 정지 거리 cm(예전 _MM 이름은 아래 #define) */
    P_CROSS_IN_CM,          /* 35: 교차로 대기 정지 위치, 'I' 태그 뒤 cm. 0 = 태그에서 바로 정지. 'O' 태그는 서지 않는다 */
    P_ACS_RETRY_LEGACY,     /* 36: 0 이면 ACS 통신 미사용 */
    P_ACS_RETRY_SEC,
    P_GUIDE_CURVE_DETECT,   /* 38 GSR: 미사용. 값이 남아 있어도 무시한다. 번호·EEPROM 자리는 유지. 위치 소스는 'h' 고정, 예전 'a' 는 QUIRK_SRC_A */
    P_LEGACY_QUIRKS,        /* 39: 비트를 켜면 고치기 전 동작을 재현한다 */
    P_ERR_REPORT_MIN, P_CROSS_RETRY_100MS, P_CROSS_MODE, P_STEER_RPM_OFFSET,
    P_GUIDE_TIMEOUT,        /* 44 */
    P_ACS_VERSION,
    P_PARA_INIT, P_VERSION, P_BAT_DV, P_BAT_PERCENT,
    P_GUIDE_DIST_MM,        /* 50: 회전 중심에서 가이드센서까지 mm. 체크섬 밖 EEPROM 115 에 따로 둔다 */
    P_OPT_FLAGS,            /* 51 OPT: 안 씀(v0.49.0). 값이 남아 있어도 무시한다. 번호·EEPROM 자리·한계는 유지 */
    P_SPEED_FF,             /* 52 FF: 기본 속도 루프는 안 쓴다(피드포워드 고정 motor.h). 개발 이미지 TST 2(예전 루프)만 1000 rpm 당 토크 지령 */
    P_ENC_STALL_TICKS,      /* 53: 엔코더 고착 판정 틱(10 ms). 0 = 끔 */
    /* 54~58: 공차 프로필. 체크섬 밖 EEPROM 77~81(KEEP 빈 칸). 공차 값이 적재 칸 하한보다 작으면(0 포함) 적재 값을 쓴다 */
    P_EMPTY_SPEED,          /* 54 EDS: 공차 최고 속도 m/min (적재 1번) */
    P_EMPTY_TURN,           /* 55 ETN: 공차 회전 속도 (적재 3번) */
    P_EMPTY_ACC,            /* 56 EAC: 공차 가속 (적재 12번) */
    P_EMPTY_DCC,            /* 57 EDC: 공차 감속 (적재 13번) */
    P_LOAD_DETECT,          /* 58 LDS: 적재 감지 사용. 0 = 늘 적재(예전과 같다) */
#if AGV_DEV_TESTS
    P_DEV_TEST,             /* 59 TST: 임시 시험 고르기 0~12, 4~8 빈 번호(param_tst_apply, param.c). 체크섬 밖 EEPROM 85(KEEP 빈 칸, v0.64.0 까지 82). 개발 이미지에만 */
#endif
    /* 60 AD: 시퀀스 액추에이터 지연 0.1초 단위 0~999(99.9초), 기본 0(v0.61.0). 표는 PARAM_TIME( AD, DSEC ) 로 읽는다. 체크섬 밖 EEPROM 84(KEEP 빈 칸).
     * 번호는 두 이미지 모두 60 이다(현장 이미지는 59 가 빈 번호): 앱 생성기가 개발 헤더로 표를 만들어도 번호가 같게 */
    P_ACT_DELAY = 60,
    P_COUNT
};
#define P_SAVED_LAST 45   /* 이 번호까지 EEPROM 에 저장한다 */
/* 예전 이름(v0.57.0 까지). 값 단위는 늘 cm 였다. 사이트 코드가 계속 쓸 수 있다 */
#define P_STOP_LEN_MM     P_STOP_LEN_CM
#define P_STOP_LEN_FWD_MM P_STOP_LEN_FWD_CM

/* P_LEGACY_QUIRKS 비트 (docs/07_주행_조향_성능.md 4절) */
/* b0(1) 안 씀. 정지 완료 때 위험 감속 표시를 내리지 않던 예전 결함 재현은 버렸다(v0.49.0). 값이 남아 있어도 무시한다 */
#define QUIRK_H_POSITION   0x02u   /* b1 'h' 응답이 위치값을 자리표 10 으로 덮는다 */
#define QUIRK_CURVE_NOW    0x04u   /* b2 위험 감속 중 curve_now 를 켠다 */
/* b3(8) 안 씀. 회전을 0 rpm 부터 시작하던 예전 동작은 버렸다(v0.49.0). 값이 남아 있어도 무시한다 */
/* b4~b6: 기본이 된 조향 개선(예전 P_OPT_FLAGS b0·b1·b4)을 하나씩 끈다. 셋 다 켜면 예전 OPT 0 조향 */
#define QUIRK_STEER_20MS    0x10u  /* b4 조향을 20 ms 마다 돌린다 (기본 10 ms, 칼만 dt 0.01, 적분 이득 1/2) */
#define QUIRK_DAMP_SIGN_OLD 0x20u  /* b5 변화율 항을 예전 부호로 더한다 (기본은 감쇠) */
/* b6(64) 안 씀. 조향 이득을 휠 간격에 비례시키지 않던 스위치는 비례 자체를 버려(v0.57.0) 뜻이 없다. 값이 남아 있어도 무시한다 */
#define QUIRK_STEER_STEP     0x100u /* b8 예전 조향을 되살린다: 속도 연동 불감대(안쪽 0, 선형 구간 안에서만 폭을 뺀다), 편차 문턱에서 Kp 가 한 번에 최대가 된다 */
#define QUIRK_SRC_A         0x200u /* b9 위치 소스를 예전 'a' 로 되살린다(기본 'h' 전용). 조향 비트와 별개 */
#define QUIRK_LOW_ACC       0x400u /* b10 저속 구간(llow 아래) 가속 한계를 예전 5 로 둔다(기본 max(5, ACC/2)) */
/* b11(2048): 예전 저속(정지 바닥 350, 멈춤 판단 10틱, SPN 4 미만 6, 회전 끝·회전 감속 DCC/4, 예전 저크·정지 끝 계단)은
 * 버렸다(v0.40.0·v0.46.0). v0.58.0 부터 이 자리를 QUIRK_TAG_WHILE_STOPPING 이 쓴다(아래). 한계 4095 는 그대로(저장값이 한계 위반이 되지 않게) */
#define QUIRK_STEER_LEGACY  (QUIRK_STEER_20MS | QUIRK_DAMP_SIGN_OLD | QUIRK_STEER_STEP)
/* b11(2048) 정지 진행 중 읽은 태그의 단순 정지(AGV_STOP·AGV_AUTOSTART·대기 보고의 정지) 무시를 끄고 예전처럼 모두 실행한다(v0.58.0, tagact.c).
 * LG 는 EEPROM 체크섬 안이라 한계를 올리면 v0.57 이하로 되돌려 구울 때 한계 위반으로 파라미터 전체가 지워진다. 그래서 한계는 4095 그대로 두고
 * 오래전에 버린 b11 을 다시 쓴다. 옛 저장값(2048)이 이 동작을 켜지 않게 첫 부팅에 한 번 b11 을 지운다(PARAM_QUIRK_MIGRATE_ADDR) */
#define QUIRK_TAG_WHILE_STOPPING 0x800u
/* b7(128) 안 씀. 일시정지(장애물·PAUSE) 감속 중 원인이 풀려도 0 까지 서고 다시 출발하던 예전 동작은 버렸다(v0.49.0).
 * 값이 남아 있어도 무시한다 */

/* 주소 50 표시. 31·38·39·44 의 1회 초기화가 끝나면 쓴다 */
#define PARAM_MIGRATE_ADDR 50
/* 주소 83 표시(체크섬 밖, KEEP 빈 칸). LG b11 을 한 번 지웠다는 표시(v0.58.0). 이 표시가 있으면 b11 은 지금 뜻이다 */
#define PARAM_QUIRK_MIGRATE_ADDR 83
#define PARAM_QUIRK_MIGRATE_MARK 0x5B11u
#define PARAM_MIGRATE_MARK 0xA55Au
#define PARAM_GUIDE_DIST_ADDR    115
#define PARAM_GUIDE_DIST_DEFAULT 250
#define PARAM_GUIDE_DIST_LOW     100
#define PARAM_GUIDE_DIST_UP      999
#define PARAM_EMPTY_ADDR0        77    /* 54~58 번 → 77~81 */
#define PARAM_ACT_DELAY_ADDR     84    /* 60 번(AD). KEEP 빈 칸(77~88), 83 은 LG b11 표시 */
/* 59 번(TST, 개발 이미지만). v0.64.0 까지는 82 였다. 82 에는 한계가 0~8 이던 예전 이미지가 쓴 4~8 이 남아 있을 수 있어
 * 새 시험(4~8)이 저절로 걸리지 않게 아무 이미지도 쓴 적 없는 85 로 옮겼다(v0.65.0). 82 는 읽지 않는다 */
#define PARAM_DEV_TEST_ADDR      85

/* P_OPT_FLAGS(51 OPT) 는 안 쓴다(v0.49.0). 살아 있는 비트가 없다. 값이 남아 있어도 무시한다. 번호·EEPROM 116·한계 0~63 은 그대로.
 * b0·b1·b4 는 기본 동작이 되어 비었다(예전 동작은 QUIRK_STEER_LEGACY). b5 도 기본이 되어 비었다(v0.26).
 * b3(8, 칼만 위치를 조향 입력으로)은 v0.46.0, b2(4, 일시정지 재개 때 최대 속도까지 가속)는 v0.49.0 에 버렸다 */

/* 저장 계층. 부팅 경로의 write 는 끝난 뒤 돌아와야 한다.
 * 운전 중에는 저장 큐에 넣는 구현으로 바꿔 끼워도 된다 */
typedef struct {
    uint16_t (*read)(uint16_t addr);
    void     (*write)(uint16_t addr, uint16_t value);
} param_store_t;

/* 파라미터에서 계산한 값. 속도는 모터 rpm */
typedef struct {
    float one_meter_rpm;     /* gOne_Meter_rpm_Scale: (m/min) → rpm */
    float one_rpm_meter;     /* gOne_rpm_Meter_Scale */
    float one_pulse_length;  /* gOne_Pulse_Length: mm/펄스 */
    float one_length_pulse;  /* gOne_Length_Pulse: 펄스/mm */
    int16_t target_speed, low_speed, llow_speed, min_speed, turn_speed, jog_speed;
    int16_t llow_min, turn_min;                     /* gLLow_Minimum_Speed, gTurn_Minimum_Speed */
    float   guide_dist_mm;                          /* P_GUIDE_DIST_MM */
#if AGV_DEV_TESTS
    float   speed_ff;                               /* P_SPEED_FF / 1000: rpm 당 토크. TST 2 예전 속도 루프만 */
#endif
    int16_t stall_ticks;                            /* P_ENC_STALL_TICKS */
    int16_t turn_16, turn_32, turn_90, turn_180;
    int16_t tag_pulse[12];                          /* const_Tag_Num_Pulse */
    int32_t straight_len;                           /* gStraight_Langth */
    int16_t acc, dcc;                               /* gDelta_ACC, gDelta_DCC */
    int16_t stop_len, fwd_stop_len;                 /* gStop_length, gFoward_Stop_length */
    int16_t display_mode, turn_mode, forback_mode;
    int16_t auto_drive_mode, auto_slow_mode, agv_type_mode;
    int16_t for_bumper, back_bumper, for_obs, back_obs;
    int16_t acs_group, acs_standby;
} param_dv_t;

extern param_dv_t param_dv;

/* 부팅: 1회 초기화 → 읽기 3회 시도 → 파생값. 반환 0 정상, 그 외 ERR_PARAM_* */
int16_t  param_boot(const param_store_t *store, int16_t version);
void     param_store_set(const param_store_t *store);       /* 부팅 뒤 저장 계층 교체 */
void     param_limit(uint16_t idx, int16_t *low, int16_t *up);
int16_t  param_get(uint16_t idx);
/* 한계 검사 → 값 저장 → 파생값 갱신 → 저장 계층 쓰기. 반환 0 정상, -1 한계 벗어남 */
int16_t  param_set(uint16_t idx, int16_t value);
int16_t  param_set_ram(uint16_t idx, int16_t value);   /* param_set 과 같고 EEPROM 에 쓰지 않는다. 시험용 */
/* 기본값 적용 후 전부 저장. 키패드 INT 77 */
void     param_default(void);
int16_t  param_default_value(uint16_t idx);   /* param_default·부팅이 넣는 값. 46~49(런타임 값)와 없는 번호는 0 */
/* 기본값의 P_AGV_TYPE. 사이트 값이라 앱이 준다. 0 이 초기값 */
void     param_default_type(int16_t kind);
int16_t  param_quirk(uint16_t bit);
int16_t  param_rpm(int16_t m_per_min);                     /* GetSpeed_Pulse */
int16_t  param_digit(int16_t value, int16_t place);        /* Get_Decimal_Point_Value */
/* 적재·공차 프로필. empty 1 이면 target_speed·turn_speed·acc·dcc(와 low·llow)를 공차 값으로 다시 계산한다.
 * 부팅은 적재(0). 바뀔 때만 부른다 */
void     param_profile(int16_t empty);
int16_t  param_profile_empty(void);
/* 1·3·12·13번의 지금 프로필 값. 공차이고 공차 값이 쓸 만하면 54~57번, 아니면 그 번호 값 */
int16_t  param_active(uint16_t idx);
/* K_P·K_I 를 조향에 쓰는 값. 파라미터 0 = 권장값(54차부터, 실차 53차 TST 1). 0 이 아니면 그 값. 파라미터 칸 자체는 그대로다.
 * 예전 비교(TST 2)만 0 = 37차 자동 이득(steer.c 가 속도·편차로 다시 잡는다) */
#define PARAM_KP_DEFAULT 60
#define PARAM_KI_DEFAULT 5       /* Ki 0.5 */
int16_t  param_gain(uint16_t idx);

#if AGV_DEV_TESTS
/* TST(P_DEV_TEST) 임시 시험. 원래 값(K_P·K_I·FF)은 두고 RAM 에서만 덮는다.
 *  0 기본: 속도 루프 1표본 Kp 0.8 Ki 0.16 FF 0.999 고정(motor.h MOTOR_SPEED_*), 곡선 끝 부호 기준 + 빠른 접근(steer.c STEER_I_FLIP_*),
 *    속도 비례 적분, K_P·K_I 0 = 권장값 60·5(param_gain). 현장 이미지(AGV_DEV_TESTS 0)와 같다.
 *  1 새 조향 + 예전 속도 루프(param_tst_speed_old 1): 6표본 Kp 2.2 Ki 0.2, FF 파라미터. 조향은 0 과 같다.
 *  2 예전(53차 TST 0): 예전 조향(param_tst_steer_old 1: 37차 자동 이득, 예전 끝 감쇠, 속도 비례 없음) + 예전 속도 루프.
 *  3 예전 조향 + 새 속도 루프. 1·3 은 원인 가르기용으로 기존 경로를 고르기만 한다(v0.57.0).
 *  4~8 빈 번호(v0.65.0 긴 차 사행 시험: 차동 오차 되먹임·속도 루프 좌우 차 비례, v0.68.0 에 지웠다).
 *    저장돼 있거나 새로 넣으면 0 으로 바꾼다(부팅 after_load·param_set). 다시 쓰지 않는다.
 *  9 조향 여유 확보(속도 자동 낮춤, motor.h motor_hr) 끔. 비교 시험용. 그 밖은 0 과 같다.
 *  10 회전 기록: 제어는 0 과 같고 조향 기록기가 주행 대신 제자리 회전을 기록한다(steerlog.h STEERLOG_TST_TURN).
 *  11·12 조향 출력 되먹임 앞섬 보상(v0.68.0, 긴 차 직선 사행, steer.c lead): 11 La 0.9 m·Tw 1.5 s, 12 La 0.6 m·Tw 1.5 s.
 *    조향 본체·속도 루프는 0 과 같고 비례항 입력에만 보상을 더한다. 전진 줄 따라가기 편차 6단위 아래에서만.
 * 두 깃발·param_tst 와 D.p_kp·D.p_ki 는 이 함수가 맞춘다: 부팅·TST 저장 때, 주행 시작 때(TST 0 이 아니면. 튜닝 주행은 param_tst 0) */
extern int16_t param_tst_steer_old;
extern int16_t param_tst_speed_old;
extern int16_t param_tst;              /* 지금 건 TST 번호 */
void     param_tst_apply(void);
#else
#define param_tst_steer_old 0    /* 현장 이미지는 기본 동작 고정 */
#define param_tst_speed_old 0
#endif

#endif /* AGV_PARAM_H */
