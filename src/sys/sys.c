/* sys.c - 부팅과 10 ms 스케줄러. 순서: docs/01_아키텍처.md 2절 */
#include <string.h>
#include "agv/sys.h"
#include "agv/acs.h"
#include "agv/comm.h"
#include "agv/curvelog.h"
#include "agv/drive.h"
#include "agv/frame.h"
#include "agv/gresp.h"
#include "agv/guide.h"
#include "agv/hal.h"
#include "agv/ident.h"
#include "agv/io.h"
#include "agv/ioport.h"
#include "agv/link.h"
#include "agv/log.h"
#include "agv/mgmt.h"
#include "agv/motor.h"
#include "agv/param.h"
#include "agv/remote.h"
#include "agv/run.h"
#include "agv/seq.h"
#include "agv/site.h"
#include "agv/steerlog.h"
#include "agv/steer.h"
#include "agv/stop.h"
#include "agv/storage.h"
#include "agv/tagact.h"
#include "agv/tune.h"
#include "agv/ui.h"

#define D agv_drive

#define TICKS_PER_10MS   5u
#define ADC_START_TICK   3u     /* 10 ms 작업 한 틱 전에 변환을 시작한다 */
#define POWER_ON_SCANS   50u    /* 전원 안정 500 ms */
#define IO_TEST_KEYS     (KEY_MODE + KEY_UP)   /* 전원을 켤 때 누르면 IO 시험 */
#define TUNE_KEYS        (KEY_MODE + KEY_SET)  /* 전원을 켤 때 누르면 튜닝 모드 */
enum { IO_TEST_NONE = 0, IO_TEST_WAIT, IO_TEST_ON };

static volatile uint16_t s_ticks, s_tick10;
static uint16_t s_phase, s_scans, s_power_on, s_alive, s_overrun, s_io_test;

#define REBOOT_TICKS 20u        /* 'RB' 응답을 내보낼 200 ms. 그 뒤 EEPROM 큐가 비면 워치독 먹이를 끊는다(약 105 ms 뒤 리셋) */
/* .ebss(RAML1) 여유가 적어 RAMM1(cmd 의 mgmt_ram). sys_boot 가 지운다 */
#ifdef __TMS320C2000__
#pragma DATA_SECTION(s_reboot, "mgmt_ram")
#endif
static uint16_t s_reboot;       /* 남은 틱 + 1. 0 = 없음 */

void sys_reboot(void) { if (s_reboot == 0u) { s_reboot = REBOOT_TICKS + 1u; } }
int  sys_reboot_pending(void) { return s_reboot != 0u; }

#ifdef AGV_HOST_BUILD
void (*sys_host_mid)(void);
#endif

uint16_t sys_overrun(void)  { return s_overrun; }
uint16_t sys_ticks(void)    { return s_ticks; }
int      sys_power_on(void) { return s_power_on != 0u; }

void sys_tick_2ms(void)
{
    s_ticks++;
    ui_isr(io_isr_read());
    if (s_phase == ADC_START_TICK) { hal_adc_start(); }
    if (++s_phase >= TICKS_PER_10MS) {
        s_phase = 0;
        s_tick10++;
    }
}

void sys_encoder(uint16_t wheel, uint32_t period) { run_encoder(wheel, period); }
void sys_scia_rx(uint16_t byte)                   { comm_rx_byte(byte); }

void sys_boot(void)
{
    int16_t err;

    /* RAM 은 codestart 가 지운다. 앰프 출력과 직결된 구조체는 여기서 한 번 더 지운다 */
    memset((void *)&agv_drive, 0, sizeof(agv_drive));
    s_ticks = s_tick10 = 0;
    s_phase = s_scans = s_power_on = s_alive = s_overrun = s_io_test = 0;
    s_reboot = 0;
    hal_sys_init();
    motor_reset();
    stop_reset();
    steer_reset();
    frame_reset();
    acs_reset();
    comm_reset();
    io_reset();
    ui_reset();
    storage_reset();
    guide_poll_reset();
    tune_reset();
    remote_reset();
    ident_keep_boot();             /* 시험 결과는 codestart 가 지우지 않는다. 전원 투입이면 여기서 지운다 */
    site_register();

    err = param_boot(&storage_blocking, SYS_VERSION);
    param_store_set(&storage_queued);
    storage_load();
    acs_out_boot(&storage_queued);
    tune_load();
#if AGV_DEV_TESTS
    motor_hr_base(tune_base_valid() ? tune_base(TUNE_BASE_TOP) : 0, tune_base(TUNE_BASE_BAT));   /* t1 저장 최고 rpm·전압(조향 여유 확보) */
#endif
    curvelog_reset();              /* 곡선 기록기는 전원 투입마다 비운다 */
#if AGV_DEV_TESTS
    steerlog_reset();
#endif
    seq_pick_profile();
    run_reset();
    run_boot_restore();
    D.system_err = 0;
    D.stop_err = err;
    link_select();
    link_guide_init();
    hal_start();
}

/* 10 ms 작업 순서는 고정이다 */
static void scan_10ms(void)
{
    D.action_err = 0;              /* 상태형 오류는 매 틱 다시 계산한다 */
    io_latch();
    if (s_io_test == IO_TEST_ON) {   /* 주행과 ACS 는 멈춘다. 끝내려면 전원을 다시 켠다 */
        ui_iotest_run();
        return;
    }
    comm_poll();
    if (s_power_on) {
        guide_poll();
        run_coordinate();
        remote_tick();             /* 원격 조종: 이 틱의 STOP·비상정지·장애물을 본 뒤, motor_run 앞 */
        if (tune_active()) { tune_run(); }
#if AGV_DEV_TESTS
        motor_hr_off = (int16_t)tune_active();   /* 튜닝 주행(t1 최고 rpm 등)은 속도를 스스로 정한다: 조향 여유 확보 끔 */
#endif
        motor_run();
#ifdef AGV_HOST_BUILD
        if (sys_host_mid != 0) { sys_host_mid(); }   /* 시험: 이 틱 안(정지 요청 판단 사이)에 든 엔코더 ISR */
#endif
        run_seq();
        tagact_tick();             /* 센서 정지(AGV_STOP( …, FROM_SENSOR )). site_manual 의 사이트 센서 정지와 같은 자리 */
        site_manual();
        run_after_motor();
        curvelog_tick();
#if AGV_DEV_TESTS
        steerlog_tick();           /* 조향 기록기. 주행 상태를 읽기만 한다 */
#endif
        ui_run();
    }
    else if (s_io_test == IO_TEST_WAIT) {
        ui_iotest_wait();
        if (ui_key() == 0u) {
            s_io_test = IO_TEST_ON;
            ui_iotest_enter();
        }
    }
    else if (++s_scans >= POWER_ON_SCANS) {
        io_probe_ext_board();
        if (ui_key() == IO_TEST_KEYS) { s_io_test = IO_TEST_WAIT; }
        else {
            if (ui_key() == TUNE_KEYS) { tune_arm(); }
            s_power_on = 1;
        }
    }
    mgmt_poll();                   /* 'M' 응답: 이번 틱 계산이 끝난 뒤라 'ST' 가 action_err 등 지금 값을 본다 */
    acs_schedule();
    io_write();
}

void sys_scan(void)
{
    if (s_tick10 != 0u) {
        uint16_t irq, late;

        scan_10ms();
        irq = hal_irq_save();
        late = s_tick10;
        s_tick10 = 0;
        hal_irq_restore(irq);
        if (late >= 2u) {
            s_overrun++;
            log_event(LOG_OVERRUN, (int16_t)late, 0);
        }
        s_alive = 1;
    }
    storage_poll();
#if AGV_DEV_TESTS
    gresp_poll();                  /* 응답 시험은 틱보다 잘게 돈다 */
#endif
    /* 타이머가 죽으면 차지 않아 리셋된다. 'RB' 도 먹이를 끊어 리셋한다 */
    if (s_alive) {
        s_alive = 0;
        if (s_reboot > 1u) { s_reboot--; }
        if ((s_reboot != 1u) || (storage_pending() != 0u)) { hal_wdog_kick(); }
    }
}

#ifndef AGV_HOST_BUILD
void main(void)
{
    sys_boot();
    for (;;) { sys_scan(); }
}
#endif
