/* frame.c - STX/ETX 코덱, 체크섬, 20·12바이트 파서, 자리별 검사, AGV ID 필터, 'J' CRC-8, 'M' 가변 프레임 */
#include "agv/frame.h"
#include "agv/param.h"

/* ETX 를 종료로 인정하는 최소 cnt. 그 이하의 0x03 은 데이터다 (원본 동작) */
#define FRAME_ETX_MIN_CNT 5

/* 'M' 적재 상태 */
#define MODE_ACS    0u
#define MODE_M      1u
#define MODE_M_DROP 2u      /* 앞 'M' 처리 전: ETX 까지 버림 */

static frame_t      s_rx;
static uint16_t     s_cnt;
static frame_stat_t s_stat;
static uint16_t     s_msgid = '1';
static uint16_t     s_mode;
static uint16_t     s_mb[FRAME_LEN_MGMT_MAX];
static volatile uint16_t s_mlen;   /* 0 = 빔, 아니면 처리 대기 'M' 길이. ISR 이 설정, 주 루프가 0 으로 */

static int16_t is_digit(uint16_t c)  { return (c >= '0') && (c <= '9'); }
static int16_t is_hex_upper(uint16_t c) { return is_digit(c) || ((c >= 'A') && (c <= 'F')); }
static uint16_t hex_val(uint16_t c)  { return is_digit(c) ? (uint16_t)(c - '0') : (uint16_t)(c - 'A' + 10); }
static uint16_t hex_char(uint16_t v) { v &= 0x0F; return (uint16_t)((v < 10) ? ('0' + v) : ('A' + v - 10)); }
/* p[0..n-1] 16진 대문자 값, 아니면 -1 (n ≤ 4) */
static int32_t hex_read(const uint16_t *p, uint16_t n)
{
    uint16_t i;
    int32_t v = 0;
    for (i = 0; i < n; i++) {
        if (!is_hex_upper(p[i])) { return -1; }
        v = (v << 4) | (int32_t)hex_val(p[i]);
    }
    return v;
}
static void hex_put(uint16_t *p, uint16_t v, uint16_t n)
{
    while (n > 0u) {
        n--;
        p[n] = hex_char(v);
        v >>= 4;
    }
}
static int16_t digits(const uint16_t *b, uint16_t from, uint16_t to)
{
    uint16_t i;
    for (i = from; i <= to; i++) {
        if (!is_digit(b[i])) { return 0; }
    }
    return 1;
}

void frame_reset(void)
{
    uint16_t i;
    uint16_t *p = (uint16_t *)&s_stat;
    s_cnt = 0;
    s_msgid = '1';
    s_mode = MODE_ACS;
    s_mlen = 0;
    for (i = 0; i < sizeof(s_stat) / sizeof(uint16_t); i++) { p[i] = 0; }
}

const frame_t *frame_rx(void)            { return &s_rx; }
const frame_stat_t *frame_stat(void)     { return &s_stat; }

uint16_t frame_checksum(const uint16_t *p, uint16_t n)
{
    uint16_t i, sum = 0;
    for (i = 0; i < n; i++) { sum = (uint16_t)(sum + p[i]); }
    sum &= 0x0F;
    return (uint16_t)((sum < 10) ? ('0' + sum) : ('A' + sum - 10));
}

uint16_t frame_msgid_next(void)
{
    uint16_t id = s_msgid;
    if (s_msgid == '9')      { s_msgid = 'A'; }
    else if (s_msgid == 'F') { s_msgid = '1'; }
    else                     { s_msgid++; }
    return id;
}

uint16_t frame_crc8(const uint16_t *p, uint16_t n)
{
    uint16_t i, k, crc = 0;
    for (i = 0; i < n; i++) {
        crc ^= p[i] & 0xFFu;
        for (k = 0; k < 8u; k++) { crc = (crc & 0x80u) ? (uint16_t)(((crc << 1) ^ 0x07u) & 0xFFu) : (uint16_t)((crc << 1) & 0xFFu); }
    }
    return crc;
}

uint16_t frame_crc16(const uint16_t *p, uint16_t n)
{
    uint16_t i, k, crc = 0xFFFFu;
    for (i = 0; i < n; i++) {
        crc ^= (uint16_t)((p[i] & 0xFFu) << 8);
        for (k = 0; k < 8u; k++) { crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1); }
    }
    return crc;
}

/* 프레임의 AGV ID 자리가 내 ID 인가 */
static int16_t agv_id_matches(const uint16_t *b)
{
    return is_digit(b[4]) && is_digit(b[5])
        && (((b[4] - '0') * 10 + (b[5] - '0')) == param_get(P_AGV_ID));
}

/* 체크섬 불량이어도 재시도 보상 후보로 쓸 수 있는 'T' 프레임 형태 */
static int16_t is_tag_shape(const uint16_t *b)
{
    return (s_cnt == FRAME_LEN_LONG - 1) && (b[1] == 'E') && (b[6] == 'T') && (b[10] == '0')
        && agv_id_matches(b);
}

static int16_t all_zero(const uint16_t *b, uint16_t from, uint16_t to)
{
    uint16_t i;
    for (i = from; i <= to; i++) {
        if (b[i] != '0') { return 0; }
    }
    return 1;
}

static int16_t wheel_ok(const uint16_t *b)    /* 부호 1 + 크기 3, 0~100 */
{
    return ((b[0] == '+') || (b[0] == '-')) && digits(b, 1, 3)
        && (((b[1] - '0') * 100 + (b[2] - '0') * 10 + (b[3] - '0')) <= 100);
}

/* 'J' 요청 자리. 부명령별 빈자리, 플래그 b2·b3 = 0 */
static int16_t j_fields_ok(const uint16_t *b)
{
    switch (b[6]) {
    case 'I': case 'E': case 'X':
        return all_zero(b, 7, 15);
    case 'S':
        return (b[7] == '+') && all_zero(b, 8, 10) && (b[11] == '+') && all_zero(b, 12, 14)
            && (b[15] >= '0') && (b[15] <= '3');
    case 'D':
        return wheel_ok(&b[7]) && wheel_ok(&b[11]) && (b[15] >= '0') && (b[15] <= '3');
    default:
        return 0;
    }
}

/* 종류별 숫자 자리. 체크섬이 4비트뿐이라 내용까지 본다 */
static int16_t fields_ok(const uint16_t *b)
{
    switch (b[1]) {
    case 'J':
        return j_fields_ok(b);
    case 'E':
        if (b[10] != '0') { return 0; }
        /* 'T' 번호는 [2][8][9] 이고 [7] 은 번호 자리가 아니다 */
        if (b[6] == 'T') { return is_digit(b[2]) && digits(b, 8, 9); }
        return digits(b, 7, 9);
    case 'W':
        if (b[6] == 'C') { return is_digit(b[9]) && digits(b, 10, 12); }
        return 1;
    case 'A':
        return (b[7] >= 'A') && (b[7] <= 'Z');
    case 'N':
        return digits(b, 6, 14);
    case 'C':
        if (b[6] == 'C') { return is_digit(b[9]); }
        if (b[6] == 'S') { return digits(b, 7, 9); }
        return 0;
    default:     /* 'D' 는 상위에서 무시한다 */
        return 1;
    }
}

static frame_ev_t judge(void)
{
    const uint16_t *b = s_rx.b;
    uint16_t type = b[1];

    if ((s_cnt != FRAME_LEN_LONG - 1) && (s_cnt != FRAME_LEN_SHORT - 1)) {
        s_stat.len_err++;
        return FRAME_EV_NONE;
    }
    s_rx.len = (uint16_t)(s_cnt + 1);
    if (frame_checksum(&b[1], (uint16_t)(s_cnt - 2)) != b[s_cnt - 1]) {
        s_stat.bcc_err++;
        return is_tag_shape(b) ? FRAME_EV_RFID_BAD : FRAME_EV_NONE;
    }
    if ((s_cnt == FRAME_LEN_LONG - 1)
            ? ((type != 'E') && (type != 'W') && (type != 'A') && (type != 'N') && (type != 'D') && (type != 'J'))
            : (type != 'C')) {
        s_stat.type_err++;
        return FRAME_EV_NONE;
    }
    /* [2] 는 PAN 이지만 'T' 는 번호의 백의 자리, 'S' 는 부명령이라 '0' 도 정상이다 */
    if (!is_hex_upper(b[2])) { s_stat.pan_err++;   return FRAME_EV_NONE; }
    /* 구 ACS 호환: 수신 '0' 허용. 리더 보드는 'E' 의 MsgID 자리에 'Z' 를 보낸다(실차 확인) */
    if ((type != 'E') && !is_hex_upper(b[3])) { s_stat.msgid_err++; return FRAME_EV_NONE; }
    if (!agv_id_matches(b))  { s_stat.id_mismatch++; return FRAME_EV_NONE; }
    if (!fields_ok(b))       { s_stat.field_err++; return FRAME_EV_NONE; }
    /* 'J': BCC 4비트가 놓친 변조는 CRC-8 로 거름 */
    if ((type == 'J') && (hex_read(&b[16], 2) != (int32_t)frame_crc8(&b[1], 15))) {
        s_stat.crc_err++;
        return FRAME_EV_NONE;
    }
    s_stat.ok++;
    return FRAME_EV_OK;
}

/* 'M' 본문 바이트 (ISR). 판정은 frame_mgmt() (주 루프): ISR 에서 CRC16 안 돌림 */
static frame_ev_t feed_mgmt(uint16_t byte)
{
    uint16_t mode = s_mode;

    if (byte == FRAME_ETX) {                  /* 본문 0x03 없음: 자리 무관 종료 */
        s_stat.closed++;
        s_mode = MODE_ACS;
        if (mode != MODE_M) { s_cnt = 0; return FRAME_EV_NONE; }
        if (s_cnt + 1u < FRAME_LEN_MGMT_MIN) { s_stat.len_err++; s_cnt = 0; return FRAME_EV_NONE; }
        s_mb[s_cnt] = byte;
        s_mlen = (uint16_t)(s_cnt + 1u);
        s_cnt = 0;
        return FRAME_EV_MGMT;
    }
    if ((byte < 0x20u) || (byte > 0x7Eu)) {   /* 인쇄 문자 밖: 프레임 버림 */
        s_stat.field_err++;
        s_mode = MODE_ACS;
        s_cnt = 0;
        return FRAME_EV_NONE;
    }
    if (s_cnt >= FRAME_LEN_MGMT_MAX - 1u) {   /* ETX 자리 하나는 남긴다 */
        s_stat.len_err++;
        s_mode = MODE_ACS;
        s_cnt = 0;
        return FRAME_EV_NONE;
    }
    if (mode == MODE_M) { s_mb[s_cnt] = byte; }
    s_cnt++;
    return FRAME_EV_NONE;
}

frame_ev_t frame_feed(uint16_t byte)
{
    frame_ev_t ev;

    byte &= 0xFF;
    if (byte == FRAME_STX) {
        if (s_cnt > 0) { s_stat.aborted++; }
        s_cnt = 0;
        s_mode = MODE_ACS;
        s_rx.b[s_cnt++] = byte;
        return FRAME_EV_NONE;
    }
    if (s_mode != MODE_ACS) { return feed_mgmt(byte); }
    if ((s_cnt == 1u) && (byte == 'M')) {
        if (s_mlen != 0u) {
            s_stat.m_busy++;
            s_mode = MODE_M_DROP;
        }
        else {
            s_mode = MODE_M;
            s_mb[0] = FRAME_STX;
            s_mb[1] = byte;
        }
        s_cnt = 2;
        return FRAME_EV_NONE;
    }
    if ((byte == FRAME_ETX) && (s_cnt > FRAME_ETX_MIN_CNT)) {
        s_stat.closed++;
        ev = judge();
        s_cnt = 0;
        return ev;
    }
    if (s_cnt == 0) { return FRAME_EV_NONE; }     /* STX 전 잡음 */
    if (s_cnt >= FRAME_LEN_LONG) {
        s_stat.len_err++;
        s_cnt = 0;
        return FRAME_EV_NONE;
    }
    s_rx.b[s_cnt++] = byte;
    return FRAME_EV_NONE;
}

/* 호기 와일드카드: 'ID' 명령만. 다른 명령은 호기 엄격 일치 */
static int16_t mgmt_any_id(const uint16_t *b)
{
    return (b[4] == FRAME_MGMT_ANY_ID) && (b[5] == FRAME_MGMT_ANY_ID) && (b[6] == 'I') && (b[7] == 'D');
}

/* 대기 'M' 의 길이·BCC·MsgID·ID·LEN·16진·CRC16 검사 (주 루프) */
static int16_t mgmt_ok(const uint16_t *b, uint16_t n)
{
    uint16_t i, nbytes = (uint16_t)((n - FRAME_LEN_MGMT_MIN) / 2u);

    if ((n < FRAME_LEN_MGMT_MIN) || (n > FRAME_LEN_MGMT_MAX) || (((n - FRAME_LEN_MGMT_MIN) & 1u) != 0u)) { return 0; }
    if ((b[n - 3u] != ' ') || (frame_checksum(&b[1], (uint16_t)(n - 3u)) != b[n - 2u])) { return 0; }
    /* [2] PAN: 값 무시 */
    if (!is_hex_upper(b[3]) || !(agv_id_matches(b) || mgmt_any_id(b))) { return 0; }
    if (hex_read(&b[8], 2) != (int32_t)nbytes) { return 0; }
    for (i = 10; i < 10u + 2u * nbytes; i++) {
        if (!is_hex_upper(b[i])) { return 0; }
    }
    return hex_read(&b[n - 7u], 4) == (int32_t)frame_crc16(&b[1], (uint16_t)(n - 8u));
}

const uint16_t *frame_mgmt(uint16_t *len)
{
    uint16_t n = s_mlen;

    if (n == 0u) { return 0; }
    if (!mgmt_ok(s_mb, n)) {
        s_stat.m_err++;
        s_mlen = 0;
        return 0;
    }
    s_stat.m_ok++;
    *len = n;
    return s_mb;
}

void frame_mgmt_release(void) { s_mlen = 0; }

static void put_id(uint16_t *buf)
{
    int16_t id = param_get(P_AGV_ID);
    buf[0] = FRAME_STX;
    buf[4] = (uint16_t)('0' + param_digit(id, 10));
    buf[5] = (uint16_t)('0' + param_digit(id, 1));
}

static void put_id_and_close(uint16_t *buf)
{
    put_id(buf);
    buf[18] = frame_checksum(&buf[1], 17);
    buf[19] = FRAME_ETX;
}

void frame_build(uint16_t *buf, uint16_t type, uint16_t pan, uint16_t msgid,
                 uint16_t info, int16_t num, int16_t bat)
{
    uint16_t i;
    buf[1] = type;
    buf[2] = pan;
    buf[3] = msgid;
    buf[6] = info;
    buf[7]  = (uint16_t)('0' + param_digit(num, 100));
    buf[8]  = (uint16_t)('0' + param_digit(num, 10));
    buf[9]  = (uint16_t)('0' + param_digit(num, 1));
    buf[10] = (uint16_t)('0' + param_digit(bat, 100));
    buf[11] = (uint16_t)('0' + param_digit(bat, 10));
    buf[12] = (uint16_t)('0' + param_digit(bat, 1));
    for (i = 13; i <= 17; i++) { buf[i] = '0'; }
    /* put_id_and_close 가 ID 를 먼저 넣고 BCC 를 계산한다 */
    put_id_and_close(buf);
}

void frame_build_ack(uint16_t *buf, uint16_t pan, uint16_t msgid, uint16_t c6, uint16_t c7, uint16_t c9)
{
    uint16_t i;
    buf[1] = 'A';
    buf[2] = pan;
    buf[3] = msgid;
    buf[6] = c6;
    buf[7] = c7;
    buf[8] = 'A';
    buf[9] = c9;
    for (i = 10; i <= 17; i++) { buf[i] = '0'; }
    put_id_and_close(buf);
}

static void dec_put(uint16_t *p, int16_t v, int16_t hi, uint16_t n)
{
    if (v < 0)  { v = 0; }
    if (v > hi) { v = hi; }
    while (n > 0u) {
        n--;
        p[n] = (uint16_t)('0' + (v % 10));
        v = (int16_t)(v / 10);
    }
}

void frame_build_j(uint16_t *buf, uint16_t msgid, uint16_t state, uint16_t reason, int16_t speed10,
                   uint16_t s, uint16_t e, int16_t pos)
{
    buf[1] = 'J';
    buf[2] = '0';
    buf[3] = msgid;
    buf[6] = state;
    buf[7] = (uint16_t)('0' + ((reason > 9u) ? 9u : reason));
    dec_put(&buf[8], speed10, 999, 3);
    dec_put(&buf[11], (int16_t)((s > 99u) ? 99u : s), 99, 2);
    dec_put(&buf[13], (int16_t)((e > 99u) ? 99u : e), 99, 2);
    buf[15] = (pos < 0) ? '-' : '+';
    if (pos < -99) { pos = -99; }             /* 부호 반전 넘침 방지 */
    dec_put(&buf[16], (pos < 0) ? (int16_t)-pos : pos, 99, 2);
    put_id_and_close(buf);
}

uint16_t frame_build_m(uint16_t *buf, uint16_t msgid, uint16_t c0, uint16_t c1,
                       const uint16_t *payload, uint16_t nbytes)
{
    uint16_t i, n;

    if (nbytes > FRAME_MGMT_PAYLOAD_MAX) { return 0; }
    buf[1] = 'M';
    buf[2] = '0';
    buf[3] = msgid;
    put_id(buf);
    buf[6] = c0;
    buf[7] = c1;
    hex_put(&buf[8], nbytes, 2);
    for (i = 0; i < nbytes; i++) { hex_put(&buf[10u + 2u * i], payload[i] & 0xFFu, 2); }
    n = (uint16_t)(10u + 2u * nbytes);
    hex_put(&buf[n], frame_crc16(&buf[1], (uint16_t)(n - 1u)), 4);
    n += 4u;
    buf[n] = ' ';
    n++;
    buf[n] = frame_checksum(&buf[1], (uint16_t)(n - 1u));
    n++;
    buf[n] = FRAME_ETX;
    return (uint16_t)(n + 1u);
}
