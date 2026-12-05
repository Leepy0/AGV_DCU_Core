/* test_frame.c - 코덱·파서 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "agv/frame.h"
#include "fakes.h"

/* 본문 17자 또는 9자에 STX·BCC·ETX 를 붙인다 */
static int make(uint16_t *out, const char *body, int bcc_delta)
{
    int n = (int)strlen(body);
    out[0] = FRAME_STX;
    for (int i = 0; i < n; i++) { out[i + 1] = (uint16_t)body[i]; }
    out[n + 1] = (uint16_t)(frame_checksum(&out[1], (uint16_t)n) + bcc_delta);
    out[n + 2] = FRAME_ETX;
    return n + 3;
}

static frame_ev_t feed(const uint16_t *b, int n)
{
    frame_ev_t ev = FRAME_EV_NONE;
    for (int i = 0; i < n; i++) { ev = frame_feed(b[i]); }
    return ev;
}

static frame_ev_t send(const char *body, int bcc_delta)
{
    uint16_t f[40];
    int n = make(f, body, bcc_delta);
    return feed(f, n);
}

#define T_OK "E3107T01200000000"     /* [10]='0' 인 태그 프레임 */

/* ---- 정본 검사 벡터 (tests/vectors/aft_frames.txt, 앱·브리지와 같은 파일) ---- */

typedef struct { char name[32]; uint16_t b[96]; int n; char want[8]; } vec_t;
static vec_t s_vec[32];
static int   s_nvec;

static void load_vectors(void)
{
    char line[512];
    FILE *f = fopen("tests/vectors/aft_frames.txt", "r");
    assert(f != NULL);
    while (fgets(line, sizeof line, f)) {
        char *p, *tab, *hash;
        unsigned x;
        int k;
        vec_t *v;
        if ((line[0] == '#') || (line[0] == '\r') || (line[0] == '\n')) { continue; }
        assert(s_nvec < 32);
        v = &s_vec[s_nvec++];
        tab = strchr(line, '\t');
        assert(tab != NULL);
        *tab = 0;
        strcpy(v->name, line);
        p = tab + 1;
        hash = strchr(p, '#');
        if (hash) { *hash = 0; assert(sscanf(hash + 1, "%7s", v->want) == 1); }
        while (sscanf(p, "%x%n", &x, &k) == 1) { assert(v->n < 96); v->b[v->n++] = (uint16_t)x; p += k; }
    }
    fclose(f);
}

static const vec_t *vec(const char *name)
{
    for (int i = 0; i < s_nvec; i++) { if (strcmp(s_vec[i].name, name) == 0) { return &s_vec[i]; } }
    assert(!"vector");
    return NULL;
}

static int starts(const char *s, const char *pre) { return strncmp(s, pre, strlen(pre)) == 0; }
static int same(const uint16_t *a, const uint16_t *b, int n) { return memcmp(a, b, (size_t)n * sizeof(uint16_t)) == 0; }
static int dec(const uint16_t *p, int n) { int v = 0; while (n-- > 0) { v = v * 10 + (*p++ - '0'); } return v; }
static int hexv(const uint16_t *p, int n) { char t[8] = {0}; for (int i = 0; i < n; i++) { t[i] = (char)p[i]; } return (int)strtol(t, NULL, 16); }
static uint16_t hexc(int v) { return (uint16_t)"0123456789ABCDEF"[v & 15]; }

/* 'J' 요청: 본문 15자('J'~플래그) + CRC-8 + BCC */
static void jreq(uint16_t *f, const char *body)
{
    uint16_t c;
    f[0] = FRAME_STX;
    for (int i = 0; i < 15; i++) { f[1 + i] = (uint16_t)body[i]; }
    c = frame_crc8(&f[1], 15);
    f[16] = hexc(c >> 4);
    f[17] = hexc(c);
    f[18] = frame_checksum(&f[1], 17);
    f[19] = FRAME_ETX;
}

static void fix_bcc(uint16_t *f, int n) { f[n - 2] = frame_checksum(&f[1], (uint16_t)(n - 3)); }

/* 'M': CRC16·BCC 다시 계산 (본문 변조 뒤 BCC·CRC 둘 다 통과시키는 용도) */
static void fix_m(uint16_t *f, int n)
{
    uint16_t c = frame_crc16(&f[1], (uint16_t)(n - 8));
    for (int i = 0; i < 4; i++) { f[n - 4 - i] = hexc(c >> (4 * i)); }
    fix_bcc(f, n);
}

static void test_vectors(void)
{
    uint16_t t[96], pl[32];
    int nj = 0, nr = 0, nm = 0;
    const vec_t *v;
    uint16_t len;
    const uint16_t *m;

    load_vectors();
    /* 검사값 */
    v = vec("CRC8_123456789");
    assert(frame_crc8(v->b, (uint16_t)v->n) == (uint16_t)strtol(v->want, NULL, 16));
    v = vec("CRC16_123456789");
    assert(frame_crc16(v->b, (uint16_t)v->n) == (uint16_t)strtol(v->want, NULL, 16));
    v = vec("BCC_H");
    assert(frame_checksum(v->b, (uint16_t)v->n) == (uint16_t)v->want[0]);
    v = vec("BCC_12345678");
    assert(frame_checksum(v->b, (uint16_t)v->n) == (uint16_t)v->want[0]);

    for (int i = 0; i < s_nvec; i++) {
        v = &s_vec[i];
        if (starts(v->name, "J_REQ_")) {           /* 수신: 통과, 바이트 그대로 */
            assert(v->n == 20);
            assert(feed(v->b, v->n) == FRAME_EV_OK);
            assert(frame_rx()->len == 20 && same(frame_rx()->b, v->b, 19));   /* ETX 는 버퍼에 안 넣음 */
            nj++;
        }
        else if (starts(v->name, "J_RSP_")) {      /* 빌더: 같은 바이트 */
            const uint16_t *b = v->b;
            assert(v->n == 20);
            frame_build_j(t, b[3], b[6], (uint16_t)(b[7] - '0'), (int16_t)dec(&b[8], 3),
                          (uint16_t)dec(&b[11], 2), (uint16_t)dec(&b[13], 2),
                          (int16_t)((b[15] == '-') ? -dec(&b[16], 2) : dec(&b[16], 2)));
            assert(same(t, b, 20));
            nr++;
        }
        else if (starts(v->name, "M_")) {          /* 수신 + 빌더 */
            const uint16_t *b = v->b;
            int nb = hexv(&b[8], 2);
            assert(feed(b, v->n) == FRAME_EV_MGMT);
            m = frame_mgmt(&len);
            assert(m != NULL && len == v->n && same(m, b, v->n));
            frame_mgmt_release();
            for (int k = 0; k < nb; k++) { pl[k] = (uint16_t)hexv(&b[10 + 2 * k], 2); }
            assert(frame_build_m(t, b[3], b[6], b[7], pl, (uint16_t)nb) == v->n);
            assert(same(t, b, v->n));
            nm++;
        }
    }
    assert(nj == 6 && nr == 4 && nm == 4);
    /* 시험 도우미 자체 확인 */
    jreq(t, "J0107E000000000");
    assert(same(t, vec("J_REQ_ENTER")->b, 20));
}

/* 'J' 음성: BCC 는 맞추고 자리·CRC-8 로 걸러지는지 */
static void test_j_reject(void)
{
    uint16_t f[20];
    frame_stat_t before = *frame_stat();

    memcpy(f, vec("J_REQ_DRIVE_50_50")->b, sizeof f);
    f[9] = '6';                       /* 크기 050 -> 060, CRC 그대로 */
    fix_bcc(f, 20);
    assert(feed(f, 20) == FRAME_EV_NONE);
    memcpy(f, vec("J_REQ_DRIVE_50_50")->b, sizeof f);
    f[17] = (f[17] == 'E') ? 'F' : 'E';   /* CRC 한 글자 */
    fix_bcc(f, 20);
    assert(feed(f, 20) == FRAME_EV_NONE);
    memcpy(f, vec("J_REQ_DRIVE_50_50")->b, sizeof f);
    f[16] = 'c';                      /* 소문자 16진 */
    fix_bcc(f, 20);
    assert(feed(f, 20) == FRAME_EV_NONE);
    assert(frame_stat()->crc_err == before.crc_err + 3);
    assert(frame_stat()->ok == before.ok);

    before = *frame_stat();
    jreq(f, "J0207D+101+0500"); assert(feed(f, 20) == FRAME_EV_NONE);   /* 크기 101 */
    jreq(f, "J0207D+050+1010"); assert(feed(f, 20) == FRAME_EV_NONE);
    jreq(f, "J0207D*050+0500"); assert(feed(f, 20) == FRAME_EV_NONE);   /* 부호 */
    jreq(f, "J0207D+050 0500"); assert(feed(f, 20) == FRAME_EV_NONE);
    jreq(f, "J0207D+0A0+0500"); assert(feed(f, 20) == FRAME_EV_NONE);   /* 숫자 아님 */
    jreq(f, "J0207D+050+0504"); assert(feed(f, 20) == FRAME_EV_NONE);   /* 플래그 b2 */
    jreq(f, "J0207D+050+0508"); assert(feed(f, 20) == FRAME_EV_NONE);   /* 플래그 b3 */
    jreq(f, "J0207Q000000000"); assert(feed(f, 20) == FRAME_EV_NONE);   /* 부명령 */
    jreq(f, "J0207E000000001"); assert(feed(f, 20) == FRAME_EV_NONE);   /* E 빈자리 */
    jreq(f, "J0207I000100000"); assert(feed(f, 20) == FRAME_EV_NONE);
    jreq(f, "J0207X0+0000000"); assert(feed(f, 20) == FRAME_EV_NONE);
    jreq(f, "J0207S+001+0000"); assert(feed(f, 20) == FRAME_EV_NONE);   /* S 0 아님 */
    jreq(f, "J0207S-000+0000"); assert(feed(f, 20) == FRAME_EV_NONE);
    jreq(f, "J0207S+000+0004"); assert(feed(f, 20) == FRAME_EV_NONE);
    assert(frame_stat()->field_err == before.field_err + 14);

    /* 경계 통과: 100, 음수, 플래그 b0·b1, S 플래그 */
    before = *frame_stat();
    jreq(f, "J0207D+100-1003"); assert(feed(f, 20) == FRAME_EV_OK);
    jreq(f, "J0207D-000+0002"); assert(feed(f, 20) == FRAME_EV_OK);
    jreq(f, "J0207S+000+0001"); assert(feed(f, 20) == FRAME_EV_OK);
    jreq(f, "J0207I000000000"); assert(feed(f, 20) == FRAME_EV_OK);
    assert(frame_stat()->ok == before.ok + 4);

    /* 호기 불일치 */
    before = *frame_stat();
    jreq(f, "J0208D+050+0500"); assert(feed(f, 20) == FRAME_EV_NONE);
    assert(frame_stat()->id_mismatch == before.id_mismatch + 1);
    /* 길이: 'J' 는 20 바이트만 */
    assert(send("J0207I000000", 0) == FRAME_EV_NONE);
}

/* 'M' 음성 · 버퍼 · 부분 프레임 */
static void test_m_frame(void)
{
    uint16_t f[96], g[96], pl[33];
    const vec_t *pr = vec("M_PR_11_1"), *pw = vec("M_PW_1_50");
    int n = pr->n;
    uint16_t len;
    const uint16_t *m;
    frame_stat_t before;

    assert(frame_mgmt(&len) == NULL);           /* 빈 버퍼 */

    /* 검사 실패: frame_mgmt() 가 NULL, 버퍼 비움 */
    before = *frame_stat();
    memcpy(f, pw->b, sizeof(uint16_t) * (size_t)pw->n);
    f[pw->n - 5] = (f[pw->n - 5] == '2') ? '3' : '2';   /* CRC16 한 글자, BCC 맞춤 */
    fix_bcc(f, pw->n);
    assert(feed(f, pw->n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pw->b, sizeof(uint16_t) * (size_t)pw->n);
    f[13] = '4';                                 /* 값 50 -> 52: 페이로드 변조, BCC 맞춤 */
    fix_bcc(f, pw->n);
    assert(feed(f, pw->n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pr->b, sizeof(uint16_t) * (size_t)n);
    f[8] = '2'; f[9] = '1';                      /* LEN 0x21, 실제 2 */
    fix_m(f, n);
    assert(feed(f, n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pr->b, sizeof(uint16_t) * (size_t)n);
    f[11] = 'b';                                 /* 소문자 페이로드 */
    fix_m(f, n);
    assert(feed(f, n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pr->b, sizeof(uint16_t) * (size_t)n);
    f[n - 3] = '_';                              /* 공백 자리 */
    fix_bcc(f, n);
    assert(feed(f, n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pr->b, sizeof(uint16_t) * (size_t)n);
    f[5] = '8';                                  /* 호기 */
    fix_m(f, n);
    assert(feed(f, n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pr->b, sizeof(uint16_t) * (size_t)n);
    f[3] = 'G';                                  /* MsgID */
    fix_m(f, n);
    assert(feed(f, n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(f, pr->b, sizeof(uint16_t) * (size_t)n);
    f[n - 2] = (f[n - 2] == '0') ? '1' : '0';    /* BCC */
    assert(feed(f, n) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    memcpy(g, pr->b, sizeof(uint16_t) * 13);     /* 홀수 길이: 페이로드 한 글자 뺌 */
    memcpy(&g[13], &pr->b[14], sizeof(uint16_t) * (size_t)(n - 14));
    fix_m(g, n - 1);
    assert(feed(g, n - 1) == FRAME_EV_MGMT && frame_mgmt(&len) == NULL);
    assert(frame_stat()->m_err == before.m_err + 9);
    assert(frame_stat()->m_ok == before.m_ok);
    assert(feed(pr->b, n) == FRAME_EV_MGMT && frame_mgmt(&len) != NULL);   /* 실패 뒤 다음 프레임 받음 */
    frame_mgmt_release();

    /* LEN 0x21 실제 33 바이트: 83 바이트라 적재 중 넘침 */
    before = *frame_stat();
    for (int i = 0; i < 33; i++) { pl[i] = (uint16_t)i; }
    assert(frame_build_m(f, '1', 'P', 'r', pl, 33) == 0);
    {   int k = 0;
        static const char head[] = "M0107PR21";
        f[k++] = FRAME_STX;
        for (int i = 0; head[i]; i++) { f[k++] = (uint16_t)head[i]; }
        for (int i = 0; i < 66 + 4; i++) { f[k++] = '0'; }
        f[k++] = ' ';
        f[k++] = '0';
        f[k++] = FRAME_ETX;
        assert(k == 83);
        assert(feed(f, k) == FRAME_EV_NONE); }
    assert(frame_stat()->len_err == before.len_err + 1);
    assert(frame_mgmt(&len) == NULL);

    /* 32 바이트 경계: 81 바이트 통과 */
    for (int i = 0; i < 32; i++) { pl[i] = (uint16_t)(0xF0 + i); }
    assert(frame_build_m(f, '1', 'P', 'r', pl, 32) == FRAME_LEN_MGMT_MAX);
    assert(feed(f, FRAME_LEN_MGMT_MAX) == FRAME_EV_MGMT);
    m = frame_mgmt(&len);
    assert(m != NULL && len == FRAME_LEN_MGMT_MAX && same(m, f, len));
    frame_mgmt_release();
    /* 페이로드 0: 17 바이트 */
    assert(frame_build_m(f, '1', 'S', 'T', pl, 0) == FRAME_LEN_MGMT_MIN);
    assert(feed(f, FRAME_LEN_MGMT_MIN) == FRAME_EV_MGMT && frame_mgmt(&len) != NULL && len == FRAME_LEN_MGMT_MIN);
    frame_mgmt_release();

    /* 0x03 은 'M' 안에서 자리 무관 종료: 짧으면 길이 오류 */
    before = *frame_stat();
    assert(feed(pr->b, 4) == FRAME_EV_NONE);
    assert(frame_feed(FRAME_ETX) == FRAME_EV_NONE);
    assert(frame_stat()->len_err == before.len_err + 1);
    /* 인쇄 문자 밖 바이트: 버림 */
    assert(feed(pr->b, 8) == FRAME_EV_NONE);
    assert(frame_feed(0x01) == FRAME_EV_NONE);
    assert(feed(&pr->b[8], n - 8) == FRAME_EV_NONE);   /* 나머지는 STX 전 잡음 */
    assert(feed(pr->b, 8) == FRAME_EV_NONE);
    assert(frame_feed(0xC1) == FRAME_EV_NONE);
    assert(frame_stat()->field_err == before.field_err + 2);
    assert(frame_mgmt(&len) == NULL);

    /* STX 중간 삽입: 진행 중 'M' 버리고 다시 */
    before = *frame_stat();
    (void)feed(pr->b, 10);
    assert(feed(pr->b, n) == FRAME_EV_MGMT);
    assert(frame_stat()->aborted == before.aborted + 1);
    m = frame_mgmt(&len);
    assert(m != NULL && same(m, pr->b, n));
    frame_mgmt_release();
    /* 부분 'M' 뒤 ACS·'J' 프레임 */
    (void)feed(pr->b, 12);
    assert(send(T_OK, 0) == FRAME_EV_OK);
    (void)feed(pr->b, 12);
    assert(feed(vec("J_REQ_STOP")->b, 20) == FRAME_EV_OK);

    /* 처리 전 다음 'M' 은 버림. 대기 버퍼 그대로, ACS·'J' 는 계속 */
    before = *frame_stat();
    assert(feed(pr->b, n) == FRAME_EV_MGMT);
    assert(feed(pw->b, pw->n) == FRAME_EV_NONE);
    assert(frame_stat()->m_busy == before.m_busy + 1);
    assert(send(T_OK, 0) == FRAME_EV_OK);
    assert(feed(vec("J_REQ_EXIT")->b, 20) == FRAME_EV_OK);
    m = frame_mgmt(&len);
    assert(m != NULL && len == n && same(m, pr->b, n));
    frame_mgmt_release();
    assert(frame_mgmt(&len) == NULL);
    assert(feed(pw->b, pw->n) == FRAME_EV_MGMT);
    m = frame_mgmt(&len);
    assert(m != NULL && same(m, pw->b, pw->n));
    frame_mgmt_release();

    /* frame_reset 은 대기 버퍼도 비움 */
    assert(feed(pr->b, n) == FRAME_EV_MGMT);
    frame_reset();
    assert(frame_mgmt(&len) == NULL);

    /* 'J' 응답 빌더 끝값 */
    frame_build_j(f, '1', 'R', 12, 1500, 120, 5, -150);
    assert(f[7] == '9' && dec(&f[8], 3) == 999 && dec(&f[11], 2) == 99 && dec(&f[13], 2) == 5);
    assert(f[15] == '-' && dec(&f[16], 2) == 99 && f[18] == frame_checksum(&f[1], 17) && f[19] == FRAME_ETX);
    frame_build_j(f, '1', 'R', 0, -5, 0, 0, 0);
    assert(dec(&f[8], 3) == 0 && f[15] == '+' && f[16] == '0' && f[17] == '0');
    frame_build_j(f, '1', 'R', 0, 0, 0, 0, -32768);
    assert(f[15] == '-' && dec(&f[16], 2) == 99);
}

int main(void)
{
    uint16_t t[20];
    frame_stat_t before;
    static const uint16_t v1[] = { 'H' };
    static const uint16_t v2[] = { '1','2','3','4','5','6','7','8' };
    static const uint16_t v3[] = { 'E','3','1','0','7','I','0','1','2','2','4','5',' ' };

    fake_reset();
    fake_params();
    assert(param_set(P_AGV_ID, 7) == 0);
    frame_reset();

    /* 프로토콜 레퍼런스 벡터 */
    assert(frame_checksum(v1, 1) == '8');
    assert(frame_checksum(v2, 8) == '4');
    assert(frame_checksum(v3, 13) == '7');

    /* 정상 20·12 바이트 */
    assert(strlen(T_OK) == 17);
    assert(send(T_OK, 0) == FRAME_EV_OK);
    assert(frame_rx()->len == 20 && frame_rx()->b[6] == 'T');
    assert(send("C3107C001", 0) == FRAME_EV_OK);
    assert(frame_rx()->len == 12);
    assert(send("C3107S123", 0) == FRAME_EV_OK);
    assert(send("W3107C00000000000", 0) == FRAME_EV_OK);
    assert(send("A3107EI0000000000", 0) == FRAME_EV_OK);
    assert(send("N31071231240000000", 0) == FRAME_EV_NONE);      /* 18 자는 길이 오류 */
    assert(send("N3107123124000000", 0) == FRAME_EV_OK);
    assert(send("D3107XXXXXXXXXXXX", 0) == FRAME_EV_OK);

    /* 수신 MsgID '0' 허용, 'A'~'F' 허용 */
    assert(send("E3007T01200000000", 0) == FRAME_EV_OK);
    assert(send("E3F07T01200000000", 0) == FRAME_EV_OK);
    /* [2] 는 'T' 번호의 백의 자리라 '0' 도 정상이다 */
    assert(send("E0107T01200000000", 0) == FRAME_EV_OK);
    /* 리더 보드는 'E' 의 MsgID 로 'Z' 를 보낸다. 다른 종류는 그대로 검사한다 */
    assert(send("E0Z07T00400000000", 0) == FRAME_EV_OK);
    assert(send("W3Z07C00000000000", 0) == FRAME_EV_NONE);
    /* 'T' 는 [7] 이 번호 자리가 아니다 */
    assert(send("E3107TX1200000000", 0) == FRAME_EV_OK);

    /* 길이 오류 */
    before = *frame_stat();
    assert(send("E3107T0120000000", 0) == FRAME_EV_NONE);
    assert(frame_stat()->len_err == before.len_err + 1);

    /* STX 중간 삽입: 진행 중 프레임을 버리고 다시 시작 */
    { uint16_t f[40];
      int n = make(f, T_OK, 0);
      before = *frame_stat();
      (void)feed(f, 8);
      assert(feed(f, n) == FRAME_EV_OK);
      assert(frame_stat()->aborted == before.aborted + 1); }

    /* ETX 조기: cnt <= 5 면 데이터로 들어가 길이가 어긋난다 */
    { uint16_t f[40], h[41];
      int n = make(f, T_OK, 0);
      memcpy(h, f, 3 * sizeof(uint16_t));
      h[3] = FRAME_ETX;
      memcpy(&h[4], &f[3], (size_t)(n - 3) * sizeof(uint16_t));
      assert(feed(h, n + 1) == FRAME_EV_NONE); }
    /* cnt 6 이상의 ETX 는 종료다 */
    (void)frame_feed(FRAME_STX);
    for (int i = 0; i < 5; i++) { (void)frame_feed('1'); }
    before = *frame_stat();
    assert(frame_feed(FRAME_ETX) == FRAME_EV_NONE);
    assert(frame_stat()->len_err == before.len_err + 1);

    /* STX 전 잡음 */
    assert(frame_feed('X') == FRAME_EV_NONE);
    assert(frame_feed(FRAME_ETX) == FRAME_EV_NONE);

    /* BCC 오류: 'T' 형태면 재시도 후보 이벤트, 나머지는 폐기 */
    before = *frame_stat();
    assert(send(T_OK, 1) == FRAME_EV_RFID_BAD);
    assert(frame_rx()->b[6] == 'T');
    assert(send("E3107I01200000000", 1) == FRAME_EV_NONE);
    assert(send("E3107T01210000000", 1) == FRAME_EV_NONE);     /* [10] != '0' */
    assert(frame_stat()->bcc_err == before.bcc_err + 3);

    /* AGV ID 불일치. BCC 불량 T 도 내 ID 가 아니면 후보가 아니다 */
    before = *frame_stat();
    assert(send("E3108T01200000000", 0) == FRAME_EV_NONE);
    assert(send("C3108C001", 0) == FRAME_EV_NONE);
    assert(frame_stat()->id_mismatch == before.id_mismatch + 2);
    assert(send("E3108T01200000000", 1) == FRAME_EV_NONE);
    assert(send("E31A7T01200000000", 0) == FRAME_EV_NONE);     /* ID 자리에 문자 */

    /* 종류 */
    before = *frame_stat();
    assert(send("Z3107T01200000000", 0) == FRAME_EV_NONE);
    assert(send("E3107C001", 0) == FRAME_EV_NONE);             /* 12 바이트는 'C' 만 */
    assert(send("C3107C00100000000", 0) == FRAME_EV_NONE);     /* 'C' 는 20 바이트가 아니다 */
    assert(frame_stat()->type_err == before.type_err + 3);

    /* PAN·MsgID 범위 */
    before = *frame_stat();
    assert(send("EG107T01200000000", 0) == FRAME_EV_NONE);
    assert(send("W3G07C00000000000", 0) == FRAME_EV_NONE);
    assert(frame_stat()->pan_err == before.pan_err + 1);
    assert(frame_stat()->msgid_err == before.msgid_err + 1);

    /* 자리별 */
    before = *frame_stat();
    assert(send("E3107I01X00000000", 0) == FRAME_EV_NONE);     /* 번호 자리에 문자 */
    assert(send("E3107I01210000000", 0) == FRAME_EV_NONE);     /* [10] != '0' */
    assert(send("EA107T01200000000", 0) == FRAME_EV_NONE);     /* 'T' 의 [2] 는 숫자 */
    assert(send("N31071A3124000000", 0) == FRAME_EV_NONE);
    assert(send("W3107C00X00000000", 0) == FRAME_EV_NONE);
    assert(send("A3107Ea0000000000", 0) == FRAME_EV_NONE);
    assert(send("C3107CX0X", 0) == FRAME_EV_NONE);
    assert(send("C3107S1X3", 0) == FRAME_EV_NONE);
    assert(send("C3107Q123", 0) == FRAME_EV_NONE);
    assert(frame_stat()->field_err == before.field_err + 9);

    /* 넘침 */
    before = *frame_stat();
    (void)frame_feed(FRAME_STX);
    for (int i = 0; i < 21; i++) { assert(frame_feed('1') == FRAME_EV_NONE); }
    assert(frame_stat()->len_err == before.len_err + 1);

    /* MsgID 송신 순환: '1'~'F', '0' 없음 */
    frame_reset();
    { static const char want[] = "123456789ABCDEF1";
      for (int i = 0; want[i]; i++) { assert(frame_msgid_next() == (uint16_t)want[i]); } }

    /* 빌더 */
    frame_build(t, 'E', '3', '1', 'L', 12, 245);
    assert(t[0] == FRAME_STX && t[1] == 'E' && t[2] == '3' && t[3] == '1');
    assert(t[4] == '0' && t[5] == '7' && t[6] == 'L');
    assert(t[7] == '0' && t[8] == '1' && t[9] == '2' && t[10] == '2' && t[11] == '4' && t[12] == '5');
    assert(t[13] == '0' && t[17] == '0' && t[19] == FRAME_ETX);
    assert(t[18] == frame_checksum(&t[1], 17));
    frame_build_ack(t, '3', '5', 'E', 'T', 'W');
    assert(t[1] == 'A' && t[3] == '5' && t[6] == 'E' && t[7] == 'T' && t[8] == 'A' && t[9] == 'W' && t[10] == '0');
    assert(t[18] == frame_checksum(&t[1], 17));
    /* 빌더가 만든 ACK 는 파서를 통과한다 ([7] 이 대문자) */
    frame_build_ack(t, '3', '5', 'E', 'T', 'W');
    assert(feed(t, 20) == FRAME_EV_OK);

    test_vectors();
    test_j_reject();
    test_m_frame();

    puts("test_frame ok");
    return 0;
}
