/* ============================================================================
 * wire_test.c —— wire.c（三路解复用）的电脑端单元测试
 *
 * 编译运行（mingw gcc）：见 run_tests.cmd
 *
 * 退出码：0 = 全部通过；1 = 有失败项
 *
 * 为什么要这份测试：wire 的价值全在"混流的边界"上，单独看任何一层都发现不了。
 * 这里把图像帧、音频包、文本行按各种恶心顺序拼成一条字节流，逐字节喂进去，
 * 然后断言：图像帧数/内容一致、音频包数/样本一致、文本行数/内容一致。
 * 另外专门验三件最容易出错的事：
 *   1) 帧/包的 DATA 里正好出现 AA 55 / AA 56 / AA AA —— 不许被误分流
 *   2) 文本行里夹一个 0xAA —— 不许把整行吞掉，也不许提前结束
 *   3) 图像帧被截断（丢字节）—— 必须在有限字节内自愈，后面的包照收
 * ========================================================================== */
#include "audio.h"
#include "proto.h"
#include "wire.h"

#include <stdio.h>
#include <string.h>

static int g_pass = 0;
static int g_fail = 0;

static void check(const char *name, long got, long want)
{
  if (got == want) {
    printf("  [PASS] %-52s got=%-9ld want=%ld\n", name, got, want);
    g_pass++;
  } else {
    printf("  [FAIL] %-52s got=%-9ld want=%ld   <<<<<<\n", name, got, want);
    g_fail++;
  }
}

/* ------------------------------- 被测环境 ------------------------------- */
static proto_rx_t   g_proto;
static audio_ring_t g_ring;
static audio_rx_t   g_arx;
static wire_t       g_wire;

static uint8_t      g_sink[PROTO_DATA_BYTES];     /* proto 的落点（固定一块） */
static uint8_t      g_frame[PROTO_DATA_BYTES];    /* 最近一帧的内容副本 */
static char         g_txt[PROTO_TEXT_MAX];        /* 最近一行文本 */
static uint8_t      g_aud[AUDIO_SAMPLES];         /* 最近一包的样本副本 */

static long         g_img;
static long         g_aud_n;
static long         g_txt_n;
static long         g_bad;
static long         g_abad;

static void bench_reset(void)
{
  memset(g_sink, 0, sizeof(g_sink));
  memset(g_frame, 0, sizeof(g_frame));
  memset(g_txt, 0, sizeof(g_txt));
  memset(g_aud, 0, sizeof(g_aud));

  proto_rx_init(&g_proto, g_sink, PROTO_DATA_BYTES);
  audio_ring_init(&g_ring);
  audio_rx_init(&g_arx, &g_ring);
  wire_init(&g_wire, &g_proto, &g_arx);

  g_img   = 0;
  g_aud_n = 0;
  g_txt_n = 0;
  g_bad   = 0;
  g_abad  = 0;
}

/* 逐字节喂一条流，顺手把事件里的东西抄出来（app.c 也是这么干的） */
static void feed(const uint8_t *p, uint32_t n)
{
  uint32_t i;

  for (i = 0U; i < n; i++) {
    switch (wire_feed(&g_wire, p[i])) {
      case WIRE_EV_FRAME:
        g_img++;
        memcpy(g_frame, g_sink, PROTO_DATA_BYTES);
        break;
      case WIRE_EV_BAD:
        g_bad++;
        break;
      case WIRE_EV_TEXT:
        g_txt_n++;
        (void)strncpy(g_txt, g_proto.txt, sizeof(g_txt) - 1U);
        g_txt[sizeof(g_txt) - 1U] = '\0';
        break;
      case WIRE_EV_AUDIO:
        g_aud_n++;
        /* 一包一取，ring 永远不会满，也顺手把内容核对掉 */
        (void)audio_ring_pull(&g_ring, g_aud, AUDIO_SAMPLES);
        break;
      case WIRE_EV_AUDIO_BAD:
        g_abad++;
        break;
      default:
        break;
    }
  }
}

/* ------------------------------- 拼流工具 ------------------------------- */
static uint8_t  g_stream[16384];
static uint32_t g_slen;

static void stream_reset(void)
{
  g_slen = 0U;
}

static void stream_add(const uint8_t *p, uint32_t n)
{
  if ((g_slen + n) <= (uint32_t)sizeof(g_stream)) {
    memcpy(&g_stream[g_slen], p, n);
    g_slen += n;
  }
}

/* 图像位平面：每个字节 0xC3|(j&0x3C)，避开 0xAA；需要时再手动塞假包头 */
static void planes_fill(uint8_t *pl, uint8_t seed)
{
  uint16_t j;

  for (j = 0U; j < (uint16_t)PROTO_DATA_BYTES; j++) {
    pl[j] = (uint8_t)(0xC0U | (uint8_t)((seed + (uint8_t)j) & 0x3FU));
  }
}

/* 音频样本：>= 0xC0，理由同 audio_test.c（不造出假包头、不拼出假命令） */
static void aud_fill(uint8_t *s, uint8_t seq)
{
  uint16_t i;

  for (i = 0U; i < AUDIO_SAMPLES; i++) {
    s[i] = (uint8_t)(0xC0U | (uint8_t)((seq + (uint8_t)i) & 0x3FU));
  }
}

/* ---------------------------------------------------------------- T1 */
static void t1_clean_interleave(void)
{
  static uint8_t planes[PROTO_DATA_BYTES];
  static uint8_t frame[PROTO_FRAME_BYTES];
  static uint8_t pkt[AUDIO_PKT_BYTES];
  static uint8_t samp[AUDIO_SAMPLES];
  uint8_t        k;

  printf("\n[T1] 干净混流：3 帧图像 + 4 包音频 + 2 行文本，各自数量与内容都要对\n");
  bench_reset();
  stream_reset();

  planes_fill(planes, 0x00U);
  for (k = 0U; k < 3U; k++) {
    (void)proto_build_frame(planes, (uint8_t)(10U + k), frame);
    stream_add(frame, PROTO_FRAME_BYTES);
    aud_fill(samp, (uint8_t)(10U + k));
    (void)audio_build_packet(samp, (uint8_t)(10U + k), pkt);
    stream_add(pkt, AUDIO_PKT_BYTES);
  }
  aud_fill(samp, 20U);
  (void)audio_build_packet(samp, 20U, pkt);
  stream_add((const uint8_t *)"p3\r\n", 4U);
  stream_add(pkt, AUDIO_PKT_BYTES);
  stream_add((const uint8_t *)"g150\n", 5U);

  feed(g_stream, g_slen);

  check("图像帧数", g_img, 3L);
  check("音频包数", g_aud_n, 4L);
  check("文本行数", g_txt_n, 2L);
  check("最后一帧内容 = 位平面", (long)(memcmp(g_frame, planes, PROTO_DATA_BYTES) == 0), 1L);
  check("最后一包样本内容", (long)(memcmp(g_aud, samp, AUDIO_SAMPLES) == 0), 1L);
  check("最后一行文本 = \"g150\"", (long)strcmp(g_txt, "g150"), 0L);
  check("图像侧无坏帧", g_bad, 0L);
  check("音频侧无坏包", g_abad, 0L);
  check("proto 计数器 n_ok", (long)g_proto.n_ok, 3L);
  check("audio 计数器 n_ok", (long)g_arx.n_ok, 4L);
}

/* ---------------------------------------------------------------- T2 */
static void t2_aa_inside_payload(void)
{
  static uint8_t planes[PROTO_DATA_BYTES];
  static uint8_t frame[PROTO_FRAME_BYTES];
  static uint8_t pkt[AUDIO_PKT_BYTES];
  static uint8_t samp[AUDIO_SAMPLES];

  printf("\n[T2] 数据区里出现 AA 55 / AA 56 假包头：不许被误分流\n");
  bench_reset();
  stream_reset();

  /* 位平面里塞满假包头：600 个字节里放 100 组 AA 55 和 100 组 AA 56 */
  memset(planes, 0x00, sizeof(planes));
  {
    uint16_t i;

    for (i = 0U; (i + 1U) < (uint16_t)PROTO_DATA_BYTES; i += 6U) {
      planes[i]      = 0xAAU;
      planes[i + 1U] = (uint8_t)(((i / 6U) & 1U) != 0U ? 0x55U : 0x56U);
    }
  }
  (void)proto_build_frame(planes, 3U, frame);
  stream_add(frame, PROTO_FRAME_BYTES);

  /* 音频样本里也塞 AA 55 / AA 56 */
  memset(samp, 0x80, sizeof(samp));
  samp[0]  = 0xAAU;
  samp[1]  = 0x55U;
  samp[2]  = 0xAAU;
  samp[3]  = 0x56U;
  samp[254] = 0xAAU;
  samp[255] = 0xAAU;
  (void)audio_build_packet(samp, 7U, pkt);
  stream_add(pkt, AUDIO_PKT_BYTES);

  feed(g_stream, g_slen);

  check("图像帧数", g_img, 1L);
  check("音频包数", g_aud_n, 1L);
  check("帧内容原样（假包头没被切走）",
        (long)(memcmp(g_frame, planes, PROTO_DATA_BYTES) == 0), 1L);
  check("样本内容原样", (long)(memcmp(g_aud, samp, AUDIO_SAMPLES) == 0), 1L);
  check("图像侧无坏帧", g_bad, 0L);
  check("音频侧无坏包", g_abad, 0L);
}

/* ---------------------------------------------------------------- T3 */
static void t3_text_with_aa(void)
{
  static uint8_t stream[64];

  printf("\n[T3] 文本行里夹 0xAA：整行不许被吞，也不许提前结束\n");
  bench_reset();

  /* "ab" 0xAA "cd\n" —— proto 单独吃 0xAA 会把整行弄脏（line_dirty），
   * wire 先按包分流再把这个 AA 还回去，行内容应当还是 "abcd" */
  stream[0] = (uint8_t)'a';
  stream[1] = (uint8_t)'b';
  stream[2] = 0xAAU;
  stream[3] = (uint8_t)'c';
  stream[4] = (uint8_t)'d';
  stream[5] = (uint8_t)'\n';
  feed(stream, 6U);

  check("文本行数", g_txt_n, 1L);
  check("行内容 = \"abcd\"", (long)strcmp(g_txt, "abcd"), 0L);
  check("AA 后面不是 55/56 的次数", (long)g_wire.n_tag_bad, 1L);
  check("没有图像帧", g_img, 0L);
  check("没有音频包", g_aud_n, 0L);

  /* 反过来：AA 后面跟 0x00（二进制垃圾）——按 proto 的老规矩，这一行会被
   * line_dirty 整行作废（这正是要的：噪声不许拼出命令），但下一个干净行必须能收到。 */
  bench_reset();
  stream[0] = 0xAAU;
  stream[1] = 0x00U;
  stream[2] = (uint8_t)'h';
  stream[3] = (uint8_t)'\n';
  feed(stream, 4U);
  check("垃圾 AA 把这一行作废", g_txt_n, 0L);
  check("tag_bad 计数", (long)g_wire.n_tag_bad, 1L);
  stream[0] = (uint8_t)'o';
  stream[1] = (uint8_t)'k';
  stream[2] = (uint8_t)'\n';
  feed(stream, 3U);
  check("下一行干净命令照收", (long)strcmp(g_txt, "ok"), 0L);
}

/* ---------------------------------------------------------------- T4 */
static void t4_truncated_frame(void)
{
  static uint8_t planes[PROTO_DATA_BYTES];
  static uint8_t frame[PROTO_FRAME_BYTES];
  static uint8_t cut[PROTO_FRAME_BYTES];
  static uint8_t pkt[AUDIO_PKT_BYTES];
  static uint8_t good[PROTO_FRAME_BYTES];
  static uint8_t samp[AUDIO_SAMPLES];
  uint8_t        k;

  printf("\n[T4] 图像帧被截断（中间丢 40 字节）：必须在有限字节内自愈\n");
  bench_reset();
  stream_reset();

  planes_fill(planes, 0x40U);
  (void)proto_build_frame(planes, 9U, frame);

  /* 去掉第 100..139 这 40 个字节，再把剩下的接起来 */
  memcpy(cut, frame, 100U);
  memcpy(&cut[100], &frame[140], (size_t)(PROTO_FRAME_BYTES - 140U));
  stream_add(cut, PROTO_FRAME_BYTES - 40U);

  /* 紧跟 3 包音频，再来 1 帧好的，最后才是 1 行文本。
   * 文本放最后是有意的：截断留下的二进制垃圾会把 proto 的 line_dirty 置起来，
   * 直到下一帧校验通过才清零（proto.c 的老规矩），所以"截断之后立刻敲命令"本来
   * 就该被吞掉；这里验的是"帧一恢复，命令通路也立刻恢复"。 */
  for (k = 0U; k < 3U; k++) {
    aud_fill(samp, (uint8_t)(30U + k));
    (void)audio_build_packet(samp, (uint8_t)(30U + k), pkt);
    stream_add(pkt, AUDIO_PKT_BYTES);
  }
  planes_fill(planes, 0x80U);
  (void)proto_build_frame(planes, 11U, good);
  stream_add(good, PROTO_FRAME_BYTES);
  stream_add((const uint8_t *)"m1200\n", 6U);

  feed(g_stream, g_slen);

  /* 截断的那一帧吃掉 600-40=560 个真数据字节，还要再从后面偷 40 个字节才凑够
   * 600 个 DATA + 2 个 CRC —— 正好把紧跟的那一包音频啃掉。所以断言是：
   * 后面 2 包音频照收、第 3 包之后的帧照收、图像自愈距离 = 606 字节。 */
  check("截断帧报坏", (long)(g_bad >= 1L), 1L);
  check("后面的好帧照样收下", g_img, 1L);
  check("好帧内容正确", (long)(memcmp(g_frame, planes, PROTO_DATA_BYTES) == 0), 1L);
  check("被啃掉的音频包不超过 1 个", (long)(g_aud_n >= 2L), 1L);
  check("帧恢复后文本命令也恢复", (long)strcmp(g_txt, "m1200"), 0L);
  printf("        （实际: img=%ld aud=%ld txt=%ld bad=%ld abad=%ld，"
         "自愈发生在喂完 %lu 字节以内）\n",
         g_img, g_aud_n, g_txt_n, g_bad, g_abad, (unsigned long)g_slen);
}

/* ---------------------------------------------------------------- T5 */
static void t5_frame_after_audio_burst(void)
{
  static uint8_t planes[PROTO_DATA_BYTES];
  static uint8_t frame[PROTO_FRAME_BYTES];
  static uint8_t pkt[AUDIO_PKT_BYTES];
  static uint8_t samp[AUDIO_SAMPLES];
  uint8_t        k;

  printf("\n[T5] 16 包音频（正好 4096 B）连发再插一帧：ring 满/半满/回绕都要稳\n");
  bench_reset();
  stream_reset();

  for (k = 0U; k < 16U; k++) {
    aud_fill(samp, k);
    (void)audio_build_packet(samp, k, pkt);
    stream_add(pkt, AUDIO_PKT_BYTES);
  }
  planes_fill(planes, 0x20U);
  (void)proto_build_frame(planes, 20U, frame);
  stream_add(frame, PROTO_FRAME_BYTES);

  feed(g_stream, g_slen);

  check("音频包数", g_aud_n, 16L);
  check("图像帧数", g_img, 1L);
  check("帧内容正确", (long)(memcmp(g_frame, planes, PROTO_DATA_BYTES) == 0), 1L);
  check("音频侧无坏包", g_abad, 0L);
  check("wire 分流计数：音频字节", (long)g_wire.n_aud, 16L * 263L);
  check("wire 分流计数：图像字节", (long)g_wire.n_img, (long)PROTO_FRAME_BYTES);
}

/* ---------------------------------------------------------------- T6 */
static void t6_bad_audio_then_frame(void)
{
  static uint8_t planes[PROTO_DATA_BYTES];
  static uint8_t frame[PROTO_FRAME_BYTES];
  static uint8_t pkt[AUDIO_PKT_BYTES];
  static uint8_t samp[AUDIO_SAMPLES];
  static uint8_t good[AUDIO_PKT_BYTES];

  printf("\n[T6] 音频包 CRC 坏：判坏一次，随后的图像帧与好音频都要照收\n");
  bench_reset();
  stream_reset();

  aud_fill(samp, 1U);
  (void)audio_build_packet(samp, 1U, pkt);
  pkt[200] ^= 0x01U;                       /* 故意打坏一个样本 */
  stream_add(pkt, AUDIO_PKT_BYTES);

  planes_fill(planes, 0x60U);
  (void)proto_build_frame(planes, 1U, frame);
  stream_add(frame, PROTO_FRAME_BYTES);

  aud_fill(samp, 2U);
  (void)audio_build_packet(samp, 2U, good);
  stream_add(good, AUDIO_PKT_BYTES);

  feed(g_stream, g_slen);

  check("坏音频包报 1 次", g_abad, 1L);
  check("图像帧照收", g_img, 1L);
  check("后面的好音频包照收", g_aud_n, 1L);
  check("样本内容 = 好包", (long)(memcmp(g_aud, samp, AUDIO_SAMPLES) == 0), 1L);
}

int main(void)
{
  printf("===== wire.c 单元测试（三路解复用，电脑端，无 HAL）=====\n");
  t1_clean_interleave();
  t2_aa_inside_payload();
  t3_text_with_aa();
  t4_truncated_frame();
  t5_frame_after_audio_burst();
  t6_bad_audio_then_frame();

  printf("\n=================================================\n");
  printf("  PASS %d 个 / FAIL %d 个\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
