/* ============================================================================
 * audio_test.c —— audio.c 的电脑端单元测试
 *
 * 编译运行（mingw gcc）：
 *   gcc -std=c99 -Wall -Wextra -O2 -I"..\..\cubemx_source\Core\Inc" ^
 *       "..\..\cubemx_source\Core\Src\proto.c" "..\..\cubemx_source\Core\Src\audio.c" ^
 *       audio_test.c -o audio_test.exe
 *   .\audio_test.exe
 *
 * 退出码：0 = 全部通过；1 = 有失败项
 *
 * 验的四件事（对应任务书 a/b/c + v4 的提示音）：
 *   a) 环形缓冲：空/满/回绕/边界，拿出来必须和喂进去的一模一样
 *   b) 音频包状态机：CRC 对才收、长度不是 256 就判坏、坏包不带偏后面的好包
 *   c) 统计：包数 / 坏包数 / CRC 错数 / SEQ 丢包数
 *   d) 提示音：正弦表 / 4 个频率档 / 1600 样本长度 / 首尾淡入淡出 /
 *      走完返回 0 / 重播从头 / A0 能掐断 / 与音频饱和相加不越界
 * ========================================================================== */
#include "audio.h"
#include "proto.h"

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

/* ---------------------------------------------------------------- 工具 */

/* 确定性样本图案：0xC0|(i & 0x3F)。刻意让所有字节 >= 0xC0：
 * ① 不含 0xAA（不会在数据里造出假包头）
 * ② 全是不可打印字符，万一被 proto 当文本吃掉也不会拼出一行假命令 */
static uint8_t pat_sample(uint8_t seq, uint16_t i)
{
  return (uint8_t)(0xC0U | (uint8_t)((seq + (uint8_t)i) & 0x3FU));
}

static void pat_fill(uint8_t *dst, uint8_t seq)
{
  uint16_t i;

  for (i = 0U; i < AUDIO_SAMPLES; i++) {
    dst[i] = pat_sample(seq, i);
  }
}

/* ---------------------------------------------------------------- T1 */
static void t1_crc_golden(void)
{
  static const uint8_t s[] = "123456789";

  printf("\n[T1] CRC16/CCITT-FALSE 标准校验值（和图像帧同一口径）\n");
  check("crc16(\"123456789\")", (long)proto_crc16(s, 9U), 0x29B1L);
  check("crc16_upd 分段 == 一次性",
        (long)proto_crc16_upd(proto_crc16_upd(0xFFFFU, s, 4U), &s[4], 5U), 0x29B1L);
}

/* ---------------------------------------------------------------- T2 */
static void t2_ring_basic(void)
{
  static audio_ring_t r;
  static uint8_t src[600];
  static uint8_t dst[600];
  uint16_t i;

  printf("\n[T2] 环形缓冲：空 / 写 / 读 / 读空 / 参数边界\n");
  audio_ring_init(&r);
  check("空 level", (long)audio_ring_level(&r), 0L);
  check("空读 -> 0", (long)audio_ring_pull(&r, dst, 100U), 0L);

  for (i = 0U; i < 600U; i++) {
    src[i] = (uint8_t)(i * 7U);
  }
  check("push 600 全进", (long)audio_ring_push(&r, src, 600U), 600L);
  check("level 600", (long)audio_ring_level(&r), 600L);
  check("push NULL -> 0", (long)audio_ring_push(&r, NULL, 10U), 0L);
  check("pull NULL -> 0", (long)audio_ring_pull(&r, NULL, 10U), 0L);
  check("pull 0 -> 0", (long)audio_ring_pull(&r, dst, 0U), 0L);

  memset(dst, 0, sizeof(dst));
  check("pull 250", (long)audio_ring_pull(&r, dst, 250U), 250L);
  check("前 250 字节内容对", (long)(memcmp(dst, src, 250U) == 0), 1L);
  check("level 350", (long)audio_ring_level(&r), 350L);
  check("再要 1000 只给 350", (long)audio_ring_pull(&r, dst, 1000U), 350L);
  check("后 350 字节内容对", (long)(memcmp(dst, &src[250], 350U) == 0), 1L);
  check("抽干后 level", (long)audio_ring_level(&r), 0L);
  check("溢出计数仍为 0", (long)audio_ring_overflow(&r), 0L);
}

/* ---------------------------------------------------------------- T3 */
static void t3_ring_full(void)
{
  static audio_ring_t r;
  static uint8_t big[AUDIO_RING_SIZE + 1000U];
  static uint8_t dst[AUDIO_RING_SIZE + 1000U];
  uint16_t i;

  printf("\n[T3] 环形缓冲：写满 / 写溢出 / 丢的是最新的\n");
  audio_ring_init(&r);
  for (i = 0U; i < (uint16_t)sizeof(big); i++) {
    big[i] = (uint8_t)(i ^ 0x5AU);
  }
  check("一次写 4096 全进", (long)audio_ring_push(&r, big, AUDIO_RING_SIZE), 4096L);
  check("满 level", (long)audio_ring_level(&r), 4096L);
  check("再写 1000 一个都进不去", (long)audio_ring_push(&r, &big[4096], 1000U), 0L);
  check("溢出计数 = 1000", (long)audio_ring_overflow(&r), 1000L);

  audio_ring_flush(&r);
  check("flush 后 level", (long)audio_ring_level(&r), 0L);
  check("flush 后可再写 4096", (long)audio_ring_push(&r, big, AUDIO_RING_SIZE), 4096L);
  check("push 3000 → 只剩 0 空间", (long)audio_ring_push(&r, big, 3000U), 0L);

  check("抽干 4096", (long)audio_ring_pull(&r, dst, AUDIO_RING_SIZE), 4096L);
  check("4096 字节顺序完全一致", (long)(memcmp(dst, big, AUDIO_RING_SIZE) == 0), 1L);
}

/* ---------------------------------------------------------------- T4 */
/* 模型对照：拿一个"无限长"的参考 FIFO 当标准答案，随机 push/pull 2000 步。
 * 回绕、半满、满、空都在里面，能真正证明 head/tail 的位与没写错。 */
static void t4_ring_model(void)
{
  static audio_ring_t r;
  static uint8_t model[8192];
  static uint8_t chunk[512];
  static uint8_t got[512];
  uint16_t   mlen = 0U;
  uint32_t   lcg  = 0x12345678UL;
  uint32_t   step;
  int        bad  = 0;

  printf("\n[T4] 环形缓冲：2000 步随机 push/pull 与参考 FIFO 逐字节比对\n");
  audio_ring_init(&r);
  for (step = 0U; step < 2000U; step++) {
    uint16_t i;
    uint16_t n;
    uint16_t want;

    lcg = (lcg * 1103515245UL) + 12345UL;
    n   = (uint16_t)(((lcg >> 8) % 400U) + 1U);

    if (((lcg >> 20) & 1UL) != 0UL) {
      /* push：期望 = min(n, 4096 - 当前 level) */
      for (i = 0U; i < n; i++) {
        chunk[i] = (uint8_t)(lcg + (uint32_t)i * 31UL + step);
      }
      want = (uint16_t)((n < (uint16_t)(4096U - (uint16_t)(mlen))) ? n
                                                                   : (uint16_t)(4096U - (uint16_t)(mlen)));
      if (audio_ring_push(&r, chunk, n) != want) {
        bad = 1;
      }
      for (i = 0U; i < want; i++) {
        model[mlen + i] = chunk[i];
      }
      mlen = (uint16_t)(mlen + want);
      if (audio_ring_level(&r) != mlen) {
        bad = 1;
      }
    } else {
      /* pull：期望 = min(n, mlen)，内容必须和 model 开头一致 */
      want = (uint16_t)((n < mlen) ? n : mlen);
      if (audio_ring_pull(&r, got, n) != want) {
        bad = 1;
      }
      if (memcmp(got, model, want) != 0) {
        bad = 1;
      }
      memmove(model, &model[want], (size_t)(mlen - want));
      mlen = (uint16_t)(mlen - want);
      if (audio_ring_level(&r) != mlen) {
        bad = 1;
      }
    }
    if (bad != 0) {
      printf("  [FAIL] 第 %lu 步就对不上了（mlen=%u n=%u）\n",
             (unsigned long)step, (unsigned)mlen, (unsigned)n);
      break;
    }
  }
  check("2000 步全程一致", (long)(bad == 0), 1L);
}

/* ---------------------------------------------------------------- T5 */
static void t5_packet_ok(void)
{
  static audio_ring_t r;
  static audio_rx_t   a;
  static uint8_t      pkt[AUDIO_PKT_BYTES];
  static uint8_t      want[AUDIO_SAMPLES];
  static uint8_t      dst[AUDIO_SAMPLES];
  uint16_t            i;
  long                packets = 0L;

  printf("\n[T5] 音频包：整包收全 + CRC 对 -> 样本进 ring\n");
  audio_ring_init(&r);
  audio_rx_init(&a, &r);

  pat_fill(want, 0U);
  check("组包长度", (long)audio_build_packet(want, 0U, pkt), 263L);
  check("包头 AA 56", (long)((pkt[0] == 0xAAU) && (pkt[1] == 0x56U)), 1L);
  check("LEN 小端 = 256", (long)((uint16_t)pkt[2] | ((uint16_t)pkt[3] << 8)), 256L);
  check("SEQ 在偏移 4", (long)pkt[4], 0L);

  for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
    if (audio_rx_byte(&a, pkt[i]) == AUDIO_EV_PACKET) {
      packets++;
    }
  }
  check("得到 1 个 PACKET", packets, 1L);
  check("n_ok", (long)a.n_ok, 1L);
  check("n_bad", (long)a.n_bad, 0L);
  check("ring level = 256", (long)audio_ring_level(&r), 256L);
  check("pull 256", (long)audio_ring_pull(&r, dst, AUDIO_SAMPLES), 256L);
  check("样本内容一致", (long)(memcmp(dst, want, AUDIO_SAMPLES) == 0), 1L);

  /* ring == NULL：只校验不落盘，不能崩 */
  {
    static audio_rx_t b;
    uint8_t           ok = 0U;

    audio_rx_init(&b, NULL);
    for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
      if (audio_rx_byte(&b, pkt[i]) == AUDIO_EV_PACKET) {
        ok = 1U;
      }
    }
    check("ring=NULL 也能收包", (long)ok, 1L);
  }
}

/* ---------------------------------------------------------------- T6 */
static void t6_crc_bad(void)
{
  static audio_ring_t r;
  static audio_rx_t   a;
  static uint8_t      pkt[AUDIO_PKT_BYTES];
  static uint8_t      pkt2[AUDIO_PKT_BYTES];
  static uint8_t      want[AUDIO_SAMPLES];
  long                bad = 0L;
  long                ok  = 0L;
  uint16_t            i;

  printf("\n[T6] 音频包：CRC 错 -> 判坏、不进 ring，且不影响后面的好包\n");
  audio_ring_init(&r);
  audio_rx_init(&a, &r);

  pat_fill(want, 1U);
  (void)audio_build_packet(want, 1U, pkt);
  pkt[100] ^= 0xFFU;                       /* 打坏一个样本字节 */
  for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
    audio_ev_t e = audio_rx_byte(&a, pkt[i]);

    if (e == AUDIO_EV_BAD) {
      bad++;
    }
    if (e == AUDIO_EV_PACKET) {
      ok++;
    }
  }
  check("CRC 错只报 1 次 BAD", bad, 1L);
  check("坏包不算好包", ok, 0L);
  check("n_bad", (long)a.n_bad, 1L);
  check("n_crc", (long)a.n_crc, 1L);
  check("坏包一个样本都不进 ring", (long)audio_ring_level(&r), 0L);

  /* 紧跟着一包好的：必须收得下来（坏包不能把后续字节带偏） */
  pat_fill(want, 2U);
  (void)audio_build_packet(want, 2U, pkt2);
  ok = 0L;
  for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
    if (audio_rx_byte(&a, pkt2[i]) == AUDIO_EV_PACKET) {
      ok++;
    }
  }
  check("后面好包照收", ok, 1L);
  check("ring level = 256", (long)audio_ring_level(&r), 256L);
  check("n_ok = 1", (long)a.n_ok, 1L);
}

/* ---------------------------------------------------------------- T7 */
static void t7_len_bad(void)
{
  static audio_ring_t r;
  static audio_rx_t   a;
  static uint8_t      pkt[AUDIO_PKT_BYTES];
  static uint8_t      want[AUDIO_SAMPLES];
  long                bad = 0L;
  long                ok  = 0L;
  uint16_t            i;

  printf("\n[T7] 音频包：LEN != 256 -> 立刻判坏，并在有限字节内重新对上包头\n");
  audio_ring_init(&r);
  audio_rx_init(&a, &r);

  pat_fill(want, 5U);
  (void)audio_build_packet(want, 5U, pkt);
  pkt[2] = 0x00U;                          /* LEN = 0 */
  pkt[3] = 0x00U;
  bad = 0L;
  ok  = 0L;
  for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
    audio_ev_t e = audio_rx_byte(&a, pkt[i]);

    if (e == AUDIO_EV_BAD) {
      bad++;
    }
    if (e == AUDIO_EV_PACKET) {
      ok++;
    }
  }
  check("LEN 错只报 1 次 BAD", bad, 1L);
  check("坏包不算好包", ok, 0L);
  check("n_bad", (long)a.n_bad, 1L);
  check("n_crc 还是 0（长度就先挡下了）", (long)a.n_crc, 0L);

  /* 坏 LEN 之后剩下一堆字节，再喂一包好包：必须收下来 */
  pat_fill(want, 6U);
  (void)audio_build_packet(want, 6U, pkt);
  ok = 0L;
  for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
    if (audio_rx_byte(&a, pkt[i]) == AUDIO_EV_PACKET) {
      ok++;
    }
  }
  check("换成好包后照收", ok, 1L);
  check("总共 1 好 1 坏", (long)(a.n_ok + a.n_bad), 2L);
}

/* ---------------------------------------------------------------- T8 */
static void t8_seq_gap(void)
{
  static audio_ring_t r;
  static audio_rx_t   a;
  static uint8_t      pkt[AUDIO_PKT_BYTES];
  static uint8_t      want[AUDIO_SAMPLES];
  uint8_t             seqs[5] = { 0U, 1U, 4U, 5U, 6U };
  uint8_t             k;
  uint16_t            i;

  printf("\n[T8] SEQ 只统计丢包：0,1,4,5,6 -> 丢 2 包\n");
  audio_ring_init(&r);
  audio_rx_init(&a, &r);

  for (k = 0U; k < 5U; k++) {
    pat_fill(want, seqs[k]);
    (void)audio_build_packet(want, seqs[k], pkt);
    for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
      (void)audio_rx_byte(&a, pkt[i]);
    }
  }
  check("n_ok = 5", (long)a.n_ok, 5L);
  check("n_gap = 2", (long)a.n_gap, 2L);
  check("ring 收了 5×256", (long)audio_ring_level(&r), 1280L);
}

/* ---------------------------------------------------------------- T9 */
static void t9_packet_into_full_ring(void)
{
  static audio_ring_t r;
  static audio_rx_t   a;
  static uint8_t      pkt[AUDIO_PKT_BYTES];
  static uint8_t      want[AUDIO_SAMPLES];
  static uint8_t      junk[AUDIO_RING_SIZE];
  long                ok = 0L;
  uint16_t            i;

  printf("\n[T9] ring 满时来一包：包照样算好包，丢掉的样本单独计数\n");
  audio_ring_init(&r);
  audio_rx_init(&a, &r);
  memset(junk, 0x11, sizeof(junk));
  check("先把 ring 塞满", (long)audio_ring_push(&r, junk, AUDIO_RING_SIZE), 4096L);

  pat_fill(want, 9U);
  (void)audio_build_packet(want, 9U, pkt);
  for (i = 0U; i < (uint16_t)AUDIO_PKT_BYTES; i++) {
    if (audio_rx_byte(&a, pkt[i]) == AUDIO_EV_PACKET) {
      ok++;
    }
  }
  check("包还是好包", ok, 1L);
  check("ring 没涨", (long)audio_ring_level(&r), 4096L);
  check("n_ring_drop = 256", (long)a.n_ring_drop, 256L);
}

/* ============================================================================
 * v4 新增：提示音（audio_beep_* / audio_mix_dac）
 *
 * 这几组测的东西在板子上都"看得见但说不清"：波形对不对、频率准不准、
 * 首尾有没有淡入淡出、混音会不会越界。放到 PC 上就能一条条断言。
 * ========================================================================== */

/* ---------------------------------------------------------------- T10 */
/* 1000 Hz 的相位增量正好是 2^28，也就是每个样本走 4 个表点、16 个样本一整圈。
 * 于是"中段峰值必须正好 ±512"、"每 8 个样本严格反相"、"整周期求和为 0"
 * 这三条就能把整张表钉死 —— 手抄错一个数这里就红。 */
static void t10_beep_table(void)
{
  static int16_t s[AUDIO_BEEP_SAMPLES];
  audio_beep_t   b;
  int            i;
  int            mx = 0;
  int            mn = 0;
  int            over = 0;
  int            asym = 0;
  long           dc = 0;

  printf("\n[T10] 正弦表：中段峰值 = ±%d，全程不越界，半周期反相，整周期求和 0\n",
         (int)AUDIO_BEEP_AMP);

  audio_beep_start(&b, 100000UL);          /* 1000 Hz：索引步长正好 4 */
  for (i = 0; i < (int)AUDIO_BEEP_SAMPLES; i++) {
    s[i] = audio_beep_next(&b);
  }

  for (i = (int)AUDIO_BEEP_FADE; i < (int)(AUDIO_BEEP_SAMPLES - AUDIO_BEEP_FADE); i++) {
    if (s[i] > mx) {
      mx = s[i];
    }
    if (s[i] < mn) {
      mn = s[i];
    }
  }
  check("中段最大值 = +512", (long)mx, (long)AUDIO_BEEP_AMP);
  check("中段最小值 = -512", (long)mn, -(long)AUDIO_BEEP_AMP);

  for (i = 0; i < (int)AUDIO_BEEP_SAMPLES; i++) {
    if ((s[i] > (int)AUDIO_BEEP_AMP) || (s[i] < -(int)AUDIO_BEEP_AMP)) {
      over++;
    }
  }
  check("全程没有超过 ±512 的点", (long)over, 0L);

  /* 半周期（8 个样本 = 32 个表点）= 严格反相 */
  for (i = (int)AUDIO_BEEP_FADE; i + 8 < (int)(AUDIO_BEEP_SAMPLES - AUDIO_BEEP_FADE); i++) {
    if (s[i + 8] != -s[i]) {
      asym++;
    }
  }
  check("中段每 8 个样本严格反相（表对称）", (long)asym, 0L);

  /* 中段 1440 个样本 = 90 个整周期，正弦一圈求和为 0 */
  for (i = (int)AUDIO_BEEP_FADE; i < (int)(AUDIO_BEEP_SAMPLES - AUDIO_BEEP_FADE); i++) {
    dc += s[i];
  }
  check("中段整周期求和 = 0（无直流）", dc, 0L);
}

/* ---------------------------------------------------------------- T11 */
/* 档位映射 + 相位增量 + 实测周期（数零交叉）。
 * 只查表对不对不够：相位增量写错，表再对也是别的音高。 */
static void t11_beep_freq(void)
{
  static const uint32_t want_hz_x100[4] = { 80000UL, 100000UL, 125000UL, 160000UL };
  static const long     want_per_x100[4] = { 2000L, 1600L, 1280L, 1000L };  /* 1600000/freq */
  static const char    *name[4] = {
    "档 P0 = 800 Hz", "档 P1 = 1000 Hz", "档 P2 = 1250 Hz", "档 P3 = 1600 Hz"
  };
  audio_beep_t b;
  int          g;

  printf("\n[T11] 频率档：P0..P3 映射 / 相位增量 / 数零交叉实测周期\n");

  for (g = 0; g < 4; g++) {
    check(name[g], (long)audio_beep_freq_x100((uint8_t)g), (long)want_hz_x100[g]);
  }
  check("越界档位 4 -> 默认 1000 Hz", (long)audio_beep_freq_x100(4U), 100000L);
  check("默认档常量 = 1000.00 Hz", (long)AUDIO_BEEP_HZ_X100, 100000L);
  check("phase_inc(1000 Hz) = 2^28", (long)audio_beep_phase_inc(100000UL), 268435456L);
  check("phase_inc(1250 Hz) = 5/64 × 2^32", (long)audio_beep_phase_inc(125000UL), 335544320L);

  for (g = 0; g < 4; g++) {
    int  i;
    int  first = -1;
    int  last = -1;
    int  n = 0;
    int  prev = 0;
    long per_x100;
    char label[64];

    audio_beep_start(&b, want_hz_x100[g]);
    for (i = 0; i < (int)AUDIO_BEEP_SAMPLES; i++) {
      int v = audio_beep_next(&b);

      /* 只看中段：淡入淡出会让样本贴着 0 走，容易多数/漏数一次穿越 */
      if ((i > (int)AUDIO_BEEP_FADE) &&
          (i < (int)(AUDIO_BEEP_SAMPLES - AUDIO_BEEP_FADE))) {
        if ((prev <= 0) && (v > 0)) {
          if (first < 0) {
            first = i;
          }
          last = i;
          n++;
        }
      }
      prev = v;
    }
    if (n < 2) {
      check("零交叉数量够（能算周期）", (long)n, 2L);
      continue;
    }
    per_x100 = (long)(((long)(last - first) * 100L) / (long)(n - 1));
    /* 容差 ±2（= 0.02 个样本）：整数截断 + 采样点量化 */
    (void)snprintf(label, sizeof(label), "%s 实测周期 x100（期望 %ld）",
                   name[g], want_per_x100[g]);
    check(label,
          (long)(((per_x100 - want_per_x100[g]) <= 2L) &&
                 ((want_per_x100[g] - per_x100) <= 2L)) ? 1L : 0L, 1L);
  }
}

/* ---------------------------------------------------------------- T12 */
static void t12_beep_envelope(void)
{
  static int16_t s[AUDIO_BEEP_SAMPLES];
  audio_beep_t b;
  int          i;
  int          bad = 0;
  int          peak_fade_in = 0;
  int          peak_fade_out = 0;

  printf("\n[T12] 包络：首样本 0 / 末样本 0 / 首尾各 %u 样本不超线性斜坡\n",
         (unsigned)AUDIO_BEEP_FADE);

  audio_beep_start(&b, 100000UL);
  for (i = 0; i < (int)AUDIO_BEEP_SAMPLES; i++) {
    s[i] = audio_beep_next(&b);
  }

  check("样本 0 = 0（起播不跳变）", (long)s[0], 0L);
  check("样本 1599 = 0（淡出到底）", (long)s[AUDIO_BEEP_SAMPLES - 1U], 0L);

  for (i = 0; i < (int)AUDIO_BEEP_FADE; i++) {
    long bound = ((long)AUDIO_BEEP_AMP * (long)(i + 1)) / (long)(AUDIO_BEEP_FADE - 1U) + 1L;

    if ((s[i] > bound) || (s[i] < -bound)) {
      bad++;
    }
    if ((s[i] > peak_fade_in) || (-s[i] > peak_fade_in)) {
      peak_fade_in = (s[i] > 0) ? s[i] : -s[i];
    }
  }
  check("淡入 80 样本：|x| 始终不超过线性斜坡", (long)bad, 0L);
  check("淡入段确实有声音（不是静音）", (long)(peak_fade_in > 100 ? 1 : 0), 1L);

  bad = 0;
  for (i = (int)AUDIO_BEEP_SAMPLES - (int)AUDIO_BEEP_FADE; i < (int)AUDIO_BEEP_SAMPLES; i++) {
    long bound = ((long)AUDIO_BEEP_AMP * (long)((int)AUDIO_BEEP_SAMPLES - 1 - i)) /
                 (long)(AUDIO_BEEP_FADE - 1U) + 1L;

    if ((s[i] > bound) || (s[i] < -bound)) {
      bad++;
    }
    if ((s[i] > peak_fade_out) || (-s[i] > peak_fade_out)) {
      peak_fade_out = (s[i] > 0) ? s[i] : -s[i];
    }
  }
  check("淡出 80 样本：|x| 始终不超过线性斜坡", (long)bad, 0L);
  check("淡出段确实有声音（不是突然静音）", (long)(peak_fade_out > 100 ? 1 : 0), 1L);
}

/* ---------------------------------------------------------------- T13 */
static void t13_beep_length(void)
{
  audio_beep_t b;
  int          n = 0;
  int          i;
  int          always_zero = 1;

  printf("\n[T13] 长度：正好 %u 个样本（= %u ms @ %u Hz），走完返回 0\n",
         (unsigned)AUDIO_BEEP_SAMPLES, (unsigned)AUDIO_BEEP_MS,
         (unsigned)AUDIO_SAMPLE_HZ);

  check("常量自洽：16000 × 100 ms = 1600 样本",
        (long)((AUDIO_SAMPLE_HZ / 1000U) * AUDIO_BEEP_MS), 1600L);

  audio_beep_start(&b, 100000UL);
  while (audio_beep_active(&b) != 0U) {
    (void)audio_beep_next(&b);
    n++;
    if (n > 100000) {
      break;                       /* 死循环保险：参数写错时别把测试挂住 */
    }
  }
  check("走完正好 1600 个样本", (long)n, 1600L);
  check("走完 active = 0", (long)audio_beep_active(&b), 0L);
  check("再调一次 next 返回 0", (long)audio_beep_next(&b), 0L);
  for (i = 0; i < 200; i++) {
    if (audio_beep_next(&b) != 0) {
      always_zero = 0;
    }
  }
  check("之后 200 次调用恒为 0（不会自己再响）", (long)always_zero, 1L);
}

/* ---------------------------------------------------------------- T14 */
static void t14_beep_restart_stop(void)
{
  audio_beep_t b;
  audio_beep_t c;
  int          i;
  int          same = 1;

  printf("\n[T14] 重播从头（不排队堆积）/ stop() 立刻闭嘴（A0 用）\n");

  audio_beep_start(&b, 100000UL);
  for (i = 0; i < 700; i++) {
    (void)audio_beep_next(&b);
  }
  check("走 700 个样本后仍在响", (long)audio_beep_active(&b), 1L);

  audio_beep_start(&b, 100000UL);    /* 半路又来一条 P：从头重来 */
  check("重播后第一个样本又是 0", (long)audio_beep_next(&b), 0L);
  check("重播后 active 仍为 1", (long)audio_beep_active(&b), 1L);

  audio_beep_start(&b, 100000UL);
  audio_beep_start(&c, 100000UL);
  for (i = 0; i < (int)AUDIO_BEEP_SAMPLES; i++) {
    int va = audio_beep_next(&b);
    int vc = audio_beep_next(&c);

    if (va != vc) {
      same = 0;
    }
  }
  check("重播波形与全新启动逐样本一致", (long)same, 1L);
  check("两路都走完后 active = 0",
        (long)((audio_beep_active(&b) == 0U) && (audio_beep_active(&c) == 0U)), 1L);

  audio_beep_start(&b, 100000UL);
  for (i = 0; i < 300; i++) {
    (void)audio_beep_next(&b);
  }
  audio_beep_stop(&b);               /* A0：掐断 */
  check("stop() 后 active = 0", (long)audio_beep_active(&b), 0L);
  check("stop() 后 next = 0", (long)audio_beep_next(&b), 0L);

  audio_beep_init(&b);               /* 上电初值：什么都没起 */
  check("init() 后 active = 0", (long)audio_beep_active(&b), 0L);
  check("init() 后 next = 0", (long)audio_beep_next(&b), 0L);
}

/* ---------------------------------------------------------------- T15 */
static void t15_mix_saturate(void)
{
  long bad = 0;
  int  base;
  int  ofs;

  printf("\n[T15] 混合饱和：12 位 DAC 值 + 偏移，结果必须始终夹在 0..4095\n");

  check("mix(2048, 0) = 2048", (long)audio_mix_dac(2048U, 0), 2048L);
  check("mix(2048, +512) = 2560（中点 + 满幅提示音）",
        (long)audio_mix_dac(2048U, 512), 2560L);
  check("mix(4095, +512) 上饱和 = 4095", (long)audio_mix_dac(4095U, 512), 4095L);
  check("mix(0, -512) 下饱和 = 0", (long)audio_mix_dac(0U, -512), 0L);
  check("mix(4095, -512) = 3583", (long)audio_mix_dac(4095U, -512), 3583L);
  check("mix(0, -32768) = 0", (long)audio_mix_dac(0U, -32768), 0L);
  check("mix(4095, +32767) = 4095", (long)audio_mix_dac(4095U, 32767), 4095L);

  for (base = 0; base <= 4095; base++) {
    for (ofs = -512; ofs <= 512; ofs++) {
      long got  = (long)audio_mix_dac((uint16_t)base, (int16_t)ofs);
      long want = (long)base + (long)ofs;

      if (want < 0) {
        want = 0;
      }
      if (want > (long)AUDIO_DAC_MAX) {
        want = (long)AUDIO_DAC_MAX;
      }
      if (got != want) {
        bad++;
      }
    }
  }
  check("4096 × 1025 种组合 = 夹紧后的和（不越界、不回绕）", bad, 0L);
}

/* ---------------------------------------------------------------- T16 */
/* dac_fill() 的等价逻辑。app.c 那一份带 HAL、不能在这里 include，所以照着抄一份：
 *   取 n 个样本 → <<4 → 不够补中点 0x800 → 提示音饱和相加。
 * 两边行为必须一致，这一组测的就是"混合之后音频还在、电平不越界"。 */
#define FILL_HALF 512U              /* = app.c 的 APP_AUD_DMA_HALF */

static void fill_like_dac(uint16_t *dst, const uint8_t *src, uint16_t n, audio_beep_t *b)
{
  uint16_t i = 0U;

  for (; i < n; i++) {
    dst[i] = (uint16_t)((uint16_t)src[i] << 4);       /* 8 bit → 12 bit，同 APP_AUD_DAC_SHIFT */
  }
  for (; i < FILL_HALF; i++) {
    dst[i] = 0x800U;                                  /* AUDIO_MID_DAC */
  }
  if (audio_beep_active(b) != 0U) {
    for (i = 0U; i < FILL_HALF; i++) {
      dst[i] = audio_mix_dac(dst[i], audio_beep_next(b));
    }
  }
}

static void t16_fill_like_dac(void)
{
  static uint16_t out[FILL_HALF];
  static uint8_t  src[FILL_HALF];
  audio_beep_t    b;
  int             i;
  int             k;
  int             over  = 0;
  int             under = 0;
  int             mx    = 0;
  int             mn    = 4095;
  int             same  = 1;

  printf("\n[T16] dac_fill 等价逻辑：混合后不越界，音频不被覆盖\n");

  /* --- A：音频全中点（= 音频没在放、只有提示音）--- */
  memset(src, 0x80, sizeof(src));
  audio_beep_start(&b, 100000UL);
  for (k = 0; k < 3; k++) {                 /* 前两次跳过淡入，量第三次（中段） */
    fill_like_dac(out, src, FILL_HALF, &b);
  }
  for (i = 0; i < (int)FILL_HALF; i++) {
    if (out[i] > 4095U) {
      over++;
    }
    if (out[i] > (uint16_t)mx) {
      mx = out[i];
    }
    if (out[i] < (uint16_t)mn) {
      mn = out[i];
    }
    if ((out[i] > (0x800U + AUDIO_BEEP_AMP)) || (out[i] < (0x800U - AUDIO_BEEP_AMP))) {
      under++;
    }
  }
  check("中点 + 提示音：全部落在 2048±512 内", (long)under, 0L);
  check("中点 + 提示音：峰峰值 > 600（确实有声）", (long)((mx - mn) > 600 ? 1 : 0), 1L);
  check("中点 + 提示音：最大 = 2560", (long)mx, 2560L);

  /* --- B：音频满幅 0xFF（DAC 4080）+ 提示音 → 必须饱和，不能回绕 --- */
  memset(src, 0xFF, sizeof(src));
  audio_beep_start(&b, 100000UL);
  for (k = 0; k < 3; k++) {
    fill_like_dac(out, src, FILL_HALF, &b);
  }
  over = 0;
  for (i = 0; i < (int)FILL_HALF; i++) {
    if (out[i] > (uint16_t)AUDIO_DAC_MAX) {
      over++;
    }
  }
  check("满幅音频 + 提示音：一个都不超 4095（削顶但不回绕）", (long)over, 0L);

  /* --- C：音频全 0x00 → 下边界同样夹住 --- */
  memset(src, 0x00, sizeof(src));
  audio_beep_start(&b, 100000UL);
  for (k = 0; k < 3; k++) {
    fill_like_dac(out, src, FILL_HALF, &b);
  }
  over = 0;
  for (i = 0; i < (int)FILL_HALF; i++) {
    if (out[i] > AUDIO_BEEP_AMP) {          /* 0 + 512 = 512 是上限 */
      over++;
    }
  }
  check("0 电平音频 + 提示音：不越下界、不超过 +512", (long)over, 0L);

  /* --- D：提示音播完之后再填，音频必须逐样本原样保留 --- */
  for (i = 0; i < (int)FILL_HALF; i++) {
    src[i] = (uint8_t)(0xA0U + (uint8_t)(i & 0x1FU));
  }
  while (audio_beep_active(&b) != 0U) {     /* 把提示音放完 */
    fill_like_dac(out, src, FILL_HALF, &b);
  }
  fill_like_dac(out, src, FILL_HALF, &b);   /* 这一半不再混合 */
  for (i = 0; i < (int)FILL_HALF; i++) {
    if (out[i] != (uint16_t)((uint16_t)src[i] << 4)) {
      same = 0;
    }
  }
  check("提示音结束后：音频逐样本 = sample<<4（没被改）", (long)same, 1L);
}

int main(void)
{
  printf("===== audio.c 单元测试（电脑端，无 HAL）=====\n");
  t1_crc_golden();
  t2_ring_basic();
  t3_ring_full();
  t4_ring_model();
  t5_packet_ok();
  t6_crc_bad();
  t7_len_bad();
  t8_seq_gap();
  t9_packet_into_full_ring();
  t10_beep_table();
  t11_beep_freq();
  t12_beep_envelope();
  t13_beep_length();
  t14_beep_restart_stop();
  t15_mix_saturate();
  t16_fill_like_dac();

  printf("\n=================================================\n");
  printf("  PASS %d 个 / FAIL %d 个\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
