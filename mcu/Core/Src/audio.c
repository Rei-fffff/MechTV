/* ============================================================================
 * audio.c —— 音频通路实现（纯逻辑，可用电脑 gcc 单独编）
 * 线缆格式、环形缓冲约定、提示音参数都在 audio.h 顶部；这里只写实现取舍。
 * ========================================================================== */
#include "audio.h"
#include "proto.h"          /* 只为了复用 proto_crc16_upd()：CRC 口径必须和图像帧一模一样 */

#include <string.h>

/* ------------------------------- 环形缓冲 -------------------------------- */

void audio_ring_init(audio_ring_t *r)
{
  memset(r->buf, 0, sizeof(r->buf));
  r->head  = 0U;
  r->tail  = 0U;
  r->n_ovf = 0U;
}

uint16_t audio_ring_push(audio_ring_t *r, const uint8_t *src, uint16_t n)
{
  uint16_t head;
  uint16_t tail;
  uint16_t space;
  uint16_t k;
  uint16_t i;
  uint16_t h;

  if ((src == NULL) || (n == 0U)) {
    return 0U;
  }
  tail  = r->tail;                            /* 消费者只改 tail，读一次就够 */
  head  = r->head;
  space = (uint16_t)(AUDIO_RING_SIZE - (uint16_t)(head - tail));
  k     = (uint16_t)((n < space) ? n : space);
  h     = (uint16_t)(head & AUDIO_RING_MASK);

  for (i = 0U; i < k; i++) {
    r->buf[h] = src[i];
    h = (uint16_t)((h + 1U) & AUDIO_RING_MASK);
  }
  r->head = (uint16_t)(head + k);
  if (k < n) {
    r->n_ovf += (uint32_t)(n - k);
  }
  return k;
}

uint16_t audio_ring_pull(audio_ring_t *r, uint8_t *dst, uint16_t n)
{
  uint16_t head;
  uint16_t tail;
  uint16_t level;
  uint16_t k;
  uint16_t i;
  uint16_t t;

  if ((dst == NULL) || (n == 0U)) {
    return 0U;
  }
  head  = r->head;                            /* 生产者只改 head，读一次就够 */
  tail  = r->tail;
  level = (uint16_t)(head - tail);
  k     = (uint16_t)((n < level) ? n : level);
  t     = (uint16_t)(tail & AUDIO_RING_MASK);

  for (i = 0U; i < k; i++) {
    dst[i] = r->buf[t];
    t = (uint16_t)((t + 1U) & AUDIO_RING_MASK);
  }
  r->tail = (uint16_t)(tail + k);             /* 全部拷完才推 tail：生产者看不到半包 */
  return k;
}

uint16_t audio_ring_level(const audio_ring_t *r)
{
  return (uint16_t)(r->head - r->tail);
}

uint32_t audio_ring_overflow(const audio_ring_t *r)
{
  return r->n_ovf;
}

void audio_ring_flush(audio_ring_t *r)
{
  r->tail = r->head;
}

/* ------------------------------- 提示音 ----------------------------------
 * 64 点正弦表，幅值 512 = DAC 满量程(4096) 的 1/4。数值 = round(512 × sin(2πk/64))。
 * 表是手抄的整数，所以 tools/pctest/audio_test.c 的 T10 专门验它（对称 / 峰值 /
 * 不越界 / 均值为零），抄错一个数 PC 上就红，不会等到示波器上才发现。
 * 64 点正弦表，幅值 512 = DAC 满量程(4096) 的 1/4。数值 = round(512 × sin(2πk/64))。
 * 表是手抄的整数，所以 tools/pctest/audio_test.c 的 T10 专门验它（对称 / 峰值 /
 * 不越界 / 均值为零），抄错一个数 PC 上就红，不会等到示波器上才发现。
 *
 * 为什么不在中断里现算 sinf()：一次 512 个样本，每个都要一次库函数调用（几十个
 * 周期的软浮点 + 可能把大段库代码拉进来），而这张表只占 128 B flash。
 * ------------------------------------------------------------------------- */
static const int16_t s_beep_sine[AUDIO_BEEP_NUM] = {
    0,   50,  100,  149,  196,  241,  284,  325,
  362,  396,  426,  452,  473,  490,  502,  510,
  512,  510,  502,  490,  473,  452,  426,  396,
  362,  325,  284,  241,  196,  149,  100,   50,
    0,  -50, -100, -149, -196, -241, -284, -325,
 -362, -396, -426, -452, -473, -490, -502, -510,
 -512, -510, -502, -490, -473, -452, -426, -396,
 -362, -325, -284, -241, -196, -149, -100,  -50
};

/* 包络满量程（Q15）与每样本步进。
 * 80 个样本的斜坡只有 79 段（0 → 满量程），32768/79 除不尽，四舍五入到 415：
 * 415 × 79 = 32785，比满量程多 0.05%，靠下面的钳位吃掉。这样中断里只需要一次
 * 加法，不需要每个样本做一次除法（512 次除法 = 中断里白烧几微秒）。 */
#define BEEP_ENV_FULL   32768L
#define BEEP_ENV_STEP   ((int32_t)((BEEP_ENV_FULL + (((int32_t)AUDIO_BEEP_FADE - 1) / 2)) \
                                   / ((int32_t)AUDIO_BEEP_FADE - 1)))

void audio_beep_init(audio_beep_t *b)
{
  b->phase     = 0U;
  b->phase_inc = 0U;
  b->env_q15   = 0;
  b->env_step  = 0;
  b->pos       = 0U;
  b->total     = (uint16_t)AUDIO_BEEP_SAMPLES;
  b->active    = 0U;
}

uint32_t audio_beep_phase_inc(uint32_t freq_x100)
{
  /* freq/16000 × 2^32，用 freq_x100 表示就是 freq_x100 × 2^32 / (16000 × 100)。
   * 64 位中间量：freq_x100 最大 160000，直接左移 32 位会溢出 32 位。
   * 这一句一次 P 命令只跑一次，不进中断循环，所以慢一点无所谓。 */
  return (uint32_t)((((uint64_t)freq_x100) << 32) /
                    ((uint64_t)AUDIO_SAMPLE_HZ * 100ULL));
}

uint32_t audio_beep_freq_x100(uint8_t gear)
{
  static const uint32_t tab[AUDIO_BEEP_GEAR_NUM] = {
    80000UL,      /* P0 = 800 Hz  */
    100000UL,     /* P1 = 1000 Hz（默认） */
    125000UL,     /* P2 = 1250 Hz */
    160000UL      /* P3 = 1600 Hz */
  };

  if (gear >= (uint8_t)AUDIO_BEEP_GEAR_NUM) {
    return AUDIO_BEEP_HZ_X100;
  }
  return tab[gear];
}

void audio_beep_start(audio_beep_t *b, uint32_t freq_x100)
{
  /* 0 Hz 和超过 Nyquist(8 kHz) 的"频率"合成出来不是音，是噪声或者直流；
   * 参数明显越界就退回默认档，别让一个手滑的命令把功放推到低频直流上。 */
  if ((freq_x100 == 0UL) || (freq_x100 > 800000UL)) {
    freq_x100 = AUDIO_BEEP_HZ_X100;
  }
  /* 先落旗再改参数：中断那边只要看到 active==0 就不会读半套参数。
   * 反过来（先改参数再立旗）中间那一个样本可能是新旧混合的相位。 */
  b->active    = 0U;
  b->phase     = 0U;
  b->phase_inc = audio_beep_phase_inc(freq_x100);
  b->env_q15   = 0;                     /* 从 0 起：第一个样本就是中点，不会"咔" */
  b->env_step  = BEEP_ENV_STEP;
  b->pos       = 0U;
  b->total     = (uint16_t)AUDIO_BEEP_SAMPLES;
  b->active    = 1U;
}

void audio_beep_stop(audio_beep_t *b)
{
  b->active = 0U;
  b->pos    = b->total;                 /* 位置也推到头：再来一次 start 才从头播 */
}

int16_t audio_beep_next(audio_beep_t *b)
{
  int32_t raw;
  int32_t v;

  if (b->active == 0U) {
    return 0;
  }
  if (b->pos >= b->total) {
    b->active = 0U;                     /* 走完：从这一次之后一律返回 0 */
    return 0;
  }

  /* 取表：相位的高 6 位就是索引（2^32 / 64 = 2^26）。 */
  raw = (int32_t)s_beep_sine[b->phase >> (32U - AUDIO_BEEP_IDX_SHIFT)];
  b->phase += b->phase_inc;             /* 32 位自然回绕 = 一个周期 */

  /* 幅度 × 包络：|raw| ≤ 512、env ≤ 32768，乘出来 ≤ 2^24，int32 装得下。 */
  v = (raw * b->env_q15) >> 15;

  b->pos++;
  if (b->pos < (uint16_t)AUDIO_BEEP_FADE) {
    b->env_q15 += b->env_step;          /* 淡入：样本 0 增益 0，第 79 个满量程 */
    if (b->env_q15 > BEEP_ENV_FULL) {
      b->env_q15 = BEEP_ENV_FULL;
    }
  } else if ((uint16_t)(b->total - b->pos) < (uint16_t)AUDIO_BEEP_FADE) {
    b->env_q15 -= b->env_step;          /* 淡出：最后一个样本正好降到 0 */
    if (b->env_q15 < 0) {
      b->env_q15 = 0;
    }
  }
  return (int16_t)v;
}

uint8_t audio_beep_active(const audio_beep_t *b)
{
  /* pos 走到 total 的那一刻就报 0：调用方（aud_check）不必再特意调一次 next()
   * 才能知道"响完了"，收尾就不会漏。 */
  return (uint8_t)(((b->active != 0U) && (b->pos < b->total)) ? 1U : 0U);
}

uint16_t audio_mix_dac(uint16_t base, int16_t ofs)
{
  int32_t v = (int32_t)base + (int32_t)ofs;    /* |base| ≤ 4095、|ofs| ≤ 32767，不溢出 */

  if (v < 0) {
    v = 0;
  } else if (v > (int32_t)AUDIO_DAC_MAX) {
    v = (int32_t)AUDIO_DAC_MAX;
  }
  return (uint16_t)v;
}

/* ---------------------------- 音频包接收状态机 ----------------------------
 * 偏移 0     1     2..3     4     5..260     261..262
 *      AA    56    LEN      SEQ   DATA       CRC16
 * CRC 覆盖 LEN..DATA（259 B），所以从 LEN0 起每个字节都往 CRC 里喂。
 * ------------------------------------------------------------------------- */
enum {
  AS_HUNT = 0,   /* 找 AA */
  AS_AA,         /* 已经吃到 AA，等 56 */
  AS_LEN0,
  AS_LEN1,
  AS_SEQ,
  AS_DATA,
  AS_CRC0,
  AS_CRC1
};

static void crc_feed(audio_rx_t *a, uint8_t b)
{
  a->crc_calc = proto_crc16_upd(a->crc_calc, &b, 1U);
}

void audio_rx_init(audio_rx_t *a, audio_ring_t *ring)
{
  memset(a, 0, sizeof(*a));
  a->ring  = ring;
  a->state = AS_HUNT;
}

audio_ev_t audio_rx_byte(audio_rx_t *a, uint8_t b)
{
  switch (a->state) {
    case AS_HUNT:
      if (b == AUDIO_MAGIC0) {
        a->state = AS_AA;
      }
      return AUDIO_EV_NONE;

    case AS_AA:
      if (b == AUDIO_MAGIC1) {
        a->state    = AS_LEN0;
        a->got      = 0U;
        a->len      = 0U;
        a->crc_n    = 0U;
        a->crc_calc = 0xFFFFU;      /* CRC 初值，从 LEN 低字节开始喂 */
        return AUDIO_EV_NONE;
      }
      if (b == AUDIO_MAGIC0) {
        return AUDIO_EV_NONE;       /* AA AA：还在等 56 */
      }
      a->state = AS_HUNT;
      return AUDIO_EV_NONE;

    case AS_LEN0:
      a->len = b;
      crc_feed(a, b);
      a->state = AS_LEN1;
      return AUDIO_EV_NONE;

    case AS_LEN1:
      a->len |= (uint16_t)((uint16_t)b << 8);
      crc_feed(a, b);
      if (a->len != AUDIO_SAMPLES) {
        /* 长度不对就别再往下吃了：多吃的字节会把后面的好包带偏。
         * 这里只丢一个坏包，从下一个 AA 56 重新来。 */
        a->n_bad++;
        a->state = AS_HUNT;
        return AUDIO_EV_BAD;
      }
      a->state = AS_SEQ;
      return AUDIO_EV_NONE;

    case AS_SEQ:
      a->seq   = b;
      a->got   = 0U;
      crc_feed(a, b);
      a->state = AS_DATA;
      return AUDIO_EV_NONE;

    case AS_DATA:
      a->samples[a->got] = b;
      a->got++;
      crc_feed(a, b);
      if (a->got >= AUDIO_SAMPLES) {
        a->state = AS_CRC0;
      }
      return AUDIO_EV_NONE;

    case AS_CRC0:
      a->crc_rx = b;
      a->crc_n  = 1U;
      a->state  = AS_CRC1;
      return AUDIO_EV_NONE;

    case AS_CRC1:
      a->crc_rx |= (uint16_t)((uint16_t)b << 8);
      a->state   = AS_HUNT;
      if (a->crc_rx != a->crc_calc) {
        a->n_bad++;
        a->n_crc++;
        return AUDIO_EV_BAD;
      }
      /* 到这里才算一包好样本：先按 SEQ 记一次丢包（只统计，不影响播放），
       * 再整包推给环形缓冲。 */
      if (a->seq_have != 0U) {
        uint8_t gap = (uint8_t)(a->seq - a->seq_last);
        if (gap > 1U) {
          a->n_gap += (uint32_t)(gap - 1U);
        }
      }
      a->seq_last = a->seq;
      a->seq_have = 1U;
      a->n_ok++;
      if (a->ring != NULL) {
        uint16_t w = audio_ring_push(a->ring, a->samples, AUDIO_SAMPLES);
        if (w < AUDIO_SAMPLES) {
          a->n_ring_drop += (uint32_t)(AUDIO_SAMPLES - w);
        }
      }
      return AUDIO_EV_PACKET;

    default:
      a->state = AS_HUNT;
      return AUDIO_EV_NONE;
  }
}

uint16_t audio_build_packet(const uint8_t *samples, uint8_t seq, uint8_t *out)
{
  uint16_t crc;

  out[0] = AUDIO_MAGIC0;
  out[1] = AUDIO_MAGIC1;
  out[2] = (uint8_t)(AUDIO_SAMPLES & 0xFFU);
  out[3] = (uint8_t)(AUDIO_SAMPLES >> 8);
  out[4] = seq;
  memcpy(&out[5], samples, AUDIO_SAMPLES);

  crc      = proto_crc16(&out[2], AUDIO_PAYLOAD_BYTES);
  out[261] = (uint8_t)(crc & 0xFFU);
  out[262] = (uint8_t)(crc >> 8);
  return (uint16_t)AUDIO_PKT_BYTES;
}
