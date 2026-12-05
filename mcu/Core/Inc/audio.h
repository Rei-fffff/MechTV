/* ============================================================================
 * audio.h —— 音频通路（纯逻辑）：环形缓冲 + 音频包接收状态机 + 提示音合成
 *
 * 【结论】这一层只做三件事：把字节流变成"一包 256 个 8-bit 样本"，把样本推进/
 *         取出一块 4096 字节的环形缓冲，合成一段 100 ms 的提示音偏移量。
 *         DAC 怎么搬、TIM6 怎么触发、提示音怎么混，都是 app.c 的事；
 *         这里一行 HAL 都没有。
 *
 * 【铁律】同 core.h / proto.h：只许 <stdint.h>、<string.h>（audio.c 另外 include
 *         proto.h 复用 proto_crc16_upd，proto.h 本身也只依赖 stdint）。
 *         理由：这一层要能在电脑上用 mingw gcc 单独编、单独跑断言。
 *
 * 【线缆格式】与上位机逐字节一致，改一处必须同步改 PC 端：
 *
 *   偏移   长度  字段
 *   0      1    0xAA
 *   1      1    0x56      <- 音频专用（图像帧是 0x55）
 *   2      2    LEN = 256（uint16 小端）
 *   4      1    SEQ（0..255 循环，只用来统计丢包，不参与校验）
 *   5    256    DATA：256 个 16 kHz 单声道 8-bit 无符号样本（0x80 = 静音中点）
 *   261    2    CRC16（uint16 小端）
 *   整包 263 字节
 *
 *   CRC16 = CCITT-FALSE（poly 0x1021 / init 0xFFFF / 不反转 / 末异或 0），
 *   覆盖第 2 字节到 DATA 末尾共 259 字节（LEN+SEQ+DATA），不含 AA 56。
 *   与图像帧同一口径，直接复用 proto_crc16_upd()，不另造一套。
 *
 * 【为什么整包收全 + CRC 过了才进环】DMA 一断音，样本就被搬走了，坏样本混进去
 *   只能听到"咔"一声而且没法补救。所以一包先在 samples[] 里攒齐，校验通过再
 *   一次性 push 进 ring —— 宁可整包丢掉（记一次坏包），也不播半包噪声。
 *
 * 【哪些是活的】audio_build_packet() 固件不用，只有单测拿它造包。
 * ========================================================================== */
#ifndef __AUDIO_H
#define __AUDIO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------- 线缆常量 -------------------------------- */
#define AUDIO_MAGIC0        0xAAU
#define AUDIO_MAGIC1        0x56U

#define AUDIO_SAMPLE_HZ     16000U          /* 播放采样率，TIM6 必须正好这个频率 */
#define AUDIO_SAMPLES       256U            /* 一包多少样本（= LEN） */
#define AUDIO_HDR_BYTES     3U              /* LEN(2) + SEQ(1) */
#define AUDIO_PAYLOAD_BYTES (AUDIO_HDR_BYTES + AUDIO_SAMPLES)   /* 259 = CRC 覆盖长度 */
#define AUDIO_PKT_BYTES     263U            /* 2 + 259 + 2 */

#define AUDIO_MID           0x80U           /* 8-bit 无符号的静音中点 */
#define AUDIO_MID_DAC       0x800U          /* 中点 << 4，给 12 位 DAC 用 */

/* ------------------------------- 环形缓冲 --------------------------------
 * 4096 字节 = 256 ms 的音频（4096 / 16 kHz），也就是 16 个整包。
 * 为什么是 256 ms：上位机走的是同一条串口（还要和图帧抢带宽），主循环还要跑
 * 电机/索引，卡一下 10~30 ms 很正常；256 ms 足够吸收，又不会让"按下 A0 → 声音停"
 * 迟得太明显。
 * 为什么必须是 2 的幂：取模变成位与，中断里省几个周期。
 * ------------------------------------------------------------------------- */
#define AUDIO_RING_SIZE     4096U
#define AUDIO_RING_MASK     (AUDIO_RING_SIZE - 1U)

/* 单生产者 / 单消费者：head 只由 push（主循环）写，tail 只由 pull（DMA 回调）
 * 写，两个都是 16 位且各自只被一方改，所以不需要关中断也不会读到撕裂的值；
 * level 用"自由增长的 head - tail"算，4096 < 65536 所以借位永远是对的。 */
typedef struct {
  uint8_t           buf[AUDIO_RING_SIZE];
  volatile uint16_t head;      /* 生产者写 */
  volatile uint16_t tail;      /* 消费者写 */
  uint32_t          n_ovf;     /* 满了丢掉的字节数（只由生产者写） */
} audio_ring_t;

void     audio_ring_init(audio_ring_t *r);
/* 写入 n 字节，返回实际写入数。放不下就丢【最新的】并累加 n_ovf：
 * 背压交给上位机——反正这一包样本本来也塞不进去，硬丢旧的只会让延迟越来越长。 */
uint16_t audio_ring_push(audio_ring_t *r, const uint8_t *src, uint16_t n);
/* 取出 n 字节，返回实际取出数（不够就有多少给多少）。 */
uint16_t audio_ring_pull(audio_ring_t *r, uint8_t *dst, uint16_t n);
uint16_t audio_ring_level(const audio_ring_t *r);
uint32_t audio_ring_overflow(const audio_ring_t *r);
/* 【调用约束】flush 写的是 tail，也就是消费者那一侧，必须关中断/pull 不会重入
 * 的时候调（app.c 里先停 DMA，再进 cs_enter() 包住）。 */
void     audio_ring_flush(audio_ring_t *r);

/* ------------------------------- 提示音 ----------------------------------
 * 【结论】一段 100 ms 的正弦，用 64 点表 + 32 位相位累加器做整数合成。输出不是
 *         DAC 值，而是"相对中点的偏移（DAC 计数，±512）"，由 app.c 的 dac_fill()
 *         饱和相加到已经取出来的音频样本上。不碰 DAC、不碰中断，所以 PC 上能测。
 *
 * 参数为什么是这几个数：
 *   · 幅度 ±512 = 满量程(4096) 的 1/4 —— 提示音是"加"在音频上的，两个都满幅就是
 *     硬削顶，削顶听起来是"炸"，比提示音听不见更糟；留 3/4 余量后绝大多数时候不削。
 *   · 100 ms = 1600 样本 —— 短到不盖住一段完整音乐，长到 800~1600 Hz 能听成"嘀"
 *     而不是"咔"；长度按样本数写死而不靠计时器，PC 上数一遍就知道对不对。
 *   · 首尾各 80 样本（5 ms）线性淡入淡出 —— 波形从 0 直接跳到中点是一次阶跃，
 *     功放那头就是"啪"；5 ms 在 16 kHz 上正好 80 个样本。
 *   · 频率用"档位"而不是直接收 Hz —— 上位机只需要 P0..P3 四个音高，映射放固件里，
 *     PC 端不用自己算相位增量。
 * ------------------------------------------------------------------------- */
#define AUDIO_BEEP_NUM        64U        /* 正弦表点数（必须是 2 的幂：索引 = 相位高位） */
#define AUDIO_BEEP_IDX_SHIFT  6U         /* 2^6 = 64：索引 = phase >> (32-6) */
#define AUDIO_BEEP_MS         100U
#define AUDIO_BEEP_SAMPLES    ((AUDIO_SAMPLE_HZ / 1000U) * AUDIO_BEEP_MS)  /* = 1600 */
#define AUDIO_BEEP_FADE       80U        /* 首尾各 5 ms 的线性包络 */
#define AUDIO_BEEP_AMP        512        /* ±512 个 DAC 计数 = 满量程(4096)的 1/4 */
#define AUDIO_BEEP_GEAR_NUM   4U         /* P0..P3 */
#define AUDIO_BEEP_HZ_X100    100000UL   /* 默认档 = 1000.00 Hz */
#define AUDIO_DAC_MAX         4095U      /* 12 位 DAC 的上限，饱和相加用 */

#if ((AUDIO_BEEP_FADE * 2U) >= AUDIO_BEEP_SAMPLES) || \
    ((1U << AUDIO_BEEP_IDX_SHIFT) != AUDIO_BEEP_NUM)
#error "提示音参数不自洽：淡入+淡出不能吃掉整段，正弦表点数必须等于 2^IDX_SHIFT"
#endif

typedef struct {
  uint32_t phase;       /* 32 位相位累加器：整个 2^32 是一个周期，溢出自动回绕 */
  uint32_t phase_inc;   /* 每样本相位增量 = freq / 16000 × 2^32 */
  int32_t  env_q15;     /* 当前包络增益，Q15（32768 = 1.0） */
  int32_t  env_step;    /* 每样本包络增量（Q15），start 时算好，中断里不做除法 */
  uint16_t pos;         /* 已经输出过的样本数 */
  uint16_t total;       /* 这一段总共多少样本（默认 AUDIO_BEEP_SAMPLES） */
  uint8_t  active;      /* 1 = 还在响；0 = 没起播 / 已播完 */
} audio_beep_t;

void     audio_beep_init(audio_beep_t *b);
/* 从头开始播：已经响到一半也是立刻重来（不排队、不叠加）—— 见 app.c 的 P 命令。 */
void     audio_beep_start(audio_beep_t *b, uint32_t freq_x100);
/* 立刻闭嘴（A0 用）：之后 next() 一律返回 0。 */
void     audio_beep_stop(audio_beep_t *b);
/* 取下一个样本的偏移（DAC 计数，±AUDIO_BEEP_AMP）；没起播 / 播完一律返回 0。 */
int16_t  audio_beep_next(audio_beep_t *b);
/* 还在响吗。pos 走到 total 的那一刻就算 0，不要求再调一次 next()。 */
uint8_t  audio_beep_active(const audio_beep_t *b);
/* 档位 → 频率×100：0=800 Hz 1=1000 Hz 2=1250 Hz 3=1600 Hz；越界给默认档。 */
uint32_t audio_beep_freq_x100(uint8_t gear);
/* 频率×100 → 相位增量。单独暴露只为了 PC 测试能直接验频率映射。 */
uint32_t audio_beep_phase_inc(uint32_t freq_x100);

/* 12 位 DAC 值 + 偏移的饱和相加：结果永远落在 0..AUDIO_DAC_MAX。
 * 单独抽成函数而不是写在 dac_fill() 的循环里，是因为"到底会不会越界"只有 PC 上
 * 能把 4096×1025 种组合全跑一遍；中断里那份循环和这里调的是同一个函数。 */
uint16_t audio_mix_dac(uint16_t base, int16_t ofs);

/* ---------------------------- 音频包接收状态机 ---------------------------- */
typedef enum {
  AUDIO_EV_NONE = 0,   /* 还没凑够，继续喂 */
  AUDIO_EV_PACKET,     /* 一包收全且 CRC 通过，样本已 push 进 ring */
  AUDIO_EV_BAD         /* 认出一个包头但长度/CRC 不过，已丢；状态机回到找 AA 56 */
} audio_ev_t;

typedef struct {
  audio_ring_t *ring;        /* 收全一包就往这里推；NULL = 只校验不落盘 */

  uint8_t  state;
  uint16_t len;              /* 包头里的 LEN */
  uint8_t  seq;
  uint16_t got;              /* DATA 已收字节数 */
  uint16_t crc_rx;
  uint16_t crc_calc;
  uint8_t  crc_n;            /* CRC 已收几个字节（0/1/2） */
  uint8_t  samples[AUDIO_SAMPLES];   /* 整包暂存：校验通过才进 ring */

  uint8_t  seq_last;
  uint8_t  seq_have;

  /* 统计（只增不减，清零点在调用方） */
  uint32_t n_ok;             /* 合法包数 */
  uint32_t n_bad;            /* 坏包数（长度错 + CRC 错） */
  uint32_t n_crc;            /* 其中 CRC 错的 */
  uint32_t n_gap;            /* 按 SEQ 推出来的丢包数（只统计，不参与校验） */
  uint32_t n_ring_drop;      /* 因为 ring 满而没塞进去的样本字节数 */
} audio_rx_t;

void       audio_rx_init(audio_rx_t *a, audio_ring_t *ring);
audio_ev_t audio_rx_byte(audio_rx_t *a, uint8_t b);

/* 组一包（写进 out，至少 263 B）。电脑端断言与固件自检都用它；返回 263。 */
uint16_t audio_build_packet(const uint8_t *samples, uint8_t seq, uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __AUDIO_H */
