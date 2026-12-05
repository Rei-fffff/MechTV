/* ============================================================================
 * proto.h —— 图像帧协议 + 文本命令行（纯逻辑）
 *
 * 【铁律】本文件与 proto.c 禁止出现 stm32f4xx_hal.h / main.h / 任何 CMSIS 头，
 *         只允许 <stdint.h>、<string.h>。理由和 core.c 一样：这一层要能用电脑的
 *         gcc 单独编、单独跑断言，协议算错了在电脑上就该炸，不要等到板子上。
 *         PC 端对应实现是 PC_control/host/protocol.py，两边任何改动必须同步。
 *
 * 【帧格式】
 *
 *   AA 55 | LEN(2, LE) | SEQ(1) | FMT(1) | DATA(LEN) | CRC16(2, LE)
 *     LEN   = 600 = 3 × 200（R/G/B 三个位平面）
 *     SEQ   = 0..255 循环，固件只用来统计丢帧，不参与校验
 *     FMT   = 0x01 (RGB444)
 *     CRC16 = CCITT-FALSE（poly 0x1021 / init 0xFFFF / 不反转 / 末异或 0）
 *             覆盖 LEN,SEQ,FMT,DATA 共 604 B，即从第 3 字节起，不含 AA 55
 *
 * 【DATA 的排法】400 个像素按行优先编号 i = row*25 + col：
 *   平面 0 (R)：第 j 字节的高 4 位放像素 2j，低 4 位放像素 2j+1
 *   平面 1 (G)：同上，偏移 +200      平面 2 (B)：同上，偏移 +400
 *   即：像素 i 的某通道亮度 = planes[ch*200 + i/2] 的第 (i&1 ? 低 : 高) 半字节
 *
 * 【一条线三路复用】本模块只管 AA 55 与文本行；AA 56 音频包归 audio.c，
 *   按包头分流的是 wire.c。把音频包直接喂进 proto_rx_byte() 会被当成垃圾文本。
 *
 * 【哪些是活的】固件用 proto_rx_byte()、proto_build_frame()、proto_crc16_upd()。
 *   proto_get() 固件不用（eng_load() 内联了移位），只有单测会调。
 * ========================================================================== */
#ifndef __PROTO_H
#define __PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------- 几何与长度 ------------------------------- */

/* 【横向分辨率就在这一行】改 PROTO_W 就能改列数，其余尺寸全部自动推导。
 *
 *   25 列 → 400 槽/圈，DATA 600 B，帧 608 B   ← 现状
 *   50 列 → 800 槽/圈，DATA 1200 B，帧 1208 B ← 试验值（带宽翻倍、ISR 翻倍）
 *
 * 改完必须同步的三处：
 *   ① 上位机：它读状态行的 w= 自动适配，不用手改；
 *   ② PC_control（protocol.py）如果还在用；
 *   ③ tools/pctest 里依赖几何的断言。
 *
 * 注意 ARR 也跟着变：一圈的槽数从 400 变 800，每个槽的时间减半，
 * 所以 core_t_us_to_arr_n(t, PROTO_PX) 里的系数会从 0.42·T 变成 0.21·T。
 * 这件事由 core.c 按 slots 参数自动算，不要在这里另写一个常数。 */
#define PROTO_W            25U     /* 列数（一行有多少个像素槽）。25 → 400槽/600B；50 → 800槽/1200B */
#define PROTO_H            16U     /* 行数（鼓上 16 个孔，物理固定，不要改） */

#define PROTO_PX           (PROTO_W * PROTO_H)          /* 一帧像素数 = 一圈的槽数 */
#define PROTO_LEVELS       16U     /* 每通道 16 级（4 bit） */
#define PROTO_LEVEL_MAX    15U

#define PROTO_PLANE_BYTES  (PROTO_PX / 2U)              /* 一个通道 4bit 打包后的字节数 */
#define PROTO_DATA_BYTES   (3U * PROTO_PLANE_BYTES)     /* 三个平面 */
#define PROTO_HDR_BYTES    4U      /* LEN(2) + SEQ + FMT */
#define PROTO_FRAME_BYTES  (2U + PROTO_HDR_BYTES + PROTO_DATA_BYTES + 2U)

#define PROTO_MAGIC0       0xAAU
#define PROTO_MAGIC1       0x55U
#define PROTO_FMT_RGB444   0x01U

#define PROTO_TEXT_MAX     64U     /* 命令行最长长度（超了整行丢弃） */

/* --------------------------------- CRC -----------------------------------
 * 增量式：初值传 0xFFFF，可分段喂；proto_crc16() 是一次性版本。
 * 标准校验值：proto_crc16("123456789", 9) == 0x29B1（单测锁着这一条）。 */
uint16_t proto_crc16_upd(uint16_t crc, const uint8_t *buf, uint32_t n);
uint16_t proto_crc16(const uint8_t *buf, uint32_t n);

/* ------------------------------ 位平面读写 -------------------------------- */
/* ch = 0/1/2 = R/G/B；i = 0..399；lv = 0..15。写成 static inline 让 PC 单测
 * 逐像素折腾时也能被内联掉。proto_set() 固件在用（scan.c 生成图案），
 * proto_get() 固件不用 —— eng_load() 为了省中断时间自己移位。 */
static inline uint8_t proto_get(const uint8_t *planes, uint8_t ch, uint16_t i)
{
  uint16_t j = (uint16_t)(i >> 1);
  uint8_t  b = planes[(uint16_t)((uint16_t)ch * PROTO_PLANE_BYTES) + j];

  return (uint8_t)(((i & 1U) != 0U) ? (b & 0x0FU) : ((b >> 4) & 0x0FU));
}

static inline void proto_set(uint8_t *planes, uint8_t ch, uint16_t i, uint8_t lv)
{
  uint16_t j   = (uint16_t)(i >> 1);
  uint16_t off = (uint16_t)((uint16_t)ch * PROTO_PLANE_BYTES) + j;
  uint8_t  v   = (uint8_t)(lv & 0x0FU);

  if ((i & 1U) != 0U) {
    planes[off] = (uint8_t)((planes[off] & 0xF0U) | v);
  } else {
    planes[off] = (uint8_t)((planes[off] & 0x0FU) | (uint8_t)(v << 4));
  }
}

/* ------------------------------- 收帧状态机 ------------------------------- */
typedef enum {
  PROTO_EV_NONE = 0,   /* 还没凑够，继续喂 */
  PROTO_EV_FRAME,      /* 收到一整帧且 CRC/长度/格式都对，数据在 dst 里 */
  PROTO_EV_BAD,        /* 认出一个帧头但校验不过（CRC/长度/格式），已丢 */
  PROTO_EV_TEXT        /* 收到一行文本命令，内容在 txt[] 里（已补 '\0'） */
} proto_ev_t;

typedef struct {
  uint8_t *dst;        /* 帧数据的落点（调用方给，必须有 600 B） */
  uint16_t dst_cap;    /* = 600，防越界 */

  uint8_t  state;
  uint16_t got;        /* DATA 已收字节数 */
  uint16_t len;        /* 帧头里的 LEN */
  uint8_t  hdr[PROTO_HDR_BYTES];
  uint8_t  seq;
  uint8_t  fmt;
  uint16_t crc_rx;
  uint16_t crc_calc;

  char     txt[PROTO_TEXT_MAX];
  uint8_t  txt_n;
  /* 这一行被二进制垃圾打断过。断了以后即使后面又出现可打印字符，
   * 到换行时也整行作废——否则帧数据里随手一个 's'+0x0A 就能把电机停了。 */
  uint8_t  line_dirty;

  /* 统计（只增不减，清零点在调用方） */
  uint32_t n_ok;
  uint32_t n_bad;
  uint32_t n_text;
  uint32_t n_resync;   /* 收到半个帧头就断掉、重新找 AA 55 的次数 */
} proto_rx_t;

void       proto_rx_init(proto_rx_t *p, uint8_t *dst, uint16_t cap);
proto_ev_t proto_rx_byte(proto_rx_t *p, uint8_t b);

/* 组一帧（写进 out，至少 608 B）。固件自检 x、单测、PC 端断言都用它。
 * 返回写出的字节数（= 608）。 */
uint16_t proto_build_frame(const uint8_t *planes, uint8_t seq, uint8_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __PROTO_H */
