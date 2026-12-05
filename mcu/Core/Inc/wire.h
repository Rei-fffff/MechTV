/* ============================================================================
 * wire.h —— 同一根串口上的三路解复用（纯逻辑）
 *
 * 【结论】一根线上混着三样东西：图像帧 AA 55（608 B）、音频包 AA 56（263 B）、
 *         可打印 ASCII 文本命令行（\n 结尾）。wire 只干一件事 —— 看 AA 后面那个
 *         字节是谁，然后把这一包剩下的字节【只】喂给对应的解析器。
 *
 * 【为什么需要它】proto_rx_byte() 自己会找 AA 55、也会解析文本行，但它不认识
 *   AA 56。把音频包原样喂进去，那 259 个样本字节会被当成"半截帧头 + 文本垃圾"，
 *   每包记一次坏帧，还会把正在收的图像帧打断。反过来音频解析器也不认识
 *   600 字节的位平面。所以必须在最前面按包头分流。
 *
 * 【分流规则】state 只有 4 个：
 *   WI_HUNT : 找 AA。不是 AA 的字节一律交给 proto（文本行就是这样过去的）。
 *   WI_TAG  : AA 后面那个字节定归属：
 *               0x55 -> 图像：AA 和 55 都喂给 proto（它自己进 PS_LEN0），
 *                       之后这一包每个字节都只喂 proto；
 *               0x56 -> 音频：AA 和 56 都喂给 audio_rx，之后只喂 audio_rx；
 *               其它 -> 这个 AA 是噪声（也可能来自文本行里的一个 0xAA）：
 *                       把 AA 原样喂给 proto 让它按自己的规则重同步
 *                       （proto 在 PS_AA 收到该字节会 n_resync++ 再当文本处理），
 *                       然后回到 WI_HUNT。
 *   WI_IMG  : 一直喂 proto，直到它自己报 FRAME 或 BAD。
 *   WI_AUD  : 一直喂 audio_rx，直到它自己报 PACKET 或 BAD。
 *
 * 【为什么包尾由解析器说了算】截断（丢字节）时，用一个 608/263 的计数器会把
 *   后面好包的字节当成本包的尾巴，越错越远；而 proto 一定会在 ≤606 字节、
 *   audio_rx 一定会在 ≤261 字节内给出 FRAME/BAD（长度或 CRC 挡着），于是
 *   "判坏即回 WI_HUNT"天然把自愈距离锁在 606 字节以内。包尾不用我们猜。
 *
 * 【为什么不改 proto.c】proto 的语义（含"二进制垃圾弄脏整行"那条防误触发的
 *   规则）是既有约定，动它等于动成像链路。wire 只在外面做分流，一个字节都不改写。
 * ========================================================================== */
#ifndef __WIRE_H
#define __WIRE_H

#include <stdint.h>

#include "audio.h"
#include "proto.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
  WIRE_EV_NONE = 0,    /* 继续喂 */
  WIRE_EV_FRAME,       /* 图像帧收全（wire->proto->dst 里有 600 B） */
  WIRE_EV_BAD,         /* 图像帧判坏（长度/格式/CRC） */
  WIRE_EV_TEXT,        /* 文本命令（wire->proto->txt，已补 '\0'） */
  WIRE_EV_AUDIO,       /* 音频包收全且 CRC 通过（样本已进 ring） */
  WIRE_EV_AUDIO_BAD    /* 音频包判坏（长度/CRC） */
} wire_ev_t;

enum {
  WI_HUNT = 0,
  WI_TAG,
  WI_IMG,
  WI_AUD
};

typedef struct {
  proto_rx_t *proto;      /* 图像 + 文本，调用方持有（app.c 的 s_rx） */
  audio_rx_t *audio;      /* 音频，调用方持有（app.c 的 s_audio） */

  uint8_t  state;

  /* 分流计数：出问题时能一眼看出字节都跑到谁那儿去了 */
  uint32_t n_img;         /* 交给图像解析器的字节数 */
  uint32_t n_aud;         /* 交给音频解析器的字节数 */
  uint32_t n_txt;         /* 在 HUNT 里直接交给 proto 的字节数（多数是文本） */
  uint32_t n_tag_bad;     /* AA 后面既不是 55 也不是 56 的次数 */
} wire_t;

void      wire_init(wire_t *w, proto_rx_t *proto, audio_rx_t *audio);
/* 只把分流状态打回找 AA：两个解析器自己不动。
 * 用途：改波特率之后，线上那半个包已经没意义了。 */
void      wire_reset(wire_t *w);
wire_ev_t wire_feed(wire_t *w, uint8_t b);

#ifdef __cplusplus
}
#endif

#endif /* __WIRE_H */
