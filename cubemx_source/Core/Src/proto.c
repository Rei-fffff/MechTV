/* ============================================================================
 * proto.c —— 图像帧协议与文本行的实现（纯逻辑，可用电脑 gcc 单独编）
 * 帧格式、CRC 口径、位平面排法都写在 proto.h 顶部；这里只解释实现里的取舍。
 * ========================================================================== */
#include "proto.h"

#include <string.h>

/* ------------------------------- CRC-16/CCITT-FALSE -----------------------
 * 半字节查表：608 字节的帧走完不到 1300 次迭代，8 kHz 中断之外跑完全无所谓。
 * 标准校验值：proto_crc16("123456789", 9) == 0x29B1（host 断言里锁死这条）。
 * ------------------------------------------------------------------------- */
static const uint16_t s_crc_half[16] = {
  0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
  0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU
};

uint16_t proto_crc16_upd(uint16_t crc, const uint8_t *buf, uint32_t n)
{
  while (n-- != 0U) {
    uint8_t b = *buf++;
    uint8_t t;

    t   = (uint8_t)(((uint8_t)(crc >> 12)) ^ (uint8_t)(b >> 4));
    crc = (uint16_t)((uint16_t)(crc << 4) ^ s_crc_half[t & 0x0FU]);
    t   = (uint8_t)(((uint8_t)(crc >> 12)) ^ (b & 0x0FU));
    crc = (uint16_t)((uint16_t)(crc << 4) ^ s_crc_half[t & 0x0FU]);
  }
  return crc;
}

uint16_t proto_crc16(const uint8_t *buf, uint32_t n)
{
  return proto_crc16_upd(0xFFFFU, buf, n);
}

/* --------------------------------- 状态机 -------------------------------- */
enum {
  PS_HUNT = 0,   /* 找 AA 55，顺便收文本命令 */
  PS_AA,         /* 已经吃到 AA */
  PS_LEN0,
  PS_LEN1,
  PS_SEQ,
  PS_FMT,
  PS_DATA,
  PS_CRC0,
  PS_CRC1
};

/* 把一个非帧字节当作文本行的一部分。
 * 只认可打印 ASCII 与 CR/LF——二进制垃圾会把半截文本一起扔掉，
 * 否则串口上随便一个噪声就能拼出一条假命令。 */
static proto_ev_t text_byte(proto_rx_t *p, uint8_t b)
{
  if (b == (uint8_t)'\n') {
    uint8_t clean = (uint8_t)((p->line_dirty == 0U) && (p->txt_n > 0U));

    p->line_dirty = 0U;
    if (clean != 0U) {
      p->txt[p->txt_n] = '\0';
      p->txt_n = 0U;
      p->n_text++;
      return PROTO_EV_TEXT;
    }
    p->txt_n = 0U;
    return PROTO_EV_NONE;
  }
  if (b == (uint8_t)'\r') {
    return PROTO_EV_NONE;
  }
  if ((b >= 0x20U) && (b < 0x7FU)) {
    if (p->txt_n < (PROTO_TEXT_MAX - 1U)) {
      p->txt[p->txt_n] = (char)b;
      p->txt_n++;
    } else {
      p->txt_n     = 0U;          /* 太长：整行作废，等下一个换行重新开始 */
      p->line_dirty = 1U;
    }
    return PROTO_EV_NONE;
  }
  /* 二进制垃圾：这一行不再可信，换行时整行丢掉 */
  p->txt_n      = 0U;
  p->line_dirty = 1U;
  return PROTO_EV_NONE;
}

void proto_rx_init(proto_rx_t *p, uint8_t *dst, uint16_t cap)
{
  memset(p, 0, sizeof(*p));
  p->dst     = dst;
  p->dst_cap = cap;
  p->state   = PS_HUNT;
}

proto_ev_t proto_rx_byte(proto_rx_t *p, uint8_t b)
{
  switch (p->state) {
    case PS_HUNT:
      if (b == PROTO_MAGIC0) {
        p->state = PS_AA;
        return PROTO_EV_NONE;
      }
      return text_byte(p, b);

    case PS_AA:
      if (b == PROTO_MAGIC1) {
        p->state = PS_LEN0;
        p->got   = 0U;
        p->txt_n = 0U;
        return PROTO_EV_NONE;
      }
      if (b == PROTO_MAGIC0) {
        return PROTO_EV_NONE;            /* AA AA：还在等 55 */
      }
      p->n_resync++;
      p->state = PS_HUNT;
      return text_byte(p, b);

    case PS_LEN0:
      p->len      = b;
      p->hdr[0]   = b;
      p->state    = PS_LEN1;
      return PROTO_EV_NONE;

    case PS_LEN1:
      p->len     |= (uint16_t)((uint16_t)b << 8);
      p->hdr[1]   = b;
      if (p->len != PROTO_DATA_BYTES) {
        p->n_bad++;
        p->state = PS_HUNT;
        return PROTO_EV_BAD;
      }
      p->state = PS_SEQ;
      return PROTO_EV_NONE;

    case PS_SEQ:
      p->seq    = b;
      p->hdr[2] = b;
      p->state  = PS_FMT;
      return PROTO_EV_NONE;

    case PS_FMT:
      p->fmt    = b;
      p->hdr[3] = b;
      if ((p->fmt != PROTO_FMT_RGB444) ||
          (p->dst == NULL) ||
          (p->dst_cap < PROTO_DATA_BYTES)) {
        p->n_bad++;
        p->state = PS_HUNT;
        return PROTO_EV_BAD;
      }
      p->got   = 0U;
      p->state = PS_DATA;
      return PROTO_EV_NONE;

    case PS_DATA:
      p->dst[p->got] = b;
      p->got++;
      if (p->got >= PROTO_DATA_BYTES) {
        p->state = PS_CRC0;
      }
      return PROTO_EV_NONE;

    case PS_CRC0:
      p->crc_rx = b;
      p->state  = PS_CRC1;
      return PROTO_EV_NONE;

    case PS_CRC1:
      p->crc_rx |= (uint16_t)((uint16_t)b << 8);
      p->state   = PS_HUNT;
      p->crc_calc = proto_crc16_upd(0xFFFFU, p->hdr, PROTO_HDR_BYTES);
      p->crc_calc = proto_crc16_upd(p->crc_calc, p->dst, PROTO_DATA_BYTES);
      if (p->crc_rx != p->crc_calc) {
        p->n_bad++;
        return PROTO_EV_BAD;
      }
      p->line_dirty = 0U;        /* 刚和一帧对上，之后的文本行重新算干净 */
      p->n_ok++;
      return PROTO_EV_FRAME;

    default:
      p->state = PS_HUNT;
      return PROTO_EV_NONE;
  }
}

uint16_t proto_build_frame(const uint8_t *planes, uint8_t seq, uint8_t *out)
{
  uint16_t crc;

  out[0] = PROTO_MAGIC0;
  out[1] = PROTO_MAGIC1;
  out[2] = (uint8_t)(PROTO_DATA_BYTES & 0xFFU);
  out[3] = (uint8_t)(PROTO_DATA_BYTES >> 8);
  out[4] = seq;
  out[5] = PROTO_FMT_RGB444;
  memcpy(&out[6], planes, PROTO_DATA_BYTES);

  crc       = proto_crc16(&out[2], PROTO_HDR_BYTES + PROTO_DATA_BYTES);
  out[PROTO_DATA_BYTES + 6U] = (uint8_t)(crc & 0xFFU);
  out[PROTO_DATA_BYTES + 7U] = (uint8_t)(crc >> 8);
  return (uint16_t)PROTO_FRAME_BYTES;
}
