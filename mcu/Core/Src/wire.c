/* ============================================================================
 * wire.c —— 三路解复用的实现（纯逻辑，可用电脑 gcc 单独编）
 * 分流规则与"为什么包尾由解析器说了算"都写在 wire.h 顶部。
 * ========================================================================== */
#include "wire.h"

/* proto 的事件 → wire 的事件。名字不同只是因为 wire 多出了音频两个事件。 */
static wire_ev_t map_proto(proto_ev_t e)
{
  switch (e) {
    case PROTO_EV_FRAME:
      return WIRE_EV_FRAME;
    case PROTO_EV_BAD:
      return WIRE_EV_BAD;
    case PROTO_EV_TEXT:
      return WIRE_EV_TEXT;
    default:
      return WIRE_EV_NONE;
  }
}

void wire_init(wire_t *w, proto_rx_t *proto, audio_rx_t *audio)
{
  w->proto     = proto;
  w->audio     = audio;
  w->state     = WI_HUNT;
  w->n_img     = 0U;
  w->n_aud     = 0U;
  w->n_txt     = 0U;
  w->n_tag_bad = 0U;
}

void wire_reset(wire_t *w)
{
  w->state = WI_HUNT;
}

wire_ev_t wire_feed(wire_t *w, uint8_t b)
{
  wire_ev_t ev;

  switch (w->state) {
    case WI_HUNT:
      /* AA 先留下不喂：它可能是帧头/包头，也可能只是文本行里的一个噪声字节。 */
      if (b == PROTO_MAGIC0) {
        w->state = WI_TAG;
        return WIRE_EV_NONE;
      }
      w->n_txt++;
      return map_proto(proto_rx_byte(w->proto, b));

    case WI_TAG:
      if (b == PROTO_MAGIC1) {
        /* AA 55：图像帧。两个头字节都喂给 proto，让它自己进 PS_LEN0——
         * 这样 wire 完全不用知道帧长/CRC，proto 的语义一个字都没改。 */
        (void)proto_rx_byte(w->proto, PROTO_MAGIC0);
        (void)proto_rx_byte(w->proto, PROTO_MAGIC1);
        w->n_img += 2U;
        w->state  = WI_IMG;
        return WIRE_EV_NONE;
      }
      if (b == AUDIO_MAGIC1) {
        /* AA 56：音频包。整包只喂 audio_rx，proto 一个字节都看不到。 */
        audio_ev_t aev;

        (void)audio_rx_byte(w->audio, AUDIO_MAGIC0);
        aev      = audio_rx_byte(w->audio, AUDIO_MAGIC1);
        w->n_aud += 2U;
        if (aev == AUDIO_EV_PACKET) {
          w->state = WI_HUNT;
          return WIRE_EV_AUDIO;
        }
        if (aev == AUDIO_EV_BAD) {
          w->state = WI_HUNT;
          return WIRE_EV_AUDIO_BAD;
        }
        w->state = WI_AUD;
        return WIRE_EV_NONE;
      }
      /* AA 后面既不是 55 也不是 56：这个 AA 是噪声（文本行里正好有个 0xAA 也会
       * 走到这里）。把它原样交给 proto —— proto 在 PS_AA 收到这个字节会
       * n_resync++ 并按文本处理，和"没有 wire"时的行为完全一致。 */
      w->n_tag_bad++;
      w->state = WI_HUNT;
      (void)proto_rx_byte(w->proto, PROTO_MAGIC0);
      if (b == PROTO_MAGIC0) {
        /* AA AA：第一个 AA 已经交给 proto，第二个继续等 55/56 */
        w->state = WI_TAG;
        return WIRE_EV_NONE;
      }
      w->n_txt++;
      return map_proto(proto_rx_byte(w->proto, b));

    case WI_IMG:
      w->n_img++;
      ev = map_proto(proto_rx_byte(w->proto, b));
      /* FRAME/BAD 之后 proto 已经回到 PS_HUNT，wire 跟着回去找下一个 AA。
       * 截断的帧由 proto 的长度/CRC 判定，最坏 606 字节内必然回到这里。 */
      if ((ev == WIRE_EV_FRAME) || (ev == WIRE_EV_BAD)) {
        w->state = WI_HUNT;
      }
      return ev;

    case WI_AUD:
      w->n_aud++;
      {
        audio_ev_t a = audio_rx_byte(w->audio, b);

        if (a == AUDIO_EV_PACKET) {
          w->state = WI_HUNT;
          return WIRE_EV_AUDIO;
        }
        if (a == AUDIO_EV_BAD) {
          /* 音频侧同样自己回到 AS_HUNT；最坏 261 字节内自愈。 */
          w->state = WI_HUNT;
          return WIRE_EV_AUDIO_BAD;
        }
      }
      return WIRE_EV_NONE;

    default:
      w->state = WI_HUNT;
      return WIRE_EV_NONE;
  }
}
