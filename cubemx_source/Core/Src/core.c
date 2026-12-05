
 /* core.c —— 纯逻辑内核的实现。模块边界、单位约定、哪些函数还活着，都写在 core.h
  * 顶部的头注释里；这里只在必要处解释"为什么是这个数 / 这个顺序"。 */
#include "core.h"

/*  1. 时序换算  */

uint32_t core_rpm_to_t_us(uint32_t rpm)
{
  if (rpm == 0U) {
    return CORE_T_US_MAX;
  }
  return 60000000UL / rpm;          /* 60 s / 每分转数 */
}

uint32_t core_t_us_to_arr(uint32_t t_us)
{
  return core_t_us_to_arr_n(t_us, 400U);   /* 25 列（400 槽/圈）的等价写法 */
}

uint32_t core_t_us_to_arr_n(uint32_t t_us, uint32_t slots)
{
  uint32_t t = t_us;

  if (slots == 0U) { slots = 400U; }

  if (t < CORE_T_US_MIN) { t = CORE_T_US_MIN; }
  if (t > CORE_T_US_MAX) { t = CORE_T_US_MAX; }

  /* 每槽计数 = (T/slots) × 168MHz ⇒ ARR = (T×168 + slots/2)/slots − 1
   * 400 槽时化简为 0.42·T；800 槽时是 0.21·T。
   * T 最大 80000、×168 = 13 440 000，32 位安全。 */
  return ((t * 168UL) + (slots / 2U)) / slots - 1UL;
}

uint32_t core_t_us_to_fps_x10(uint32_t t_us)
{
  if (t_us == 0U) {
    return 0U;
  }
  return 10000000UL / t_us;         /* (1e6/t) * 10 */
}

/*  2. 亮度换算  */

uint32_t core_permil_to_ccr(uint32_t permil, uint32_t arr)
{
  uint32_t per = arr + 1UL;

  if (permil > 1000UL) { permil = 1000UL; }
  /* per <= 42000, permil <= 1000 -> 4.2e7，32 位安全 */
  return (per * permil) / 1000UL;
}

uint32_t core_level15_to_ccr(uint32_t level15, uint32_t arr)
{
  uint32_t per = arr + 1UL;

  if (level15 > 15UL) { level15 = 15UL; }
  return (per * level15) / 15UL;
}

/*  3. 八色预设  */

const uint8_t core_pal8[CORE_COLOR_NUM][3] = {
  {  0U,  0U,  0U },   /* 0 黑 */
  { 15U,  0U,  0U },   /* 1 红 */
  {  0U, 15U,  0U },   /* 2 绿 */
  {  0U,  0U, 15U },   /* 3 蓝 */
  { 15U, 15U,  0U },   /* 4 黄 */
  {  0U, 15U, 15U },   /* 5 青 */
  { 15U,  0U, 15U },   /* 6 品红 */
  { 15U, 15U, 15U }    /* 7 白 */
};

/*  4. 电机制式  */

static const core_mot_cfg_t s_mot[CORE_MOT_MODE_NUM] = {
  /* A: 84 MHz / 4200 = 20 kHz，低电平占空比，CCR 0 = 恒高 = 停（app.c 的上电默认） */
  {  0U,   4199UL, 0U,    0UL,  4200UL, "A 20kHz-duty(low=run)"  },
  /* B: 84 MHz / 42000 = 2 kHz，同上，只是频率低一档 */
  {  0U,  41999UL, 0U,    0UL, 42000UL, "B 2kHz-duty(low=run)"   },
  /* C: 84 MHz / 84 / 20000 = 50 Hz 舵机，1.0 ms 停 / 2.0 ms 全速 */
  { 83U,  19999UL, 1U, 1000UL,  2000UL, "C 50Hz-servo(1-2ms)"   }
};

const core_mot_cfg_t *core_mot_cfg(uint8_t mode)
{
  if (mode >= CORE_MOT_MODE_NUM) { mode = 0U; }
  return &s_mot[mode];
}

uint32_t core_mot_permil_to_ccr(uint8_t mode, uint32_t permil)
{
  const core_mot_cfg_t *c;

  if (mode >= CORE_MOT_MODE_NUM) { mode = 0U; }
  c = &s_mot[mode];

  if (permil > 1000UL) { permil = 1000UL; }

  if (c->ocpol_high != 0U) {
    /* 舵机：1000 us + permil * 1 us */
    return c->ccr_stop + permil;
  }
  return ((c->arr + 1UL) * permil) / 1000UL;
}

/*  4b. 电机"解锁 + 斜坡"最小实现 —— 【固件不用，仅测试，见 core.h §4b】  */

void core_mot_init(core_mot_t *m, uint8_t mode, uint32_t arm_ms, uint32_t slew_pm_s)
{
  m->mode      = (mode < CORE_MOT_MODE_NUM) ? mode : 0U;
  m->state     = (uint8_t)CORE_MOT_IDLE;
  m->arm_ms    = arm_ms;
  m->slew_pm_s = slew_pm_s;
  m->pm_max    = CORE_MOT_PM_MAX;
  m->target_pm = 0U;
  m->actual_pm = 0U;
  m->acc       = 0U;
  m->t_arm_ms  = 0U;
  m->t_slew_ms = 0U;
  m->set_cnt   = 0U;
  m->rej_cnt   = 0U;
}

void core_mot_arm(core_mot_t *m, uint32_t now_ms)
{
  m->state     = (uint8_t)CORE_MOT_ARM;
  m->target_pm = 0U;
  m->actual_pm = 0U;
  m->acc       = 0U;
  m->t_arm_ms  = now_ms;
  m->t_slew_ms = now_ms;
}

void core_mot_stop(core_mot_t *m)
{
  m->state     = (uint8_t)CORE_MOT_IDLE;
  m->target_pm = 0U;
  m->actual_pm = 0U;
  m->acc       = 0U;
}

uint8_t core_mot_set_target(core_mot_t *m, uint32_t permil)
{
  if (m->state != (uint8_t)CORE_MOT_READY) {
    m->target_pm = 0U;                /* 防止解锁瞬间拉油 */
    m->rej_cnt++;
    return 0U;
  }
  if (permil > m->pm_max) { permil = m->pm_max; }
  m->target_pm = permil;
  m->set_cnt++;
  return 1U;
}

uint32_t core_mot_service(core_mot_t *m, uint32_t now_ms)
{
  uint32_t dt;
  uint32_t step;
  uint32_t diff;

  if (m->state == (uint8_t)CORE_MOT_IDLE) {
    m->target_pm = 0U;
    m->actual_pm = 0U;
    m->acc       = 0U;
    return 0U;
  }

  if (m->state == (uint8_t)CORE_MOT_ARM) {
    if ((now_ms - m->t_arm_ms) < m->arm_ms) {
      m->actual_pm = 0U;              /* 保持最低油门 */
      return 0U;
    }
    m->state     = (uint8_t)CORE_MOT_READY;
    m->t_slew_ms = now_ms;
    m->acc       = 0U;
  }

  /* ---- READY：按 slew_pm_s 向 target 线性爬 ---- */
  if (m->actual_pm == m->target_pm) {
    m->acc       = 0U;
    m->t_slew_ms = now_ms;
    return m->actual_pm;
  }

  dt = now_ms - m->t_slew_ms;
  if (dt == 0U) {
    return m->actual_pm;
  }
  if (dt > CORE_MOT_SLEW_DT_MAX) { dt = CORE_MOT_SLEW_DT_MAX; }
  m->t_slew_ms = now_ms;

  if (m->slew_pm_s == 0U) {           /* 立即到位 */
    m->actual_pm = m->target_pm;
    m->acc       = 0U;
    return m->actual_pm;
  }

  /* 千分比 × 毫秒，用 acc 攒小数，避免 0.4‰/ms 这种步长被整除成 0 而卡住 */
  m->acc += m->slew_pm_s * dt;        /* ≤ 10000 × 1000 = 1e7，32 位安全 */
  step    = m->acc / 1000UL;
  m->acc  = m->acc % 1000UL;

  if (m->actual_pm < m->target_pm) {
    diff = m->target_pm - m->actual_pm;
    m->actual_pm += (diff <= step) ? diff : step;
  } else {
    diff = m->actual_pm - m->target_pm;
    m->actual_pm -= (diff <= step) ? diff : step;
  }
  return m->actual_pm;
}

const char *core_mot_state_name(uint8_t st)
{
  switch (st) {
    case (uint8_t)CORE_MOT_IDLE:  return "IDLE";
    case (uint8_t)CORE_MOT_ARM:   return "ARM";
    case (uint8_t)CORE_MOT_READY: return "READY";
    default:                      return "?";
  }
}

/*  5. 索引脉冲 / 失锁  */

uint32_t core_idx_lost_threshold_us(uint32_t t_ema_us)
{
  /* 1.4 * T + 3000 */
  return ((t_ema_us * 14UL) / 10UL) + 3000UL;
}

uint32_t core_idx_glitch_threshold_us(uint32_t t_ema_us)
{
  /* 0.6 * T */
  return (t_ema_us * 6UL) / 10UL;
}

void core_idx_init(core_idx_t *s, uint32_t t_nominal_us)
{
  if (t_nominal_us == 0U) { t_nominal_us = 50000UL; }

  s->t_ema_us    = t_nominal_us;
  s->t_last_us   = 0U;
  s->last_gap_us = 0U;
  s->seen        = 0U;
  s->lost        = 0U;
  s->recover_cnt = 0U;
  s->ok_cnt      = 0U;
  s->glitch_cnt  = 0U;
  s->lost_cnt    = 0U;
  s->mask_until_us = 0U;
  s->mask_cnt      = 0U;
}

/* EMA：alpha = 3/10 */
static uint32_t ema3(uint32_t ema, uint32_t sample)
{
  return (ema * 7UL + sample * 3UL) / 10UL;
}

core_idx_verdict_t core_idx_feed(core_idx_t *s, uint32_t now_us)
{
  uint32_t gap;

  if (s->seen == 0U) {
    s->seen      = 1U;
    s->t_last_us = now_us;
    s->ok_cnt++;
    return CORE_IDX_OK;               /* 第一个脉冲：只记时刻，当帧起点 */
  }

  gap = now_us - s->t_last_us;

  /* —— 物理下限（锁定态、失锁态都先过这一关）——
   * 比"电机最快转速"还短的间隔不可能是真正的一圈，只能是线上混进来的边沿
   * （这块板的红外输入是高阻，电机 PWM 一开就会漏进来）。
   * 丢掉它，并且【不刷新 t_last_us】：下一次真边沿仍然按上一个真边沿算间隔，
   * 于是这里丢掉一个假边沿不会把后面的 T 一起带歪。
   * 这比"相对上一个 T 的毛刺门限"更硬：失锁恢复期间 t_ema 已经不可信了，
   * 相对门限失去意义，必须有一条绝对门限兜底。 */
  if (gap < CORE_IDX_T_MIN_US) {
    s->glitch_cnt++;
    return CORE_IDX_GLITCH;
  }

  if (s->lost != 0U) {
    /* —— 失锁态 ——
     * 第 1 个脉冲：只记时刻（它到上一个好脉冲的间隔跨越了遮挡期，不能当 T）
     * 第 2 个脉冲：用它和前一个的间隔重算 T，正式恢复 */
    s->recover_cnt++;
    s->t_last_us = now_us;

    if (s->recover_cnt >= 2U) {
      s->lost        = 0U;
      s->recover_cnt = 0U;
      s->last_gap_us = gap;
      s->t_ema_us    = gap;           /* 重锁：直接用实测间隔 */
      s->ok_cnt++;
      return CORE_IDX_OK;
    }
    return CORE_IDX_LOST;
  }

  /* —— 锁定态 —— */
  if (gap < core_idx_glitch_threshold_us(s->t_ema_us)) {
    s->glitch_cnt++;
    return CORE_IDX_GLITCH;           /* 毛刺：丢弃，不动 t_last_us、不动 EMA */
  }

  if (gap > core_idx_lost_threshold_us(s->t_ema_us)) {
    s->lost        = 1U;
    s->recover_cnt = 1U;              /* 本脉冲算"失锁后第 1 个" */
    s->t_last_us   = now_us;
    s->lost_cnt++;
    return CORE_IDX_LOST;
  }

  s->t_ema_us    = ema3(s->t_ema_us, gap);
  s->last_gap_us = gap;
  s->t_last_us   = now_us;
  s->ok_cnt++;
  return CORE_IDX_OK;
}

uint8_t core_idx_timeout_lost(core_idx_t *s, uint32_t now_us)
{
  if ((s->seen == 0U) || (s->lost != 0U)) {
    return 0U;
  }
  if ((now_us - s->t_last_us) > core_idx_lost_threshold_us(s->t_ema_us)) {
    s->lost        = 1U;
    s->recover_cnt = 0U;              /* 还没见到任何脉冲 */
    s->lost_cnt++;
    return 1U;
  }
  return 0U;
}

/*  5b. 索引脉冲屏蔽（失锁注入）  */

void core_idx_mask(core_idx_t *s, uint32_t now_us, uint32_t ms)
{
  if (ms == 0U) {                     /* b0：立刻取消 */
    s->mask_until_us = 0U;
    return;
  }
  if (ms > CORE_IDX_MASK_MAX_MS) {
    ms = CORE_IDX_MASK_MAX_MS;
  }
  s->mask_until_us = now_us + (ms * 1000UL);
  if (s->mask_until_us == 0U) {
    /* 极端凑巧：终点正好落在 0，而 0 是"没屏蔽过"的哨兵值。
     * 挪到 1 µs，宁可短 1 µs，也不要把一次屏蔽悄悄变成"没发生"。 */
    s->mask_until_us = 1U;
  }
  s->mask_cnt++;
}

uint8_t core_idx_masked(const core_idx_t *s, uint32_t now_us)
{
  if (s->mask_until_us == 0U) {
    return 0U;                        /* 没屏蔽过：不能只靠差值判断，见下 */
  }
  /* 用有符号差的写法，TIM5 是 32 位 1 MHz，71 分钟翻一圈也不会算错。
   * 注意必须先挡掉 mask_until_us == 0：now_us 接近 2^32 时，
   * (int32_t)(0 - now_us) 会变成正数，把"没屏蔽"误判成"正在屏蔽"。 */
  return (uint8_t)(((int32_t)(s->mask_until_us - now_us) > 0) ? 1U : 0U);
}

/*  6. 按键消抖  */

void core_key_init(core_key_t *k)
{
  k->raw    = 0U;
  k->stable = 0U;
  k->evt    = 0U;
  k->chg_ms = 0U;
}

void core_key_scan(core_key_t *k, uint8_t raw_pressed, uint32_t now_ms)
{
  uint8_t raw = (raw_pressed != 0U) ? 1U : 0U;

  if (raw != k->raw) {
    k->raw    = raw;
    k->chg_ms = now_ms;
  }
  if (((now_ms - k->chg_ms) >= CORE_KEY_DEBOUNCE_MS) && (k->stable != k->raw)) {
    k->stable = k->raw;
    if (k->stable != 0U) {
      k->evt = 1U;
    }
  }
}

uint8_t core_key_take(core_key_t *k)
{
  uint8_t e = k->evt;
  k->evt = 0U;
  return e;
}
