/* ============================================================================
 * scan.c —— 测试图案 / 亮度表 / 电机闭环（纯逻辑，可用电脑 gcc 单独编）
 * 参数含义与设计理由在 scan.h；这里只写实现里容易看错的地方。
 * ========================================================================== */
#include "scan.h"

#include <string.h>

/* ------------------------------- 测试图案 -------------------------------- */

/* 八色表，值域 0..15：黑 红 绿 蓝 黄 青 品红 白（与 core.c 的 core_pal8 同序） */
static const uint8_t s_pal8[8][3] = {
  {  0U,  0U,  0U },
  { 15U,  0U,  0U },
  {  0U, 15U,  0U },
  {  0U,  0U, 15U },
  { 15U, 15U,  0U },
  {  0U, 15U, 15U },
  { 15U,  0U, 15U },
  { 15U, 15U, 15U }
};

const char *scan_pat_name(uint8_t pat)
{
  switch (pat) {
    case SCAN_PAT_BARS:  return "BARS8";
    case SCAN_PAT_WHITE: return "WHITE";
    case SCAN_PAT_ROW0:  return "ROW0";
    case SCAN_PAT_COL0:  return "COL0";
    case SCAN_PAT_GRAY:  return "GRAY16";
    case SCAN_PAT_CHECK: return "CHECK2";
    case SCAN_PAT_CROSS: return "CROSS";
    default:             return "?";
  }
}

void scan_pattern(uint8_t pat, uint8_t *planes)
{
  uint16_t r;
  uint16_t c;
  uint16_t i;
  uint8_t  v;

  if (planes == NULL) {
    return;
  }
  if (pat >= (uint8_t)SCAN_PAT_COUNT) {
    pat = (uint8_t)SCAN_PAT_BARS;
  }
  (void)memset(planes, 0, PROTO_DATA_BYTES);

  if (pat == (uint8_t)SCAN_PAT_WHITE) {
    /* 全 15 级：每个半字节都是 0xF，直接整片 0xFF 最快 */
    (void)memset(planes, 0xFF, PROTO_DATA_BYTES);
    return;
  }

  for (r = 0U; r < (uint16_t)SCAN_H; r++) {
    for (c = 0U; c < (uint16_t)SCAN_W; c++) {
      i = (uint16_t)(r * (uint16_t)SCAN_W + c);

      switch (pat) {
        case SCAN_PAT_BARS: {
          /* 25 列分 8 条：列 k 落在第 (c*8/25) 条 */
          uint8_t k = (uint8_t)((c * 8U) / (uint16_t)SCAN_W);
          proto_set(planes, 0U, i, s_pal8[k][0]);
          proto_set(planes, 1U, i, s_pal8[k][1]);
          proto_set(planes, 2U, i, s_pal8[k][2]);
          break;
        }
        case SCAN_PAT_ROW0:
          v = (r == 0U) ? 15U : 0U;
          proto_set(planes, 0U, i, v);
          proto_set(planes, 1U, i, v);
          proto_set(planes, 2U, i, v);
          break;
        case SCAN_PAT_COL0:
          v = (c == 0U) ? 15U : 0U;
          proto_set(planes, 0U, i, v);
          proto_set(planes, 1U, i, v);
          proto_set(planes, 2U, i, v);
          break;
        case SCAN_PAT_GRAY:
          /* 16 行正好 16 级：行号就是亮度，看得见"每级差多少" */
          v = (uint8_t)r;
          proto_set(planes, 0U, i, v);
          proto_set(planes, 1U, i, v);
          proto_set(planes, 2U, i, v);
          break;
        case SCAN_PAT_CHECK:
          v = (uint8_t)((((r / 2U) + (c / 2U)) & 1U) != 0U ? 15U : 0U);
          proto_set(planes, 0U, i, v);
          proto_set(planes, 1U, i, v);
          proto_set(planes, 2U, i, v);
          break;
        case SCAN_PAT_CROSS:
          v = ((r == (uint16_t)(SCAN_H / 2)) || (c == (uint16_t)(SCAN_W / 2))) ? 15U : 0U;
          proto_set(planes, 0U, i, v);
          proto_set(planes, 1U, i, v);
          proto_set(planes, 2U, i, v);
          break;
        default:
          break;
      }
    }
  }
}

/* -------------------------------- 亮度表 --------------------------------- */

/* 等级（0..15，已含增益与白平衡）→ CCR。极性只在这里定义一次。 */
static uint16_t level_to_ccr(uint32_t l, uint32_t per)
{
#if (SCAN_LED_CCR_INVERT != 0)
  /* 当前口径：亮度 ∝ (per − CCR)。
   * lv = 15 → CCR = 0 满亮；lv = 0 → CCR = per 全灭（硬件原因见 scan.h 亮度表小节）。 */
  return (uint16_t)(per - (per * l) / (uint32_t)PROTO_LEVEL_MAX);
#else
  /* 反面口径（只有换板/换管子到相反极性时才用）：亮度 ∝ CCR。
   * 用它会让整幅变成负片 —— 红出青、白出黑，别再当"正片"用。 */
  return (uint16_t)((per * l) / (uint32_t)PROTO_LEVEL_MAX);
#endif
}

/* 级数 → 等级。白平衡唯一生效的地方，两条硬规则的落点（理由见 scan.h）：
 *   ① lv == 0 → 恒 0（CCR = per = 全灭），系数不许抬；
 *   ② lv > 0 但算成 0 → 强制 1（保住暗部，尤其蓝 267‰ 在 lv1..3 时不至于变黑）。 */
uint16_t scan_level(uint8_t lv, uint16_t gain_x100, uint16_t wb_permil)
{
  uint32_t l;

  if (lv == 0U) {
    return 0U;                                    /* 硬规则 ① */
  }
  if (wb_permil > (uint16_t)SCAN_WB_MAX) {
    wb_permil = (uint16_t)SCAN_WB_MAX;            /* 越界钳制（W 命令已在入口钳一次） */
  }
  l = ((uint32_t)lv * (uint32_t)gain_x100) / 100UL;     /* 全局增益 */
  l = (l * (uint32_t)wb_permil) / 1000UL;                /* 每通道白平衡 */
  if (l > (uint32_t)PROTO_LEVEL_MAX) {
    l = (uint32_t)PROTO_LEVEL_MAX;
  }
  if (l == 0U) {
    l = 1U;                                       /* 硬规则 ② */
  }
  return (uint16_t)l;
}

uint16_t scan_ccr_wb(uint8_t lv, uint32_t per, uint16_t gain_x100, uint16_t wb_permil)
{
  return level_to_ccr((uint32_t)scan_level(lv, gain_x100, wb_permil), per);
}

uint16_t scan_ccr(uint8_t lv, uint32_t per, uint16_t gain_x100)
{
  uint32_t l = ((uint32_t)lv * (uint32_t)gain_x100) / 100UL;   /* 亮度增益 */

  if (l > (uint32_t)PROTO_LEVEL_MAX) {
    l = (uint32_t)PROTO_LEVEL_MAX;
  }
  return level_to_ccr(l, per);
}

void scan_lut_build(uint16_t lut[SCAN_WB_CH][SCAN_LUT_N], uint32_t per,
                    uint16_t gain_x100, const uint16_t wb[SCAN_WB_CH])
{
  uint8_t ch;
  uint8_t i;

  for (ch = 0U; ch < (uint8_t)SCAN_WB_CH; ch++) {
    for (i = 0U; i < (uint8_t)SCAN_LUT_N; i++) {
      lut[ch][i] = scan_ccr_wb(i, per, gain_x100, wb[ch]);
    }
  }
}

/* ------------------------------- 电机闭环 -------------------------------- */

/* IR 一个周期 = 鼓转一圈 = 一帧，所以帧率和周期是一对一的倒数关系。
 * 这里两处都保留整数：rpm = 60e6/T，fps×100 = 1e8/T。 */
uint16_t scan_mot_rpm(uint32_t t_us)
{
  uint32_t rpm;

  if (t_us == 0U) {
    return 0U;
  }
  rpm = 60000000UL / t_us;
  if (rpm > 65535UL) {
    rpm = 65535UL;
  }
  return (uint16_t)rpm;
}

uint32_t scan_t_us_to_fps_x100(uint32_t t_us)
{
  if (t_us == 0U) {
    return 0U;
  }
  return 100000000UL / t_us;
}

const char *scan_mot_name(uint8_t st)
{
  switch (st) {
    case (uint8_t)SCAN_MOT_IDLE:  return "IDLE";
    case (uint8_t)SCAN_MOT_ARM:   return "ARM";
    case (uint8_t)SCAN_MOT_SEEK:  return "SEEK";
    case (uint8_t)SCAN_MOT_SLOPE: return "SLOPE";
    case (uint8_t)SCAN_MOT_TRACK: return "TRACK";
    case (uint8_t)SCAN_MOT_FAULT: return "FAULT";
    default:                      return "?";
  }
}

void scan_mot_init(scan_mot_t *m)
{
  (void)memset(m, 0, sizeof(*m));
  m->st        = (uint8_t)SCAN_MOT_IDLE;
  m->dir       = 0U;       /* 低电平有效：油门 0 = CCR 0 = 恒高 = 停（见 scan.h） */
  m->up        = 1U;
  m->rpm_goal  = 0U;       /* 上电没有目标：不收到命令就不动 */
  m->rpm_t     = 0U;
  m->rpm_up_s  = (uint16_t)SCAN_MOT_RPM_UP_S;
  m->rpm_down_s = (uint16_t)SCAN_MOT_RPM_DOWN_S;
  m->kp_milli  = 300;      /* 0.30 ‰/rpm */
  m->ki_milli  = 200;      /* 0.20 ‰/(rpm·s) */
}

void scan_mot_arm(scan_mot_t *m, uint32_t now_ms)
{
  m->st         = (uint8_t)SCAN_MOT_ARM;
  m->pm         = 0U;
  m->ff         = 0U;
  m->seek_pm    = 0U;
  m->rpm_base   = 0U;
  m->rpm_now    = 0U;
  m->rpm_t      = 0U;      /* 从静止起转：喂 PI 的目标从 0 开始爬（rpm_goal 保留） */
  m->integ      = 0;
  m->i_raw      = 0;
  m->n_pulse    = 0U;
  m->n_round    = 0U;
  m->slope_step = 0U;
  m->up         = 1U;
  m->t_high     = 0U;
  m->t_arm      = now_ms;
  m->t_step     = now_ms;
  m->t_idx      = now_ms;    /* 别让超时从 0 开始算 */
  /* dir 不清零：上一次 SLOPE 已经判过的映射方向，重解锁不用再猜一遍 */
}

/* 立刻收油：安全出口（FAULT、换制式、台架扫描、S 命令）。
 * 注意这不是常规停机——常规停机走 scan_mot_coast()，按梯度减。 */
void scan_mot_stop(scan_mot_t *m)
{
  m->st         = (uint8_t)SCAN_MOT_IDLE;
  m->pm         = 0U;
  m->ff         = 0U;
  m->seek_pm    = 0U;
  m->rpm_now    = 0U;
  m->rpm_goal   = 0U;
  m->rpm_t      = 0U;
  m->integ      = 0;
  m->i_raw      = 0;
  m->n_pulse    = 0U;
  m->n_round    = 0U;
  m->slope_step = 0U;
  m->up         = 1U;
}

/* 受控减速：只把目标压到 0，剩下的交给 TRACK 按 rpm_down_s 慢慢退油门。
 * 已经在 IDLE / FAULT（本来就没油）时就直接落回 IDLE。 */
void scan_mot_coast(scan_mot_t *m)
{
  m->rpm_goal = 0U;
  if ((m->st == (uint8_t)SCAN_MOT_IDLE) || (m->st == (uint8_t)SCAN_MOT_FAULT)) {
    scan_mot_stop(m);
  }
  /* TRACK：rpm_t 会按梯度往 0 走，走到 0 才进 IDLE。
   * SEEK / SLOPE：还没形成闭环，直接在状态机里收油（见 scan_mot_step）。 */
}

/* 命令入口：只登记"要多少"，不阶跃。真正喂给 PI 的是 rpm_t。 */
void scan_mot_set_rpm(scan_mot_t *m, uint16_t rpm)
{
  m->rpm_goal = rpm;
  if (rpm != 0U) {
    m->n_retry = 0U;       /* 新命令 = 重新给满自动重来的预算 */
  }
}

void scan_mot_set_pi(scan_mot_t *m, int32_t kp_milli, int32_t ki_milli)
{
  if (kp_milli >= 0) {
    m->kp_milli = kp_milli;
  }
  if (ki_milli >= 0) {
    m->ki_milli = ki_milli;
  }
}

/* 改梯度（J<n> / j<n>，0 表示"不改这一项"） */
void scan_mot_set_slew(scan_mot_t *m, uint16_t up_s, uint16_t down_s)
{
  if (up_s != 0U) {
    m->rpm_up_s = up_s;
  }
  if (down_s != 0U) {
    m->rpm_down_s = down_s;
  }
}

/* ------------------------------- 油门斜坡 -------------------------------- */

/* 这一拍最多允许动多少 ‰（dt = 距上一拍多少 ms；基准是 SCAN_MOT_STEP_MS） */
static int32_t pm_lim(uint32_t dt)
{
  int32_t lim = (int32_t)((dt * (uint32_t)SCAN_MOT_PM_SLEW) / (uint32_t)SCAN_MOT_STEP_MS);

  return (lim < 1) ? 1 : lim;
}

/* 把油门朝 want 挪一步，最多 lim ‰ */
static uint16_t pm_move(uint16_t cur, int32_t want, int32_t lim)
{
  int32_t d = want - (int32_t)cur;

  if (d >  lim) { d =  lim; }
  if (d < -lim) { d = -lim; }
  return (uint16_t)((int32_t)cur + d);
}

/* 索引脉冲被故意屏蔽期间（失锁注入 b<ms>）：把 STALL 计时停住。
 * 只动 t_idx 一个字段 —— rpm_goal / pm / 积分一概不碰，
 * 于是屏蔽结束时油门还是屏蔽前的原值，闭环接着用原来的状态往下走。 */
void scan_mot_hold_index(scan_mot_t *m, uint32_t now_ms)
{
  m->t_idx = now_ms;
}

uint16_t scan_mot_step(scan_mot_t *m, uint32_t now_ms, uint32_t t_us, uint8_t have_idx)
{
  uint32_t dt;
  int32_t  e;
  int32_t  corr;
  int32_t  want;
  uint32_t rpm_now;

  /* 注意：这里【故意】不"任何边沿就把 t_idx 刷新一遍"。
   * 旧版这么写会把 IDX 上的毛刺也算成"转着"，于是 5 s 超时永不触发、
   * 而 PI 又因为 T 还是标称值算出误差 0 —— 电机就永远拿不到油门。
   * 现在只在 SEEK / SLOPE / TRACK 里、并且只对【被接受的】脉冲记账。 */

  switch (m->st) {
    case (uint8_t)SCAN_MOT_IDLE:
      m->pm      = 0U;
      m->rpm_t   = 0U;         /* IDLE 一定是静止的，斜坡值也归零 */
      m->integ   = 0;
      m->i_raw   = 0;
      m->seek_pm = 0U;
      return 0U;

    case (uint8_t)SCAN_MOT_ARM:
      /* 最低油门静置：驱动板要看到"油门在底"若干秒才肯自检/解锁 */
      m->pm = 0U;
      if ((now_ms - m->t_arm) >= SCAN_MOT_ARM_MS) {
        if (m->rpm_goal == 0U) {          /* 解锁途中目标被撤：回到 IDLE，别去扫 */
          scan_mot_stop(m);
          return 0U;
        }
        m->st       = (uint8_t)SCAN_MOT_SEEK;
        m->seek_pm  = 0U;
        m->up       = 1U;
        m->n_pulse  = 0U;
        m->n_round  = 0U;
        m->t_step   = now_ms;
        m->t_slew   = now_ms;
        m->t_idx    = now_ms;
      }
      return 0U;

    case (uint8_t)SCAN_MOT_SEEK:
      /* 三角波扫油门：往上扫到 1000‰，再往下扫回 0，算一个来回。
       * 判据不是"来了一个边沿"，而是 ①至少 2 个可信脉冲、②实测转速达到目标的 1/4。 */
      if (m->rpm_goal == 0U) {            /* 扫的过程中目标被撤：立刻收油 */
        scan_mot_stop(m);
        return 0U;
      }
      if ((now_ms - m->t_step) >= SCAN_MOT_STEP_MS) {
        m->t_step = now_ms;
        /* 兜底：扫到高油门还是一点反馈都没有，不许在这里长待（没有反馈时
         * 高油门=满速空转，鼓要是没装好就是白转）。 */
        if ((m->seek_pm >= 700U) && (m->n_pulse == 0U)) {
          if (m->t_high == 0U) {
            m->t_high = now_ms;
          } else if ((now_ms - m->t_high) >= SCAN_MOT_SLOW_MS) {
            m->st      = (uint8_t)SCAN_MOT_FAULT;
            m->n_fault++;
            m->t_fault = now_ms;
            m->pm      = 0U;
            m->integ   = 0;
            m->i_raw   = 0;
            m->t_high  = 0U;
            return 0U;
          }
        } else if (m->seek_pm < 700U) {
          m->t_high = 0U;
        }
        if (m->up != 0U) {
          m->seek_pm = (uint16_t)(m->seek_pm + SCAN_MOT_SEEK_PM_STEP);
          if (m->seek_pm >= SCAN_MOT_SEEK_PM_MAX) {
            m->seek_pm = SCAN_MOT_SEEK_PM_MAX;
            m->up      = 0U;
          }
        } else if (m->seek_pm > SCAN_MOT_SEEK_PM_STEP) {
          m->seek_pm = (uint16_t)(m->seek_pm - SCAN_MOT_SEEK_PM_STEP);
        } else {
          m->seek_pm = 0U;
          m->up      = 1U;
          m->t_high  = 0U;
          m->n_round++;
          if (m->n_round >= SCAN_MOT_SEEK_ROUNDS) {
            /* 三个来回都没听见一个可信脉冲：不是映射问题，是根本没接线/没上电 */
            m->st      = (uint8_t)SCAN_MOT_FAULT;
            m->n_fault++;
            m->t_fault = now_ms;
            m->pm      = 0U;
            m->integ   = 0;
            m->i_raw   = 0;
            return 0U;
          }
        }
      }
      m->pm = m->seek_pm;

      if (have_idx != 0U) {
        if (m->n_pulse < 0xFFU) {
          m->n_pulse++;
        }
        m->t_idx = now_ms;
      }
      /* 转速要"测出来的"才算：t_us == 0 表示还没有任何实测间隔。
       * 判据用 rpm_goal（命令要的那个），不能用 rpm_t —— 后者是斜坡值，
       * 从 0 起爬时 rpm_t/4 会一直是 0，等于"刚扫两下就判起转"。 */
      if ((m->n_pulse >= 2U) && (t_us != 0U) && (m->rpm_goal != 0U) &&
          ((uint32_t)scan_mot_rpm(t_us) >= ((uint32_t)m->rpm_goal / 4U))) {
        m->ff         = m->pm;                  /* 起转油门当前馈 */
        m->integ      = 0;
        m->i_raw      = 0;
        m->n_pulse    = 0U;
        m->rpm_base   = 0U;
        m->slope_step = 0U;
        m->t_step     = now_ms;
        m->t_slew     = now_ms;
        m->t_idx      = now_ms;
        m->st         = (uint8_t)SCAN_MOT_SLOPE;
      }
      return m->pm;

    case (uint8_t)SCAN_MOT_SLOPE: {
      int32_t  want_pm;
      uint32_t win;

      /* 起转以后先花一段时间判一件事：油门加大到底是变快还是变慢。
       * 这块板的 RGB 已经演过一次"实测极性和手册相反"，电机这边不赌，直接试一下；
       * autodir = 1 时若明显变慢就把映射反过去，之后 PI 的方向永远是对的。
       *
       * 两处输出都走 pm_move() 一拍拍挪，不许一拍跳 ±120‰（会抽电流）。
       * 【窗口要跟着变长】试探段挪满 DELTA 需要 DELTA×STEP/SLEW ≈ 800 ms，
       * 所以阶段 1 的窗口给到 SLOPE_MS + 800 = 1300 ms，否则转速变化不到 10%，
       * "映射方向"永远判不出来。 */

      if (m->rpm_goal == 0U) {         /* 试探途中目标被撤：直接收油 */
        scan_mot_stop(m);
        return 0U;
      }

      /* 阶段 0：油门压在 ff 上稳住，先量一个基线转速；
       * 阶段 1：把油门抬 DELTA 再量一次 —— 变慢就说明映射反了。 */
      want_pm = (m->slope_step == 0U)
                  ? (int32_t)m->ff
                  : ((int32_t)m->ff + (int32_t)SCAN_MOT_SLOPE_DELTA);
      if (want_pm > (int32_t)SCAN_MOT_SEEK_PM_MAX) { want_pm = (int32_t)SCAN_MOT_SEEK_PM_MAX; }
      if (want_pm < 0) { want_pm = 0; }

      {
        uint32_t d = now_ms - m->t_slew;

        if (d >= SCAN_MOT_STEP_MS) {
          m->t_slew = now_ms;
          m->pm     = pm_move(m->pm, want_pm, pm_lim(d));
        }
      }

      win = (m->slope_step == 0U)
              ? (uint32_t)SCAN_MOT_SLOPE_MS
              : ((uint32_t)SCAN_MOT_SLOPE_MS +
                 ((uint32_t)SCAN_MOT_SLOPE_DELTA * (uint32_t)SCAN_MOT_STEP_MS) /
                 (uint32_t)SCAN_MOT_PM_SLEW);

      if ((now_ms - m->t_step) < win) {
        return m->pm;
      }
      m->t_step = now_ms;

      if (m->slope_step == 0U) {
        m->rpm_base   = scan_mot_rpm(t_us);
        m->slope_step = 1U;
        return m->pm;
      }

      /* slope_step == 1：试探段结束，比对两个转速 */
      {
        rpm_now = (uint32_t)scan_mot_rpm(t_us);

        if ((m->autodir != 0U) && (t_us != 0U) && (m->rpm_base >= 300U) &&
            ((rpm_now + (uint32_t)(m->rpm_base / 10U)) < (uint32_t)m->rpm_base)) {
          /* 只有"明显变慢"（跌掉一成以上）才敢翻。默认 autodir=0，
           * 这段是给换电机/换驱动板时用的：极性一旦实测确认，就别让它自己猜。 */
          m->dir ^= 1U;
          m->ff = (uint16_t)(1000U - m->ff);     /* 反映射下的等效油门：输出不变 */
        }
        /* 注意：这里【不】把 pm 直接拍回 ff。
         * 旧版 `m->pm = m->ff` 是"一拍掉 120‰"，TRACK 还没接上就先抽一下电流。
         * 现在 pm 保持原值进 TRACK，由 TRACK 的斜坡把多给的那点试探量收回来。 */
        m->integ  = 0;
        m->i_raw  = 0;
        m->rpm_now = (uint16_t)rpm_now;
        m->slope_step = 2U;
        m->st         = (uint8_t)SCAN_MOT_TRACK;
        m->t_step     = now_ms;
        m->t_slew     = now_ms;
        m->t_idx      = now_ms;
        return m->pm;
      }
    }

    case (uint8_t)SCAN_MOT_TRACK: {
      /* 目标被压到 0、斜坡也走完了：这才是"真停机" */
      if ((m->rpm_goal == 0U) && (m->rpm_t == 0U)) {
        scan_mot_stop(m);
        return 0U;
      }
      /* 测量有效性：只认"能用"的测量，两种脏数据都要挡住。
       *  ① t_us == 0：这一拍没有新间隔（脉冲还没来）。拿它算出 0 rpm，误差
       *     +1200（限 +800），每圈把油门顶一下 —— 低帧率档尤其明显。
       *  ② 和上一次相比跳变 > 50%：只可能是 IDX 上混进了一个假间隔。假间隔
       *     会让转速瞬间报成两万多，闭环当场收油。鼓的转动惯量很大，20 ms 内
       *     涨跌一半以上在物理上不可能。
       * 两种情况下都【沿用上一次的值】，不刷新 m->rpm_now。 */
      {
        uint32_t rpm_raw = (uint32_t)scan_mot_rpm(t_us);
        uint32_t ref     = (uint32_t)m->rpm_now;

        if (rpm_raw != 0U) {
          uint8_t ok_half = (uint8_t)(((rpm_raw <= (ref + (ref / 2U))) &&
                                       ((rpm_raw + (rpm_raw / 2U)) >= ref)) ? 1U : 0U);

          if ((ref == 0U) || (ok_half != 0U)) {
            m->rpm_now = (uint16_t)rpm_raw;
          }
        }
      }
      rpm_now = (uint32_t)m->rpm_now;

      if (have_idx != 0U) {
        m->t_idx = now_ms;
      }
      /* 一段时间没有可信脉冲。
       * 还在等速度 → 退回 SEEK 从当前油门接着找；
       * 已经在收油（目标 0）→ 直接停，绝不能又去找起转点。 */
      if ((now_ms - m->t_idx) > SCAN_MOT_STALL_MS) {
        if (m->rpm_goal == 0U) {
          scan_mot_stop(m);
          return 0U;
        }
        m->st      = (uint8_t)SCAN_MOT_SEEK;
        m->seek_pm = m->pm;
        m->up      = 1U;
        m->integ   = 0;
        m->i_raw   = 0;
        m->n_pulse = 0U;
        m->n_round = 0U;
        m->t_step  = now_ms;
        m->t_idx   = now_ms;
        return m->pm;
      }
      if ((now_ms - m->t_step) < SCAN_MOT_STEP_MS) {
        return m->pm;
      }

      dt = now_ms - m->t_step;
      if (dt > 100U) {
        dt = 100U;                               /* 主循环卡顿过：这一拍别冲太多 */
      }
      m->t_step = now_ms;
      m->n_track++;

      /* ---- 目标转速梯度：rpm_t 朝 rpm_goal 走一步 ----
       * 升/降各用一个速率；这样切帧率时 PI 看到的误差只有斜坡滞后量。 */
      if (m->rpm_t != m->rpm_goal) {
        uint32_t rate = (m->rpm_goal > m->rpm_t) ? (uint32_t)m->rpm_up_s
                                                 : (uint32_t)m->rpm_down_s;
        uint32_t step = (rate * dt) / 1000U;

        if (step == 0U) {
          step = 1U;                             /* 再慢的梯度也得动，别卡死 */
        }
        if (m->rpm_t < m->rpm_goal) {
          uint32_t d = (uint32_t)(m->rpm_goal - m->rpm_t);

          m->rpm_t = (uint16_t)((d <= step) ? m->rpm_goal : ((uint32_t)m->rpm_t + step));
        } else {
          uint32_t d = (uint32_t)(m->rpm_t - m->rpm_goal);

          m->rpm_t = (uint16_t)((d <= step) ? m->rpm_goal : ((uint32_t)m->rpm_t - step));
        }
      }

      e = (int32_t)m->rpm_t - (int32_t)rpm_now;  /* 正 = 转慢了 = 该加油门 */
      if (e >  (int32_t)SCAN_MOT_E_MAX) { e =  (int32_t)SCAN_MOT_E_MAX; }
      if (e < -(int32_t)SCAN_MOT_E_MAX) { e = -(int32_t)SCAN_MOT_E_MAX; }

      corr = (m->kp_milli * e) / 1000;

      /* 积分增量 = ki[‰/(rpm·s)] × e[rpm] × dt[s]
       *           = (ki_milli/1000) × e × (dt/1000)  [‰]
       * 为了不被整除吃掉，先按 ‰×1e6 的原始单位累加（i_raw），显示时再折成 ‰。
       * 直接 += ki*e*dt/1000 有两个坑：一是量纲放大 1000 倍（一拍顶到限幅、油门
       * 来回蹦），二是修好量纲后会被整除成 0（每次只有 0.8‰），积分永远起不来。 */
      {
        /* ---- 积分抗饱和 ----
         * 只在 ±INTEG_MAX 处夹、却不看输出限幅是不够的：目标一变大，误差一直是
         * 正的，积分就一路攒到 +700‰，就算转速已经超了也要好几百毫秒才退回来 ——
         * 这正是"切帧率电流冲一下"的另一半原因。
         * 现在把积分夹在"加上它之后 want 刚好不越界"的范围里：
         *   want = ff + corr + integ ∈ [0, PM_MAX]
         * 累加用 i_raw（‰×1e6）保存小数，所以只在上限/下限处回写，不动平时的累加。 */
        int32_t base = (int32_t)m->ff + corr;
        int32_t i_hi = (int32_t)SCAN_MOT_PM_MAX - base;   /* want 顶到上限时的 integ */
        int32_t i_lo = -base;                             /* want 掉到 0 时的 integ */

        if (i_hi >  (int32_t)SCAN_MOT_INTEG_MAX) { i_hi =  (int32_t)SCAN_MOT_INTEG_MAX; }
        if (i_lo < -(int32_t)SCAN_MOT_INTEG_MAX) { i_lo = -(int32_t)SCAN_MOT_INTEG_MAX; }
        if (i_hi < 0) { i_hi = 0; }                       /* base 已经过顶：只许往下 */
        if (i_lo > 0) { i_lo = 0; }                       /* base 已经压到底：只许往上 */

        m->i_raw += m->ki_milli * e * (int32_t)dt;
        if (m->i_raw > (i_hi * 1000000)) { m->i_raw = i_hi * 1000000; }
        if (m->i_raw < (i_lo * 1000000)) { m->i_raw = i_lo * 1000000; }
        m->integ = m->i_raw / 1000000;
      }

      want = (int32_t)m->ff + corr + m->integ;
      if (want < 0) {
        want = 0;
      }
      if (want > (int32_t)SCAN_MOT_PM_MAX) {
        want = (int32_t)SCAN_MOT_PM_MAX;
      }

      /* 速率限制：无论算出来多离谱，每 20 ms 最多动 PM_SLEW ‰ */
      m->pm = pm_move(m->pm, want, pm_lim(dt));

      return m->pm;
    }

    case (uint8_t)SCAN_MOT_FAULT:
      m->pm    = 0U;
      m->integ = 0;
      m->i_raw = 0;
      /* 目标还在，就隔一会儿自己重来：台架上插好线的那一刻它就能自己起来，
       * 不用重新上电、也不用再发命令。目标 0（停机）时不重试。 */
      if ((m->rpm_goal != 0U) && (m->n_retry < SCAN_MOT_RETRY_MAX) &&
          ((uint32_t)(now_ms - m->t_fault) >= SCAN_MOT_RETRY_MS)) {
        m->n_retry++;
        m->n_round = 0U;
        scan_mot_arm(m, now_ms);
      }
      return 0U;

    default:
      m->pm    = 0U;
      m->integ = 0;
      m->i_raw = 0;
      return 0U;
  }
}
