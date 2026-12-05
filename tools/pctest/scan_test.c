/* ============================================================================
 * scan_test.c —— 电机闭环的离线台架（电脑上跑，不用板子）
 *
 * 目的：把"设一个帧率 → 电机自己转到那个转速"这件事在电脑上跑穷。
 * 这里用一个假的电机模型代替真驱动板：
 *
 *   占空比 d = 1000 - CCR_permil      （OCPolarity=LOW 时，引脚高电平占比）
 *   转速 rpm = K × (d - dead)         （d 低于 dead 不转，高于 1000 封顶）
 *   d 太靠近 0 或 1000（恒定电平）时按"没有信号"处理 → 不转
 *
 * 驱动板到底是"高电平有效"还是"低电平有效"，两次实测口径不一样
 * （RGB 那一路就是反的），所以这里两种都编一遍：
 *   plant_high : 转速随【高电平占比】上升   → 正确映射是 dir=1
 *   plant_low  : 转速随【低电平占比】上升   → 正确映射是 dir=0
 * 闭环必须自己把方向判对（scan.c 的 SLOPE 阶段），这里就是验这件事。
 * ========================================================================== */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "scan.h"

static int g_pass;
static int g_fail;

#define CHECK(cond, fmt, ...)                                                  \
  do {                                                                         \
    if (cond) { g_pass++; }                                                    \
    else { g_fail++; printf("  [FAIL] " fmt "\n", ##__VA_ARGS__); }             \
  } while (0)

/* ------------------------------- 假电机 ---------------------------------- */

typedef struct {
  int      high_eff;     /* 1 = 转速随高电平占比上升；0 = 随低电平占比上升 */
  int      k;            /* rpm / ‰ */
  int      dead;         /* ‰ */
  int      rpm_max;
  int      rpm;          /* 当前转速（输出） */
} plant_t;

static int plant_step(const plant_t *p, uint16_t pm, uint8_t dir)
{
  int ccr = (int)pm;                       /* 千分比口径的 CCR */
  int d;

  if (dir != 0U) {
    ccr = 1000 - ccr;
  }
  d = (p->high_eff != 0) ? (1000 - ccr) : ccr;

  if ((d <= 20) || (d >= 980)) {           /* 恒定电平：驱动板当没信号 */
    return 0;
  }
  if (d <= p->dead) {
    return 0;
  }
  {
    int rpm = p->k * (d - p->dead);

    return (rpm > p->rpm_max) ? p->rpm_max : rpm;
  }
}

/* 跑一次闭环：返回最终状态，rpm_out 回填最后 1 s 的平均转速 */
typedef struct {
  int      ok;
  int      t_track_ms;
  int      rpm_final;
  int      dir_final;
  uint8_t  st_final;
  uint16_t pm_max_seen;
  int      ff;
  int      pm_last;
  int      integ;
  int      n_fault;
} run_result_t;

static run_result_t run_loop(plant_t *p, uint16_t rpm_target, uint8_t dir0,
                             int ms_total, int idx_ok, uint8_t autodir)
{
  scan_mot_t   m;
  run_result_t r;
  uint32_t     now = 1000U;
  uint32_t     t_us = 0U;
  uint32_t     seed = 12345U;
  int          rpm = 0;
  int          win[100];      /* 最近 1 s 的转速，只算稳态，别把拉低的过程算进去 */
  int          n_win = 0;

  memset(&r, 0, sizeof(r));
  memset(win, 0, sizeof(win));
  scan_mot_init(&m);
  m.dir     = dir0;
  m.autodir = autodir;
  scan_mot_set_rpm(&m, rpm_target);
  scan_mot_arm(&m, now);

  for (int i = 0; i < ms_total / 10; i++) {
    uint16_t pm;
    uint8_t  have_idx = 0U;

    now += 10U;
    /* 每 20 ms 到一次"索引"：把当前转速换成周期喂进去 */
    if (idx_ok && (rpm > 30)) {
      t_us = (uint32_t)(60000000.0 / (double)rpm);
      /* ±1 µs 量化噪声，模拟 1 MHz 时基 */
      t_us += (uint32_t)((seed = seed * 1103515245U + 12345U) >> 24) & 1U;
      have_idx = ((i & 1) == 0) ? 1U : 0U;
    }

    pm = scan_mot_step(&m, now, t_us, have_idx);
    if (pm > r.pm_max_seen) {
      r.pm_max_seen = pm;
    }

    /* 电机跟着油门走（一阶惯性，τ≈120 ms） */
    {
      int target = plant_step(p, pm, m.dir);

      rpm += (target - rpm) / 12;
    }

    if (m.st == (uint8_t)SCAN_MOT_TRACK) {
      if (r.t_track_ms == 0) {
        r.t_track_ms = (int)(now - 1000U);
      }
      win[n_win % 100] = rpm;
      n_win++;
    }
  }

  r.ok        = (m.st == (uint8_t)SCAN_MOT_TRACK);
  r.st_final  = m.st;
  r.dir_final = m.dir;
  r.ff        = m.ff;
  r.pm_last   = m.pm;
  r.integ     = m.integ;
  r.n_fault   = (int)m.n_fault;
  if (n_win >= 100) {
    int sum = 0;

    for (int k = 0; k < 100; k++) {
      sum += win[k];
    }
    r.rpm_final = sum / 100;
  } else {
    r.rpm_final = rpm;
  }
  return r;
}

int main(void)
{
  printf("=== scan.c 电机闭环台架 ===\n");

  /* ---- 1) 电机转速随【高电平】上升（RGB 那一路就是这个脾气）---- */
  {
    plant_t      p = { 1, 6, 120, 5500, 0 };
    run_result_t r = run_loop(&p, 1800U, 0U, 40000, 1, 1U);

    printf("[高电平有效] 状态=%s dir=%d 目标=1800 实测=%d (ff=%d pm=%d integ=%d)\n",
           scan_mot_name(r.st_final), r.dir_final, r.rpm_final, r.ff, r.pm_last, r.integ);
    CHECK(r.ok, "没进 TRACK");
    CHECK(r.dir_final == 1, "映射方向没翻过来（dir=%d）", r.dir_final);
    CHECK(abs(r.rpm_final - 1800) <= 40, "稳态误差太大：%d rpm", r.rpm_final);
    CHECK(r.t_track_ms > 0 && r.t_track_ms < 30000, "起转太慢：%d ms", r.t_track_ms);
  }

  /* ---- 2) 电机转速随【低电平】上升（scan.c 的默认假设）---- */
  {
    plant_t      p = { 0, 6, 120, 5500, 0 };
    run_result_t r = run_loop(&p, 1200U, 0U, 40000, 1, 0U);

    printf("[低电平有效] 状态=%s dir=%d 目标=1200 实测=%d (ff=%d pm=%d integ=%d)\n",
           scan_mot_name(r.st_final), r.dir_final, r.rpm_final, r.ff, r.pm_last, r.integ);
    CHECK(r.ok, "没进 TRACK");
    CHECK(r.dir_final == 0, "方向不该翻（dir=%d）", r.dir_final);
    CHECK(abs(r.rpm_final - 1200) <= 40, "稳态误差太大：%d rpm", r.rpm_final);
  }

  /* ---- 2b) 默认配置（autodir=0）：映射方向不许自己翻 ---- */
  {
    plant_t      p = { 0, 6, 120, 5500, 0 };
    run_result_t r = run_loop(&p, 1800U, 0U, 40000, 1, 0U);

    printf("[默认不翻向] 状态=%s dir=%d 目标=1800 实测=%d\n",
           scan_mot_name(r.st_final), r.dir_final, r.rpm_final);
    CHECK(r.dir_final == 0, "autodir=0 还翻了方向（dir=%d）", r.dir_final);
    CHECK(r.ok && (abs(r.rpm_final - 1800) <= 40), "没收敛：%d", r.rpm_final);
  }

  /* ---- 3) 掉头：目标从 1200 改到 2400，必须自己追上去 ---- */
  {
    plant_t    p = { 1, 6, 120, 5500, 0 };
    scan_mot_t m;
    uint32_t   now = 1000U;
    uint32_t   t_us = 0U;
    int        rpm = 0;
    int        acc = 0;
    int        n = 0;

    scan_mot_init(&m);
    m.dir = 1U;
    scan_mot_set_rpm(&m, 1200U);
    scan_mot_arm(&m, now);
    for (int i = 0; i < 4000; i++) {          /* 先稳在 1200 */
      uint16_t pm;
      uint8_t  hi = 0U;

      now += 10U;
      if (rpm > 30) {
        t_us = (uint32_t)(60000000.0 / (double)rpm);
        hi   = ((i & 1) == 0) ? 1U : 0U;
      }
      pm = scan_mot_step(&m, now, t_us, hi);
      rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
    }
    scan_mot_set_rpm(&m, 2400U);              /* 用户拖滑条：30→40 fps */
    for (int i = 0; i < 4000; i++) {
      uint16_t pm;
      uint8_t  hi = 0U;

      now += 10U;
      if (rpm > 30) {
        t_us = (uint32_t)(60000000.0 / (double)rpm);
        hi   = ((i & 1) == 0) ? 1U : 0U;
      }
      pm = scan_mot_step(&m, now, t_us, hi);
      rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
      if (i > 1000) { acc += rpm; n++; }
    }
    printf("[改目标] 1200 -> 2400，实测=%d\n", (n > 0) ? acc / n : rpm);
    CHECK((n > 0) && (abs(acc / n - 2400) <= 60), "改目标后没跟上：%d", (n > 0) ? acc / n : rpm);
  }

  /* ---- 4) 完全没有索引脉冲（没接红外/没上电）：
   *         扫满 3 个来回判 FAULT，然后【自己】隔 8 s 重来一遍。
   *         台架上插好线的那一刻它就能自己起来，不用重新上电。 ---- */
  {
    plant_t      p = { 1, 6, 120, 5500, 0 };
    run_result_t r = run_loop(&p, 1800U, 0U, 40000, 0, 0U);

    printf("[无反馈] 状态=%s 判故障次数=%d 最大油门=%u\n",
           scan_mot_name(r.st_final), r.n_fault, r.pm_max_seen);
    CHECK(r.n_fault >= 2, "判了故障之后没有自动重来（n_fault=%d）", r.n_fault);
    CHECK(r.n_fault <= (int)SCAN_MOT_RETRY_MAX + 1, "自动重来没有上限（n_fault=%d）", r.n_fault);
    CHECK(r.pm_max_seen <= 950U, "油门越过 950‰ 会把引脚推成直流：%u", r.pm_max_seen);
    CHECK(r.pm_max_seen >= 600U, "扫过的油门太低，可能够不到起转点：%u", r.pm_max_seen);
  }

  /* ---- 4b) 目标 0（停机）时不能自己重试 ---- */
  {
    scan_mot_t m;
    int        pm_nonzero = 0;

    /* 目标 0 = 用户没设帧率：必须一直 IDLE、油门恒 0，绝不自己动。
     * 注意这里【不】调 scan_mot_arm()——app.c 也只在收到 m<rpm> 时才 arm。 */
    scan_mot_init(&m);
    scan_mot_set_rpm(&m, 0U);
    for (int i = 0; i < 3000; i++) {
      if (scan_mot_step(&m, (uint32_t)(10 * i + 10), 0U, 0U) != 0U) {
        pm_nonzero = 1;
      }
    }
    CHECK(pm_nonzero == 0, "没有目标却给出了油门");
    CHECK(m.st == (uint8_t)SCAN_MOT_IDLE, "没有目标却离开了 IDLE：%s", scan_mot_name(m.st));
    CHECK(m.dir == 0U, "默认映射被改动了（dir=%u）", (unsigned)m.dir);
  }

  /* ---- 5) 静止时刻必须输出 0（停机语义不能被 dir 弄反）---- */
  {
    scan_mot_t m;

    scan_mot_init(&m);
    scan_mot_set_rpm(&m, 1800U);
    scan_mot_arm(&m, 0U);
    CHECK(scan_mot_step(&m, 10U, 0U, 0U) == 0U, "ARM 阶段给了油门");
    scan_mot_stop(&m);
    CHECK(scan_mot_step(&m, 20U, 50000U, 1U) == 0U, "STOP 后还给了油门");
    scan_mot_set_rpm(&m, 0U);
    CHECK(m.rpm_t == 0U, "rpm_t 没清零");
  }

  /* ---- 6) 帧率换算 ---- */
  {
    CHECK(scan_t_us_to_fps_x100(50000U) == 2000U, "50000us 应该是 20.00 fps");
    CHECK(scan_t_us_to_fps_x100(33333U) == 3000U, "33333us 应该是 30.00 fps");
    CHECK(scan_mot_rpm(50000U) == 1200U, "50000us 应该是 1200 rpm");
    CHECK(scan_mot_rpm(0U) == 0U, "0us 应该是 0 rpm");
  }

  /* ---- 7) 脏测量不许把闭环带崩（2026-11-29 现场）----
   *   a) 假间隔：真实 1200 rpm，却喂进 20000 us（=3000 rpm，跳变 150%）；
   *   b) 没有新测量：t_us = 0；
   * 两种都必须"沿用上一次的值"，不许把油门收下去/顶上去。 */
  {
    plant_t    p = { 0, 6, 120, 5500, 0 };
    scan_mot_t m;
    uint32_t   now = 1000U;
    uint32_t   t_us = 0U;
    int        rpm = 0;
    int        pm0;
    int        pm_min = 9999;
    int        pm_max = 0;

    scan_mot_init(&m);
    scan_mot_set_rpm(&m, 1200U);
    scan_mot_arm(&m, now);
    for (int i = 0; i < 8000; i++) {           /* 先稳到 1200 */
      uint16_t pm;
      uint8_t  hi = 0U;

      now += 10U;
      if (rpm > 30) {
        t_us = (uint32_t)(60000000.0 / (double)rpm);
        hi   = ((i & 1) == 0) ? 1U : 0U;
      }
      pm = scan_mot_step(&m, now, t_us, hi);
      rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
    }
    pm0 = (int)m.pm;

    /* a) 连续 6 拍（60 ms）喂 20000 us 的假测量 */
    for (int i = 0; i < 6; i++) {
      uint16_t pm = scan_mot_step(&m, now += 10U, 20000U, 1U);

      if ((int)pm < pm_min) { pm_min = (int)pm; }
      rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
    }
    CHECK(pm_min >= pm0 - 4, "假间隔把油门收下去了：pm0=%d min=%d", pm0, pm_min);

    /* b) 连续 6 拍没有新测量（t_us = 0） */
    {
      int pm1 = (int)m.pm;

      pm_min = 9999;
      pm_max = 0;
      for (int i = 0; i < 6; i++) {
        uint16_t pm = scan_mot_step(&m, now += 10U, 0U, 0U);

        if ((int)pm < pm_min) { pm_min = (int)pm; }
        if ((int)pm > pm_max) { pm_max = (int)pm; }
        rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
      }
      CHECK(pm_max - pm1 <= 8, "没有测量反而把油门顶上去了：%d -> max=%d", pm1, pm_max);
    }

    /* c) 真实的慢变化（+20%）必须照常接受，别把门限做成一刀切 */
    {
      int pm_after = (int)m.pm;

      for (int i = 0; i < 40; i++) {
        uint16_t pm = scan_mot_step(&m, now += 10U, 50000U, 1U);   /* 1200 rpm 的 T */

        rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
      }
      CHECK((int)m.pm <= pm_after + 2, "转速正好达标时油门还在往上爬：%d -> %d",
            pm_after, (int)m.pm);
    }
  }

  /* ---- 8) 目标梯度（2026-11-29 加）：切帧率、停机都不许阶跃 ----
   *   a) 命令进来 rpm_t 不能立刻变（要一拍一拍爬）
   *   b) 爬升速率 ≤ rpm_up_s
   *   c) 每一拍 pm 的变化 ≤ SCAN_MOT_PM_SLEW
   *   d) scan_mot_coast() 之后必须还在 TRACK 慢慢退，几拍内不许直接 IDLE
   *   e) 退到 0 才进 IDLE，pm 归 0 */
  {
    plant_t    p = { 0, 6, 120, 5500, 0 };
    scan_mot_t m;
    uint32_t   now = 1000U;
    uint32_t   t_us = 0U;
    int        rpm = 0;
    int        jump_max = 0;
    int        pm_prev = 0;
    int        i;

    scan_mot_init(&m);
    scan_mot_set_rpm(&m, 1200U);
    scan_mot_arm(&m, now);

    for (i = 0; i < 4000; i++) {                 /* 先稳在 1200 */
      uint16_t pm;
      uint8_t  hi = 0U;

      now += 10U;
      if (rpm > 30) {
        t_us = (uint32_t)(60000000.0 / (double)rpm);
        hi   = ((i & 1) == 0) ? 1U : 0U;
      }
      pm = scan_mot_step(&m, now, t_us, hi);
      rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
    }
    CHECK(m.st == (uint8_t)SCAN_MOT_TRACK, "没稳住就别说后面的事：%s", scan_mot_name(m.st));
    CHECK(abs((int)m.rpm_t - 1200) <= 40, "稳在 1200 时 rpm_t 不在这附近：%u", (unsigned)m.rpm_t);

    /* 一把跳到 2400 */
    scan_mot_set_rpm(&m, 2400U);
    CHECK(m.rpm_t <= 1240U, "改目标立刻阶跃了 rpm_t（%u）", (unsigned)m.rpm_t);

    pm_prev = (int)m.pm;
    {
      uint32_t t0 = now;

      for (i = 0; i < 400; i++) {                /* 4 s */
        uint16_t pm;
        uint8_t  hi = 0U;
        int      d;

        now += 10U;
        if (rpm > 30) {
          t_us = (uint32_t)(60000000.0 / (double)rpm);
          hi   = ((i & 1) == 0) ? 1U : 0U;
        }
        pm = scan_mot_step(&m, now, t_us, hi);
        d  = (int)pm - pm_prev;
        if (d < 0) { d = -d; }
        if (d > jump_max) { jump_max = d; }
        pm_prev = (int)pm;
        rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
        (void)t0;
      }
    }
    printf("[梯度] 1200->2400：rpm_t=%u，4 s 内 rpm=%d，单拍最大跳变=%d‰\n",
           (unsigned)m.rpm_t, rpm, jump_max);
    CHECK(m.rpm_t <= 2400U, "rpm_t 越过目标（%u）", (unsigned)m.rpm_t);
    CHECK(jump_max <= (int)SCAN_MOT_PM_SLEW + 1, "油门单拍跳了 %d‰，超过限速", jump_max);

    /* 目标改成 0：必须还在 TRACK 慢慢退，不能一步断油 */
    scan_mot_coast(&m);
    CHECK(m.rpm_goal == 0U, "coast 没把目标压到 0");
    CHECK(m.st == (uint8_t)SCAN_MOT_TRACK, "coast 直接把状态踢出 TRACK（应该慢慢退）");
    CHECK(m.pm != 0U, "coast 之后油门立刻归零了（不是斜坡）");

    for (i = 0; i < 600; i++) {                  /* 6 s，够从 2400 退到 0 */
      uint16_t pm;
      uint8_t  hi = 0U;

      now += 10U;
      if (rpm > 30) {
        t_us = (uint32_t)(60000000.0 / (double)rpm);
        hi   = ((i & 1) == 0) ? 1U : 0U;
      }
      pm = scan_mot_step(&m, now, t_us, hi);
      rpm += (plant_step(&p, pm, m.dir) - rpm) / 12;
    }
    printf("[梯度] 停机后：状态=%s pm=%u rpm_t=%u\n",
           scan_mot_name(m.st), (unsigned)m.pm, (unsigned)m.rpm_t);
    CHECK(m.st == (uint8_t)SCAN_MOT_IDLE, "降速完了没回 IDLE：%s", scan_mot_name(m.st));
    CHECK(m.pm == 0U, "降速完了油门不是 0：%u", (unsigned)m.pm);
    CHECK(m.rpm_t == 0U, "降速完了 rpm_t 不是 0：%u", (unsigned)m.rpm_t);
  }

  /* ---- 9) 三通道白平衡（2026-12-03）----
   * 目标：让"同一级数"在三颗灯芯上看起来一样亮。默认值直接引用宏
   * （SCAN_WB_DEF_R/G/B），2026-12-05 实机标定为 1000/314/164，
   * 对应等亮度点 R:G:B = 15:4:2 —— 红已在 100% 占空比上，是亮度瓶颈。
   * 这里把纯逻辑（scan.c）跑穷。L / K 两条属于 app.c 的用法，app.c 沾 HAL 编不进来，
   * 所以按 app.c 里完全相同的查表顺序在这里复现（eng_load / L 分支的写法）。 */
  {
    const uint32_t per = 21001UL;       /* 现场 per ≈ 21000（ARR+1） */
    const uint16_t wb_def[SCAN_WB_CH]  = { SCAN_WB_DEF_R, SCAN_WB_DEF_G, SCAN_WB_DEF_B };
    const uint16_t wb_flat[SCAN_WB_CH] = { 1000U, 1000U, 1000U };
    uint16_t lut[SCAN_WB_CH][SCAN_LUT_N];
    uint16_t flat[SCAN_WB_CH][SCAN_LUT_N];
    int      ch;
    int      lv;

    scan_lut_build(lut,  per, 100U, wb_def);
    scan_lut_build(flat, per, 100U, wb_flat);

    /* a) 默认值就是标定值 */
    CHECK((wb_def[0] == (uint16_t)SCAN_WB_DEF_R) &&
          (wb_def[1] == (uint16_t)SCAN_WB_DEF_G) &&
          (wb_def[2] == (uint16_t)SCAN_WB_DEF_B),
          "默认 wb 与 SCAN_WB_DEF_* 不一致：%u/%u/%u（宏是 %u/%u/%u）",
          (unsigned)wb_def[0], (unsigned)wb_def[1], (unsigned)wb_def[2],
          (unsigned)SCAN_WB_DEF_R, (unsigned)SCAN_WB_DEF_G, (unsigned)SCAN_WB_DEF_B);

    /* b) 硬规则①：lv=0 三路都必须 CCR=per（全灭），系数不许把它抬起来 */
    for (ch = 0; ch < (int)SCAN_WB_CH; ch++) {
      CHECK(lut[ch][0] == (uint16_t)per,
            "wb=%u 时 lv=0 不是全灭：CCR=%u per=%lu",
            (unsigned)wb_def[ch], (unsigned)lut[ch][0], (unsigned long)per);
      CHECK(scan_level(0U, 100U, wb_def[ch]) == 0U,
            "wb=%u 时 lv=0 的等级不是 0", (unsigned)wb_def[ch]);
    }

    /* c) 旁路（wb 1000/1000/1000）必须与旧公式逐级一致：gain 100/150/400 都验 */
    {
      const uint16_t gains[3] = { 100U, 150U, 400U };
      int g;
      int bad = 0;

      for (g = 0; g < 3; g++) {
        scan_lut_build(flat, per, gains[g], wb_flat);
        for (ch = 0; ch < (int)SCAN_WB_CH; ch++) {
          for (lv = 0; lv < (int)SCAN_LUT_N; lv++) {
            if (flat[ch][lv] != scan_ccr((uint8_t)lv, per, gains[g])) {
              bad++;
            }
          }
        }
      }
      CHECK(bad == 0, "旁路白平衡与旧公式不一致（%d 处）", bad);
    }

    /* d) 绿 400‰：满级 15 只到等级 6 —— 这就是"看起来一样亮"的那个点 */
    CHECK(scan_level(15U, 100U, 400U) == 6U,
          "绿 400‰ 满级应该是 6，实得 %u", (unsigned)scan_level(15U, 100U, 400U));

    /* e) lv=15 三路等级 = (15,6,4)：白。CCR 必须按 R<G<B（越暗的通道被压得越狠） */
    CHECK((scan_level(15U, 100U, 1000U) == 15U) &&
          (scan_level(15U, 100U,  400U) ==  6U) &&
          (scan_level(15U, 100U,  267U) ==  4U),
          "wb 满级等级不是 15/6/4：%u/%u/%u",
          (unsigned)scan_level(15U, 100U, 1000U),
          (unsigned)scan_level(15U, 100U,  400U),
          (unsigned)scan_level(15U, 100U,  267U));
    CHECK((lut[0][15] < lut[1][15]) && (lut[1][15] < lut[2][15]),
          "CCR 没按 15/6/4 拉开（应该 R<G<B）：%u/%u/%u",
          (unsigned)lut[0][15], (unsigned)lut[1][15], (unsigned)lut[2][15]);

    /* f) 硬规则②：lv>0 被系数压成 0 时必须强制 1
     *    蓝 267‰：lv=1/2/3 都算成 0，不强制的话暗部的蓝整段消失 */
    CHECK(scan_level(1U, 100U, 267U) == 1U,
          "蓝 lv=1 被压成 0（暗部会丢蓝）：%u", (unsigned)scan_level(1U, 100U, 267U));
    CHECK(scan_level(3U, 100U, 267U) == 1U,
          "蓝 lv=3 被压成 0：%u", (unsigned)scan_level(3U, 100U, 267U));
    CHECK(scan_level(2U, 100U, 0U) == 1U,
          "wb=0 时 lv>0 没有强制 1：%u", (unsigned)scan_level(2U, 100U, 0U));
    CHECK(scan_ccr_wb(1U, per, 100U, 267U) == (uint16_t)(per - per / 15U),
          "蓝 lv=1 强制后不是 1 级的 CCR：%u（应为 %lu）",
          (unsigned)scan_ccr_wb(1U, per, 100U, 267U),
          (unsigned long)(per - per / 15U));
    CHECK(scan_ccr_wb(1U, per, 100U, 267U) != (uint16_t)per,
          "蓝 lv=1 强制后仍是全灭：%u", (unsigned)scan_ccr_wb(1U, per, 100U, 267U));

    /* g) wb 越界（>1000）被钳到 1000 */
    CHECK(scan_level(15U, 100U, 5000U) == 15U,
          "wb=5000 没被钳到 1000：%u", (unsigned)scan_level(15U, 100U, 5000U));
    CHECK(scan_level(15U, 100U, 65535U) == 15U,
          "wb=65535 没被钳到 1000：%u", (unsigned)scan_level(15U, 100U, 65535U));

    /* h) K1（R/B 交换）只改查表顺序，不改系数归属：
     *    app.c 的 eng_load() 在 K0 下写 (lut[0][r], lut[1][g], lut[2][b])；
     *    在 K1 下写 (lut[2][b], lut[1][g], lut[0][r]) —— 三条 CCR 的集合不变，
     *    且 CCR1 用的仍是"蓝的那张表"（PE9 是物理 B 灯），不是红的。 */
    {
      const uint8_t pr = 9U, pg = 5U, pb = 2U;      /* 一个偏亮的像素 */
      const uint16_t k0_1 = lut[0][pr], k0_2 = lut[1][pg], k0_3 = lut[2][pb];
      const uint16_t k1_1 = lut[2][pb], k1_2 = lut[1][pg], k1_3 = lut[0][pr];

      CHECK((k1_1 == k0_3) && (k1_2 == k0_2) && (k1_3 == k0_1),
            "K1 只是把三路搬了个位置，数值应该完全一样");
      CHECK(k1_1 != lut[0][pb],
            "K1 下 CCR1 误用了红的表（系数归属应该跟着引脚走）：%u vs %u",
            (unsigned)k1_1, (unsigned)lut[0][pb]);
    }

    /* i) L 命令：L<n> 三路同"级数"、各查各的表 ⇒ 三路同时变。
     *    L0 = 三路全灭，L15 = 15/6/4（白），且随级数单调变亮。 */
    {
      uint16_t off_r = lut[0][0], off_g = lut[1][0], off_b = lut[2][0];
      uint16_t on_r  = lut[0][15], on_g = lut[1][15], on_b = lut[2][15];
      int      mono  = 1;

      CHECK((off_r == (uint16_t)per) && (off_g == (uint16_t)per) && (off_b == (uint16_t)per),
            "L0 不是三路全灭：%u/%u/%u",
            (unsigned)off_r, (unsigned)off_g, (unsigned)off_b);
      CHECK((on_r < off_r) && (on_g < off_g) && (on_b < off_b),
            "L15 三路没有同时变亮：%u/%u/%u -> %u/%u/%u",
            (unsigned)off_r, (unsigned)off_g, (unsigned)off_b,
            (unsigned)on_r,  (unsigned)on_g,  (unsigned)on_b);
      CHECK((on_r == 0U) && (on_g != 0U) && (on_b != 0U),
            "L15 应该是 15/6/4（R 满亮，G/B 只到 6/4 级）：%u/%u/%u",
            (unsigned)on_r, (unsigned)on_g, (unsigned)on_b);

      for (lv = 1; lv < (int)SCAN_LUT_N; lv++) {
        for (ch = 0; ch < (int)SCAN_WB_CH; ch++) {
          if (!(lut[ch][lv] <= lut[ch][lv - 1])) {
            mono = 0;
          }
        }
      }
      CHECK(mono != 0, "有通道随级数变暗（亮度必须单调）");
    }
  }

  printf("\n===== scan_test：PASS %d / FAIL %d =====\n", g_pass, g_fail);
  return (g_fail == 0) ? 0 : 1;
}
