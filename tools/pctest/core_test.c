/* ============================================================================
 * core_test.c —— core.c 的电脑端单元测试（P1 的验收物）
 *
 * 编译运行（mingw gcc）：
 *   gcc -std=c99 -Wall -Wextra -O2 core.c core_test.c -o coretest.exe
 *   .\coretest.exe
 *
 * 退出码：0 = 全部通过；1 = 有失败项
 * ========================================================================== */
#include "core.h"
#include <stdio.h>
#include <string.h>

static int g_pass = 0;
static int g_fail = 0;

static void check(const char *name, long got, long want)
{
  if (got == want) {
    printf("  [PASS] %-46s got=%-8ld want=%ld\n", name, got, want);
    g_pass++;
  } else {
    printf("  [FAIL] %-46s got=%-8ld want=%ld   <<<<<<\n", name, got, want);
    g_fail++;
  }
}

/* ---------------------------------------------------------------- T1 */
static void t1_arr_table(void)
{
  static const struct { uint32_t rpm, t_us, arr; } tbl[] = {
    { 1180U, 50847U, 21355U },
    { 1200U, 50000U, 20999U },
    { 1220U, 49180U, 20655U },
    { 1800U, 33333U, 13999U },
    { 1100U, 54545U, 22908U }
  };
  unsigned i;

  printf("\n[T1] 转速 -> T -> ARR（对照大纲 §7.3 那张表）\n");
  for (i = 0; i < sizeof(tbl) / sizeof(tbl[0]); i++) {
    uint32_t t = core_rpm_to_t_us(tbl[i].rpm);
    char name[64];
    snprintf(name, sizeof(name), "%lu rpm -> t_us", (unsigned long)tbl[i].rpm);
    check(name, (long)t, (long)tbl[i].t_us);
    snprintf(name, sizeof(name), "%lu rpm -> ARR", (unsigned long)tbl[i].rpm);
    check(name, (long)core_t_us_to_arr(t), (long)tbl[i].arr);
  }
  check("1200 rpm -> fps x10", (long)core_t_us_to_fps_x10(50000U), 200L);
  check("1800 rpm -> fps x10", (long)core_t_us_to_fps_x10(33333U), 300L);
}

/* ---------------------------------------------------------------- T2 */
static void t2_brightness(void)
{
  const uint32_t arr = 20999U;

  printf("\n[T2] 四档亮度 CCR（ARR=20999，即大纲 §7.4 的 1050/3150/8400/21000）\n");
  check("5%%   -> CCR",   (long)core_permil_to_ccr(50U,   arr), 1050L);
  check("15%%  -> CCR",   (long)core_permil_to_ccr(150U,  arr), 3150L);
  check("40%%  -> CCR",   (long)core_permil_to_ccr(400U,  arr), 8400L);
  check("100%% -> CCR",   (long)core_permil_to_ccr(1000U, arr), 21000L);

  printf("\n[T3] 16 级灰度（ARR=20999，g_step 应为 1400）\n");
  check("level  0 -> CCR", (long)core_level15_to_ccr(0U,  arr),     0L);
  check("level  1 -> CCR", (long)core_level15_to_ccr(1U,  arr),  1400L);
  check("level 15 -> CCR", (long)core_level15_to_ccr(15U, arr), 21000L);
  check("g_step = (ARR+1)/15", (long)((arr + 1U) / 15U), 1400L);
}

/* ---------------------------------------------------------------- T4 */
static void t4_motor(void)
{
  printf("\n[T4] 电机三制式端点\n");
  check("A psc",        (long)core_mot_cfg(0U)->psc,     0L);
  check("A arr",        (long)core_mot_cfg(0U)->arr,  4199L);
  check("A stop CCR",   (long)core_mot_permil_to_ccr(0U,    0U),    0L);
  check("A full CCR",   (long)core_mot_permil_to_ccr(0U, 1000U), 4200L);
  check("A half CCR",   (long)core_mot_permil_to_ccr(0U,  500U), 2100L);

  check("B arr",        (long)core_mot_cfg(1U)->arr, 41999L);
  check("B full CCR",   (long)core_mot_permil_to_ccr(1U, 1000U), 42000L);

  check("C pol is HIGH",(long)core_mot_cfg(2U)->ocpol_high, 1L);
  check("C stop CCR",   (long)core_mot_permil_to_ccr(2U,    0U), 1000L);
  check("C full CCR",   (long)core_mot_permil_to_ccr(2U, 1000U), 2000L);

  /* 实测频率自检：84 MHz / (psc+1) / (arr+1) */
  {
    uint32_t fa = 84000000UL / (core_mot_cfg(0U)->psc + 1UL) / (core_mot_cfg(0U)->arr + 1UL);
    uint32_t fb = 84000000UL / (core_mot_cfg(1U)->psc + 1UL) / (core_mot_cfg(1U)->arr + 1UL);
    uint32_t fc = 84000000UL / (core_mot_cfg(2U)->psc + 1UL) / (core_mot_cfg(2U)->arr + 1UL);
    check("A freq (Hz)", (long)fa, 20000L);
    check("B freq (Hz)", (long)fb,  2000L);
    check("C freq (Hz)", (long)fc,    50L);
  }
  check("TIM1 8kHz = 168MHz/(20999+1)",
        (long)(168000000UL / 21000UL), 8000L);
}

/* ---------------------------------------------------------------- T5 */
static void t5_palette(void)
{
  unsigned i;
  printf("\n[T5] 八色调色板（等级 x 1400 = CCR）\n");
  printf("       idx  R    G    B      CCR(R,G,B)\n");
  for (i = 0; i < CORE_COLOR_NUM; i++) {
    printf("        %u   %2u   %2u   %2u     %5lu,%5lu,%5lu\n",
           i,
           (unsigned)core_pal8[i][0], (unsigned)core_pal8[i][1], (unsigned)core_pal8[i][2],
           (unsigned long)core_level15_to_ccr(core_pal8[i][0], 20999U),
           (unsigned long)core_level15_to_ccr(core_pal8[i][1], 20999U),
           (unsigned long)core_level15_to_ccr(core_pal8[i][2], 20999U));
  }
  check("白 = 全 15", (long)(core_pal8[7][0] + core_pal8[7][1] + core_pal8[7][2]), 45L);
  check("黄 = 红+绿", (long)(core_pal8[4][0] == 15U && core_pal8[4][1] == 15U && core_pal8[4][2] == 0U), 1L);
  printf("        （八色齐全：黑 红 绿 蓝 黄 青 品红 白）\n");
}

/* ---------------------------------------------------------------- T6 */
static void t6_lost_lock(void)
{
  const uint32_t T         = 50000U;      /* 1200 rpm */
  const uint32_t blk_start = 201000U;
  const uint32_t blk_end   = 1201000U;    /* 遮挡 1 s */
  const uint32_t t_stop    = 2000000U;

  core_idx_t s;
  uint32_t t;
  uint32_t first_pulse_after_release = 0U;
  uint32_t recover_us = 0U;
  uint32_t lost_at = 0U;
  int      got_release = 0;

  printf("\n[T6] 失锁仿真：1200 rpm，遮挡 1 s 后松手（1 us 步进）\n");

  core_idx_init(&s, T);

  for (t = 0U; t <= t_stop; t++) {
    /* 脉冲：每 T 一次，遮挡窗口内没有 */
    if ((t % T) == 0U) {
      int in_block = (t >= blk_start) && (t < blk_end);
      if (!in_block) {
        core_idx_verdict_t v = core_idx_feed(&s, t);
        if ((t > blk_end) && (first_pulse_after_release == 0U)) {
          first_pulse_after_release = t;
        }
        if ((t > blk_end) && (v == CORE_IDX_OK) && (recover_us == 0U)) {
          recover_us = t;
        }
      }
    }
    if (core_idx_timeout_lost(&s, t) != 0U) {
      if (lost_at == 0U) { lost_at = t; }
    }
    if ((t > blk_end) && (recover_us != 0U) && !got_release) { got_release = 1; }
  }

  printf("        遮挡开始            : %lu us\n", (unsigned long)blk_start);
  printf("        超时判失锁          : %lu us  (距遮挡开始 %lu us)\n",
         (unsigned long)lost_at, (unsigned long)(lost_at - blk_start));
  printf("        松手(遮挡结束)      : %lu us\n", (unsigned long)blk_end);
  printf("        松手后第一个脉冲    : %lu us  (+%lu us)\n",
         (unsigned long)first_pulse_after_release,
         (unsigned long)(first_pulse_after_release - blk_end));
  printf("        画面恢复            : %lu us  (+%lu us = %.2f 帧)\n",
         (unsigned long)recover_us,
         (unsigned long)(recover_us - blk_end),
         (double)(recover_us - blk_end) / (double)T);
  printf("        计数器 ok=%lu glitch=%lu lost=%lu\n",
         (unsigned long)s.ok_cnt, (unsigned long)s.glitch_cnt, (unsigned long)s.lost_cnt);

  /* 大纲 §0 第 7 条的判据：松手后 <= 2 帧恢复 */
  check("松手后恢复帧数 <= 2", (long)(((recover_us - blk_end) + T - 1U) / T <= 2U), 1L);
  check("遮挡期间确实判了失锁", (long)(lost_at != 0U), 1L);
  check("恢复后 T_ema 回到 50000 附近", (long)((s.t_ema_us > 49000U) && (s.t_ema_us < 51000U)), 1L);
}

/* ---------------------------------------------------------------- T7 */
static void t7_glitch(void)
{
  core_idx_t s;

  printf("\n[T7] 毛刺剔除（正常 50 ms，中间插一个 0.1 ms 的假脉冲）\n");
  core_idx_init(&s, 50000U);

  check("t=0        正常",   (long)core_idx_feed(&s, 0U),      CORE_IDX_OK);
  check("t=50000    正常",   (long)core_idx_feed(&s, 50000U),  CORE_IDX_OK);
  check("t=50100    毛刺",   (long)core_idx_feed(&s, 50100U),  CORE_IDX_GLITCH);
  check("t=100000   正常",   (long)core_idx_feed(&s, 100000U), CORE_IDX_OK);
  check("毛刺没有污染 T_ema", (long)(s.t_ema_us > 49000U && s.t_ema_us < 51000U), 1L);
  check("毛刺计数 = 1",      (long)s.glitch_cnt, 1L);

  printf("        门限：失锁 > %lu us，毛刺 < %lu us\n",
         (unsigned long)core_idx_lost_threshold_us(50000U),
         (unsigned long)core_idx_glitch_threshold_us(50000U));
}

/* ---------------------------------------------------------------- T7b */
/* 2026-11-29 现场那次事故的回归测试：
 * 锁定在 1200 rpm（T=50 ms）时，电机 20 kHz PWM 耦合进来一个边沿，间隔 2935 µs。
 * 旧代码在"失锁恢复"分支里原样采纳它（t_ema = last_gap = gap），转速瞬间报成
 * 20442 rpm，闭环当场收油 —— 电机刚起转就停。现在必须判成毛刺，且不能污染 T。 */
static void t7b_emi_fake_gap(void)
{
  core_idx_t s;

  printf("\n[T7b] 干扰假间隔：锁定 1200 rpm 时混进一个 2935 us 的边沿\n");
  core_idx_init(&s, 50000U);

  check("t=0        正常", (long)core_idx_feed(&s, 0U),     CORE_IDX_OK);
  check("t=50000    正常", (long)core_idx_feed(&s, 50000U), CORE_IDX_OK);
  check("t=52935    判毛刺（比物理下限还快）",
        (long)core_idx_feed(&s, 52935U), CORE_IDX_GLITCH);
  check("T_ema 没被带跑", (long)((s.t_ema_us > 49000U) && (s.t_ema_us < 51000U)), 1L);
  check("last_gap 没被带跑（显示不会跳成 2 万转）",
        (long)((s.last_gap_us > 49000U) && (s.last_gap_us < 51000U)), 1L);
  check("t=100000   真边沿照常", (long)core_idx_feed(&s, 100000U), CORE_IDX_OK);
  check("T_ema 仍是 50 ms 量级", (long)((s.t_ema_us > 49000U) && (s.t_ema_us < 51000U)), 1L);

  /* 失锁恢复期也要挡住：t_ema 那时已经不可信，相对门限失效，全靠这条绝对门限 */
  core_idx_init(&s, 50000U);
  check("(2) 锁定", (long)core_idx_feed(&s, 0U), CORE_IDX_OK);
  check("(2) 锁定", (long)core_idx_feed(&s, 50000U), CORE_IDX_OK);
  check("(2) 400 ms 没脉冲 -> 失锁", (long)core_idx_feed(&s, 450000U), CORE_IDX_LOST);
  check("(2) 失锁期 2935 us 仍判毛刺",
        (long)core_idx_feed(&s, 452935U), CORE_IDX_GLITCH);
  check("(2) 失锁期 T 没被改写", (long)((s.t_ema_us > 49000U) && (s.t_ema_us < 51000U)), 1L);
  check("(2) 再来一个真间隔就恢复",
        (long)core_idx_feed(&s, 500000U), CORE_IDX_OK);
  check("(2) 恢复后 T 正确", (long)((s.t_ema_us > 49000U) && (s.t_ema_us < 51000U)), 1L);

  printf("        物理下限 %u us（≈%lu rpm 封顶）\n",
         (unsigned)CORE_IDX_T_MIN_US, (unsigned long)(60000000UL / CORE_IDX_T_MIN_US));
}

/* ---------------------------------------------------------------- T8 */
static void t8_key(void)
{
  core_key_t k;
  uint32_t   t;
  int        evts = 0;

  printf("\n[T8] 按键消抖（模拟 20 ms 抖动 + 按住 200 ms + 松开）\n");
  core_key_init(&k);

  /* 0~20 ms：抖动（每 2 ms 翻一次） */
  for (t = 0U; t < 20U; t++) {
    core_key_scan(&k, (uint8_t)((t / 2U) % 2U), t);
    if (core_key_take(&k)) { evts++; }
  }
  /* 20~220 ms：稳定按住 */
  for (t = 20U; t < 220U; t++) {
    core_key_scan(&k, 1U, t);
    if (core_key_take(&k)) { evts++; }
  }
  /* 220~260 ms：松开 */
  for (t = 220U; t < 260U; t++) {
    core_key_scan(&k, 0U, t);
    if (core_key_take(&k)) { evts++; }
  }

  check("一次按下只产生一个事件", (long)evts, 1L);
  check("松手不产生事件",        (long)k.stable, 0L);
}

/* ---------------------------------------------------------------- T9 */
static void t9_motor_fsm(void)
{
  core_mot_t m;
  const uint32_t t0 = 1000U;

  printf("\n[T9] 电机状态机：解锁序列(3 s) + 油门斜坡(600‰/s) + 上限 950‰\n");

  /* --- 上电：IDLE，油门锁死 --- */
  core_mot_init(&m, 0U, 3000U, 600U);
  check("上电状态 IDLE",        (long)m.state,          CORE_MOT_IDLE);
  check("IDLE 输出 0",          (long)core_mot_service(&m, t0), 0L);
  check("IDLE 拒绝设定",        (long)core_mot_set_target(&m, 500U), 0L);
  check("IDLE 后 target 仍 0",  (long)m.target_pm,      0L);
  check("拒绝计数 = 1",         (long)m.rej_cnt,        1L);

  /* --- 解锁序列 --- */
  core_mot_arm(&m, t0);
  check("arm() -> ARM",         (long)m.state,          CORE_MOT_ARM);
  check("ARM 2999 ms 输出 0",   (long)core_mot_service(&m, t0 + 2999U), 0L);
  check("ARM 期间拒绝设定",     (long)core_mot_set_target(&m, 500U), 0L);
  (void)core_mot_service(&m, t0 + 3000U);
  check("ARM 满 3000 ms -> READY", (long)m.state,       CORE_MOT_READY);

  /* --- 斜坡上升：600‰/s，目标 1000 被钳到 950 --- */
  check("READY 接受设定",       (long)core_mot_set_target(&m, 1000U), 1L);
  check("1000 钳到 950",        (long)m.target_pm,      950L);
  check("+1000 ms -> 600‰",     (long)core_mot_service(&m, t0 + 4000U), 600L);
  check("+1000 ms -> 950‰ 封顶",(long)core_mot_service(&m, t0 + 5000U), 950L);
  check("到顶后不再变",         (long)core_mot_service(&m, t0 + 6500U), 950L);
  check("950‰ 对应 CCR",        (long)core_mot_permil_to_ccr(0U, 950U), 3990L);

  /* --- 斜坡下降 --- */
  check("回 0 设定",            (long)core_mot_set_target(&m, 0U), 1L);
  check("下降 +500 ms -> 650‰", (long)core_mot_service(&m, t0 + 7000U), 650L);
  check("下降 +1000 ms -> 50‰", (long)core_mot_service(&m, t0 + 8000U), 50L);
  check("下降 +1000 ms -> 0",   (long)core_mot_service(&m, t0 + 9000U), 0L);

  /* --- 1 ms 一步：验证小数累加（400‰/s = 0.4‰/ms，不能被整除成 0 卡住） --- */
  {
    uint32_t t;
    uint32_t v = 0U;

    core_mot_init(&m, 0U, 0U, 400U);
    core_mot_arm(&m, 0U);
    (void)core_mot_service(&m, 0U);
    check("arm_ms=0 立刻 READY", (long)m.state,          CORE_MOT_READY);
    (void)core_mot_set_target(&m, 400U);
    for (t = 1U; t <= 1000U; t++) {
      v = core_mot_service(&m, t);
    }
    check("1 ms × 1000 步后到 400‰", (long)v, 400L);
    check("小数余数已归零",      (long)m.acc,            0L);
  }

  /* --- 不平滑模式 + 停车 --- */
  core_mot_init(&m, 0U, 0U, 0U);
  core_mot_arm(&m, 0U);
  (void)core_mot_service(&m, 0U);
  (void)core_mot_set_target(&m, 800U);
  check("slew=0 立即到位",      (long)core_mot_service(&m, 1U), 800L);

  core_mot_stop(&m);
  check("stop() -> IDLE",       (long)m.state,          CORE_MOT_IDLE);
  check("stop() 输出 0",        (long)core_mot_service(&m, 2000U), 0L);
  check("stop() 后拒绝设定",    (long)core_mot_set_target(&m, 300U), 0L);

  /* --- 三制式下的 stop / full 端点（和 T4 对得上） --- */
  check("A stop CCR",           (long)core_mot_permil_to_ccr(0U, 0U),    0L);
  check("C stop CCR",           (long)core_mot_permil_to_ccr(2U, 0U), 1000L);
  check("C 950‰ CCR",           (long)core_mot_permil_to_ccr(2U, 950U), 1950L);

  printf("        默认制式 %s / 油门上限 %u‰ / 单步积分上限 %u ms\n",
         core_mot_cfg(0U)->name, (unsigned)CORE_MOT_PM_MAX,
         (unsigned)CORE_MOT_SLEW_DT_MAX);
}

/* ---------------------------------------------------------------- T10（已废） */
/* core_t_us_to_rpm_x1000 / core_t_us_to_fps_x100 / core_cnt_rpm_x1000 /
 * core_ratio_x1000 这几个换算函数在这一版 core.h 里已经没有了：
 * 周期↔转速/帧率的换算跟着电机闭环一起搬进了 scan.c
 * （scan_mot_rpm / scan_t_us_to_fps_x100），由 scan_test.c 的第 6 组断言覆盖。
 * 数窗口脉冲的"方案二"也不在这版工程里，所以整段删掉。 */
/* ---------------------------------------------------------------- T11（已废） */
/* core_pi_* 在二阶段被 scan.c 的电机闭环取代了（SEEK/SLOPE/TRACK + IR 帧率反馈），
 * core.h 里已经没有这套 API。它的等价测试搬到了 scan_test.c：
 *   tools/pctest/scan_test.c 的"高电平有效/低电平有效/改目标/无反馈"四组。
 * 这里整段删掉，免得编译期报 implicit declaration。 */
/* ---------------------------------------------------------------- T12 */
/* 失锁注入（串口 b<ms>）：屏蔽窗口内的边沿不进 core_idx_feed。
 * 这一组要证明四件事：
 *   ① 窗口边界算得对（含 TIM5 32 位回绕、上限钳位、b0 取消）；
 *   ② 屏蔽期间 t_last/T 不被污染 —— 否则 1.4T 超时永远不来，失锁测不出来；
 *   ③ 超时判据照常生效（屏蔽 = 真的没脉冲）；
 *   ④ 放开后走的是"两脉冲重锁"，t_ema 用的是实测间隔而不是标称值。 */
static void t12_idx_mask(void)
{
  core_idx_t s;

  printf("\n[T12] 索引屏蔽 b<ms>（失锁注入）\n");

  core_idx_init(&s, 50000U);
  check("上电没屏蔽", (long)core_idx_masked(&s, 123456U), 0L);

  /* --- 窗口边界 --- */
  core_idx_mask(&s, 1000000U, 500U);            /* 1.000 s 起，1.500 s 止 */
  check("起点算屏蔽",         (long)core_idx_masked(&s, 1000000U), 1L);
  check("中途仍屏蔽",         (long)core_idx_masked(&s, 1400000U), 1L);
  check("终点前 1 us 仍屏蔽", (long)core_idx_masked(&s, 1499999U), 1L);
  check("到期放行",           (long)core_idx_masked(&s, 1500000U), 0L);
  check("屏蔽计数 = 1",       (long)s.mask_cnt, 1L);

  /* --- 上限钳位 --- */
  core_idx_init(&s, 50000U);
  core_idx_mask(&s, 0U, 999999U);
  check("超上限钳到 1500 ms", (long)core_idx_masked(&s, 1499000U), 1L);
  check("钳位后到点放行",     (long)core_idx_masked(&s, 1500001U), 0L);

  /* --- b0 取消 --- */
  core_idx_mask(&s, 0U, 800U);
  check("取消前屏蔽",   (long)core_idx_masked(&s, 100U), 1L);
  core_idx_mask(&s, 200U, 0U);
  check("b0 立刻取消",  (long)core_idx_masked(&s, 300U), 0L);
  check("取消不加计数", (long)s.mask_cnt, 2L);

  /* --- TIM5 32 位回绕：终点落在 0 之后，不能算成"没屏蔽" --- */
  core_idx_init(&s, 50000U);
  core_idx_mask(&s, 0xFFFFFF00U, 1U);           /* 终点 = 0x000002E8（已回绕） */
  check("回绕后仍屏蔽",   (long)core_idx_masked(&s, 0x00000100U), 1L);
  check("回绕后到点放行", (long)core_idx_masked(&s, 0x00000300U), 0L);

  /* --- 核心：屏蔽期间不喂脉冲，放开后两脉冲重锁 --- */
  core_idx_init(&s, 50000U);
  check("(3) 第 1 个脉冲", (long)core_idx_feed(&s, 0U),     CORE_IDX_OK);
  check("(3) 第 2 个脉冲", (long)core_idx_feed(&s, 50000U), CORE_IDX_OK);
  core_idx_mask(&s, 60000U, 1000U);             /* 60 ms 起屏蔽 1 s */
  check("(3) 屏蔽不动 t_last", (long)s.t_last_us, 50000L);
  check("(3) 73 ms 还不判失锁", (long)core_idx_timeout_lost(&s, 122999U), 0L);
  check("(3) 74 ms 判失锁",     (long)core_idx_timeout_lost(&s, 123001U), 1L);
  check("(3) lost 计数 +1",     (long)s.lost_cnt, 1L);
  check("(3) T 没被污染",
        (long)((s.t_ema_us > 49000U) && (s.t_ema_us < 51000U)), 1L);

  check("(3) 放开后第 1 个脉冲 = 失锁态",
        (long)core_idx_feed(&s, 1100000U), CORE_IDX_LOST);
  check("(3) 仍是失锁", (long)s.lost, 1L);
  check("(3) 第 2 个脉冲 = 重锁",
        (long)core_idx_feed(&s, 1150000U), CORE_IDX_OK);
  check("(3) 已恢复锁定", (long)s.lost, 0L);
  check("(3) t_ema = 实测间隔", (long)s.t_ema_us, 50000L);
  check("(3) 之后能当帧起点", (long)core_idx_feed(&s, 1200000U), CORE_IDX_OK);

  printf("        窗口上限 %u ms；屏蔽只挡边沿，超时判据仍是 1.4T+3 ms\n",
         (unsigned)CORE_IDX_MASK_MAX_MS);
}

/* ---------------------------------------------------------------- main */
int main(void)
{
  printf("=====================================================\n");
  printf(" core.c 电脑端单元测试（P1）\n");
  printf(" 编译：mingw gcc，与固件共用同一份 core.c\n");
  printf("=====================================================\n");

  t1_arr_table();
  t2_brightness();
  t4_motor();
  t5_palette();
  t6_lost_lock();
  t7_glitch();
  t7b_emi_fake_gap();
  t8_key();
  t9_motor_fsm();
  t12_idx_mask();

  printf("\n=====================================================\n");
  printf(" 结果：PASS %d / FAIL %d\n", g_pass, g_fail);
  printf("=====================================================\n");
  return (g_fail == 0) ? 0 : 1;
}
