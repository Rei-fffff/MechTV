/* ============================================================================
 * core.h —— 纯逻辑内核：时序换算 / 索引判据 / 按键消抖 / 电机制式
 *
 * 【铁律】本模块（.h 与 .c）不许出现 stm32f4xx_hal.h、main.h、任何 CMSIS 头，
 *         只允许 <stdint.h>。理由：它要能被两份编译器分别编 —— 固件用
 *         arm-none-eabi-gcc，回归用电脑上的 mingw gcc（tools/pctest/core_test.c）。
 *         一旦沾 HAL，电脑上就编不过，离线验证能力当场作废。
 *
 * 【职责】只"算"和"判"，一个寄存器都不碰：
 *   §1 转速 ↔ 周期 ↔ TIM1 的 ARR        §2 §3 亮度百分比 / 级数 → CCR
 *   §4 电机制式表 + 油门 → CCR          §5 索引脉冲算不算数、失锁、重锁
 *   §6 按键消抖
 *
 * 【单位】全工程统一，不要再引入第四种：
 *   周期与脉宽 = µs；油门与占空比 = ‰(0..1000)；时间戳 = ms(HAL_GetTick)。
 *   唯一的例外是索引时刻 —— 它读 TIM5 的 1 MHz 计数，分辨率 1 µs（见 §5）。
 *
 * 【哪些是活的】固件真正调用的只有 core_t_us_to_arr()、core_mot_cfg()、
 *   core_mot_permil_to_ccr()、core_idx_*()、core_key_*()。
 *   其余（§1 的两个换算、§2 两个换算、§3 调色板、§4b 的 core_mot_* 状态机）
 *   固件已不再调用，只有单测还在锁它们的行为 —— 各条注释里都标了【仅测试】。
 * ========================================================================== */
#ifndef __CORE_H
#define __CORE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 1. 时序换算 ============================ */

/* 转速 → 转一圈的周期 T（µs）。1200 rpm → 50000；rpm=0 返回 CORE_T_US_MAX。【仅测试】 */
uint32_t core_rpm_to_t_us(uint32_t rpm);

/* T（µs）→ TIM1 的 ARR。推导：一圈 T 摊 400 个像素槽，TIM1 计数钟 168 MHz，
 * 每槽计数 = (T/400)×168 = 0.42·T ⇒ ARR = 0.42·T − 1。
 * 内部把 T 夹到 [CORE_T_US_MIN, CORE_T_US_MAX]，防止失锁期间算出非法 ARR。
 * 等价于 core_t_us_to_arr_n(t, 400U)。 */
uint32_t core_t_us_to_arr(uint32_t t_us);

/* 同上，但按"一圈有多少个像素槽"算：slots = PROTO_PX（25 列→400，50 列→800）。
 * 每槽计数 = (T/slots)×168 ⇒ ARR = (T×168 + slots/2)/slots − 1。
 * 【改横向分辨率时，app.c 必须调这个版本并传 PROTO_PX，否则画面会被拉宽/压缩。】 */
uint32_t core_t_us_to_arr_n(uint32_t t_us, uint32_t slots);

/* T（µs）→ 帧率×10（200 表示 20.0 fps）。固件用 scan_t_us_to_fps_x100()，本条【仅测试】。 */
uint32_t core_t_us_to_fps_x10(uint32_t t_us);

#define CORE_T_US_MIN   20000U     /* 3000 rpm */
#define CORE_T_US_MAX   80000U     /*  750 rpm */

/* ============================ 2. 亮度换算 ============================ */

/* 千分比 (0..1000) → CCR，arr 是该定时器的重装值。【仅测试】（固件走 scan_* 的亮度表） */
uint32_t core_permil_to_ccr(uint32_t permil, uint32_t arr);

/* 0..15 级 → CCR（15 级 = 满亮 = ARR+1）。【仅测试】（固件走 scan_* 的亮度表） */
uint32_t core_level15_to_ccr(uint32_t level15, uint32_t arr);

/* ============================ 3. 八色调色板 ============================ */

/* 值域 0..15（每路 4 位），顺序：黑 红 绿 蓝 黄 青 品红 白。
 * 【仅测试】固件用的是 scan.c 自己的 s_pal8（内容相同），这份没人引用。 */
#define CORE_COLOR_NUM  8U
extern const uint8_t core_pal8[CORE_COLOR_NUM][3];

/* ============================ 4. 电机三制式 ============================ */

#define CORE_MOT_MODE_NUM  3U

typedef struct {
  uint16_t    psc;          /* TIM4 预分频 */
  uint32_t    arr;          /* TIM4 重装值 */
  uint8_t     ocpol_high;   /* 1 = OCPolarity High, 0 = Low */
  uint32_t    ccr_stop;     /* 停车时的 CCR */
  uint32_t    ccr_full;     /* 全速时的 CCR */
  const char *name;
} core_mot_cfg_t;

const core_mot_cfg_t *core_mot_cfg(uint8_t mode);

/* 油门千分比 (0..1000) → CCR。A/B 是"低电平占空比"：CCR = (ARR+1)×pm/1000；
 * C 是舵机 1~2 ms 脉宽：CCR = 1000 + pm。 */
uint32_t core_mot_permil_to_ccr(uint8_t mode, uint32_t permil);

/* ---- 4b. 电机的"解锁 + 油门斜坡"最小实现【固件不用，仅测试】----
 *
 * 【现状】固件里的电机闭环是 scan.c 的 scan_mot_*（IDLE/ARM/SEEK/SLOPE/TRACK/FAULT）。
 *         本节的 core_mot_* 是它之前的那一版，只有 tools/pctest/core_test.c 会调。
 *         保留是因为这段代码把两条与硬件无关的规则说清楚了，值得留档：
 *
 *   1) 电调上电时要求油门停在最低位若干秒才肯解锁，所以必须有
 *      IDLE → ARM(保持) → READY 的顺序，不能一上电就给占空比。
 *   2) 油门一步跳到 60% 会被电调按"堵转"处理，所以要有限速（斜坡）。
 *   3) 上限留 5% 余量：A/B 制式下 1000‰ 对应 CCR=ARR+1，输出恒定在同一极，
 *      不少电调把"恒定电平"判成信号丢失（见 scan.h 的 SCAN_MOT_PM_MAX）。
 *
 * 【为什么位域要这样切】acc 用 ‰×1000 攒小数：0.4‰/ms 这种步长若直接整除会
 * 永远得到 0，油门就卡住不动。
 * ------------------------------------------------------------------------- */
#define CORE_MOT_PM_MAX       950U     /* 油门上限（千分比） */
#define CORE_MOT_SLEW_DT_MAX  1000U    /* 斜坡单步积分上限（ms），防卡顿后暴冲 */

typedef enum {
  CORE_MOT_IDLE  = 0,   /* 未解锁：输出停值，油门强制 0 */
  CORE_MOT_ARM   = 1,   /* 解锁保持：输出停值，等电调自检 */
  CORE_MOT_READY = 2    /* 已解锁：允许调速 */
} core_mot_state_t;

typedef struct {
  uint8_t  mode;         /* 0/1/2 = 制式 A/B/C */
  uint8_t  state;        /* core_mot_state_t */
  uint32_t arm_ms;       /* 解锁保持时长 */
  uint32_t slew_pm_s;    /* 斜坡速率，千分比/秒；0 = 立即到位 */
  uint32_t pm_max;       /* 油门上限 */
  uint32_t target_pm;    /* 目标油门 */
  uint32_t actual_pm;    /* 当前实际油门（斜坡输出） */
  uint32_t acc;          /* 斜坡的小数累加器（×1000） */
  uint32_t t_arm_ms;     /* 进入解锁保持的时刻 */
  uint32_t t_slew_ms;    /* 上次斜坡积分的时刻 */
  uint32_t set_cnt;      /* 被接受的设定次数 */
  uint32_t rej_cnt;      /* 未解锁时被拒绝的设定次数 */
} core_mot_t;

/* ---- 以下 core_mot_* 全部【仅测试】，固件不调用 ---- */
void        core_mot_init(core_mot_t *m, uint8_t mode, uint32_t arm_ms, uint32_t slew_pm_s);
void        core_mot_arm(core_mot_t *m, uint32_t now_ms);   /* 重新走一遍解锁序列 */
void        core_mot_stop(core_mot_t *m);                   /* 立即回 IDLE + 油门 0 */
uint8_t     core_mot_set_target(core_mot_t *m, uint32_t permil);  /* 1 = 已接受，0 = 还没解锁 */
uint32_t    core_mot_service(core_mot_t *m, uint32_t now_ms);     /* 返回本拍应输出的千分比 */
const char *core_mot_state_name(uint8_t st);

/* ============================ 5. 索引脉冲 / 失锁 ============================ */

typedef enum {
  CORE_IDX_OK = 0,     /* 正常，可当帧起点 */
  CORE_IDX_GLITCH,     /* 毛刺，丢弃，不计 T */
  CORE_IDX_LOST        /* 失锁态，本帧丢弃 */
} core_idx_verdict_t;

typedef struct {
  uint32_t t_ema_us;    /* 滑动平均后的 T */
  uint32_t t_last_us;   /* 上一个被接受的脉冲时刻 */
  uint32_t last_gap_us; /* 最近一次被接受的间隔（给串口打印用） */
  uint8_t  seen;        /* 已经见过至少一个脉冲 */
  uint8_t  lost;        /* 当前处于失锁态 */
  uint8_t  recover_cnt; /* 失锁后收到的脉冲数 */
  uint32_t ok_cnt;
  uint32_t glitch_cnt;
  uint32_t lost_cnt;
  uint32_t mask_until_us;  /* 屏蔽窗口终点（µs）。0 = 从没屏蔽过 */
  uint32_t mask_cnt;       /* 屏蔽累计次数（状态行 mskn= 指这个） */
} core_idx_t;

void core_idx_init(core_idx_t *s, uint32_t t_nominal_us);

/* 每个索引上升沿调用一次，传当前时刻（微秒） */
core_idx_verdict_t core_idx_feed(core_idx_t *s, uint32_t now_us);

/* 物理下限：任何一次"鼓转一圈"都不可能比这更短。
 *
 * MF937 标称上限 5500 rpm → 一圈 ≥ 10 909 µs；这里取 10 ms（≈6000 rpm）留余量。
 *
 * 【为什么必须有一条绝对门限】电机 PWM（20 kHz）会耦合进高阻的红外输入，产生一个
 * 远短于真实一圈的假边沿。假边沿若落进"失锁恢复"分支，那个分支不做任何合理性
 * 检查，会把假间隔直接当成 T —— 表现为转速瞬间报成两万转、闭环当场收油。
 * 所以比物理极限还快的间隔一律当毛刺丢掉：**连恢复分支也不认**，而且不刷新
 * t_last_us，下一次真边沿仍按上一个真边沿算间隔。
 * 它比相对门限更硬的地方在于：失锁期间 t_ema 已经不可信，相对门限失去意义，
 * 必须有一条绝对门限兜底。 */
#define CORE_IDX_T_MIN_US   10000U

/* 主循环里每毫秒调一次：脉冲迟迟不来就立刻判失锁（用来在遮挡期间熄灯，
 * 否则像素引擎会拿着最后一个 T 一直空转，画面变成滚动乱码）。
 * 返回 1 表示"这一刻刚进入失锁态"。 */
uint8_t core_idx_timeout_lost(core_idx_t *s, uint32_t now_us);

/* 失锁判据的两个门限，单独暴露出来便于测试 */
uint32_t core_idx_lost_threshold_us(uint32_t t_ema_us);   /* 1.4*T + 3000 */
uint32_t core_idx_glitch_threshold_us(uint32_t t_ema_us); /* 0.6*T */

/* ---- 5b. 索引脉冲屏蔽（失锁注入，对应串口命令 b<ms>） ----
 *
 * 语义：窗口内所有 IDX 边沿都不进 core_idx_feed()，等价于"光路被整段挡住"。
 *
 * 【为什么必须在边沿入口挡，而不是直接把 lost 置 1】
 *   只有让脉冲真的消失，才会走到 core_idx_timeout_lost() 的 1.4T+3 ms 判定，
 *   以及放开之后"第 1 个脉冲只记时刻、第 2 个用实测间隔重锁"那条恢复路径。
 *   直接置 lost 等于跳过被测对象，测不到任何东西。
 *
 * 【上限 1500 ms，两头都有坑】
 *   · > 1200 ms（SCAN_MOT_STALL_MS）：TRACK 会想退回 SEEK 去扫油门，所以屏蔽
 *     期间设备层必须每拍调 scan_mot_hold_index() 把这个计时停住；
 *   · > 2000 ms：撞上 app.c 的 idx_service() 里"闲置 2 s 把 T 归到基线"，
 *     那条会清掉 seen/lost/recover_cnt，放开后第一个脉冲被当成上电第一个脉冲，
 *     两脉冲重锁反而测不到。
 *   1500 两头都不碰。
 *
 * 【隐含前提】屏蔽期间 t_us 为 0，TRACK 里的 rpm_now 被冻结，所以它还要求
 *   "屏蔽前误差已经≈0"，否则积分会按那个恒定误差继续累加（靠抗饱和兜住上限）。 */
#define CORE_IDX_MASK_MAX_MS  1500U

/* ms = 0 表示立刻取消。> 上限会被钳到上限。 */
void    core_idx_mask(core_idx_t *s, uint32_t now_us, uint32_t ms);

/* 1 = 当前正处在屏蔽窗口内（调用方据此吞掉边沿）。 */
uint8_t core_idx_masked(const core_idx_t *s, uint32_t now_us);

/* ============================ 6. 按键消抖 ============================ */

#define CORE_KEY_DEBOUNCE_MS  20U

typedef struct {
  uint8_t  raw;        /* 上一次原始值 */
  uint8_t  stable;     /* 稳定态 */
  uint8_t  evt;        /* 待取走的"刚按下"事件 */
  uint32_t chg_ms;
} core_key_t;

void    core_key_init(core_key_t *k);
void    core_key_scan(core_key_t *k, uint8_t raw_pressed, uint32_t now_ms);
uint8_t core_key_take(core_key_t *k);   /* 取出并清掉事件 */

#ifdef __cplusplus
}
#endif

#endif /* __CORE_H */
