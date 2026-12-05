/* ============================================================================
 * scan.h —— 成像相关的纯逻辑：测试图案、亮度表、电机闭环
 *
 * 和 core.c / proto.c 一样，这一层不许沾 HAL，只吃数字吐数字：所有"该输出多少
 * CCR / 该给多少油门"的决定都在这里算，app.c 只负责把结果写进寄存器。这样在
 * 电脑上就能把逻辑跑穷举，板子上只剩"线接得对不对"这一种问题了。
 *
 * 时间单位约定（整个项目统一，别再引入别的）：
 *   周期/脉冲宽度 : µs
 *   油门/占空比   : ‰（千分比 0..1000）
 *   时间戳        : ms（HAL_GetTick）
 * ========================================================================== */
#ifndef __SCAN_H
#define __SCAN_H

#include <stdint.h>

#include "proto.h"      /* 复用 25×16 / 400 像素 / 16 级 这些几何常量 */

#ifdef __cplusplus
extern "C" {
#endif

#define SCAN_W        PROTO_W
#define SCAN_H        PROTO_H
#define SCAN_PX       PROTO_PX
#define SCAN_LUT_N    PROTO_LEVELS

/* ------------------------------- 测试图案 -------------------------------- */
typedef enum {
  SCAN_PAT_BARS = 0,   /* 八色竖条：黑 红 绿 蓝 黄 青 品红 白（赛题第 5 条） */
  SCAN_PAT_WHITE,      /* 全白：调光路、看几何、看亮度均匀 */
  SCAN_PAT_ROW0,       /* 只亮第 0 行：验行序、找行边界 */
  SCAN_PAT_COL0,       /* 只亮第 0 列：验列向、调相位 offset */
  SCAN_PAT_GRAY,       /* 16 行 16 级灰阶：发挥项 8b */
  SCAN_PAT_CHECK,      /* 2×2 棋盘：行列同时对齐 */
  SCAN_PAT_CROSS,      /* 正中十字：一眼看出有没有整幅偏 */
  SCAN_PAT_COUNT
} scan_pat_t;

const char *scan_pat_name(uint8_t pat);

/* 生成一帧位平面（600 B，格式同 proto.h）。pat 越界按 SCAN_PAT_BARS 处理。 */
void scan_pattern(uint8_t pat, uint8_t *planes);

/* -------------------------------- 亮度表 --------------------------------- */
/* 把 16 级亮度编译成 16 个 CCR。per = ARR+1（一个像素周期的计数数）。
 *
 * 【极性】SCAN_LED_CCR_INVERT = 1：亮度 ∝ (per − CCR)。
 *   lv = 15 → CCR = 0    → 三路满亮
 *   lv = 0  → CCR = per  → 三路全灭
 * 硬件侧的原因写在 tim.c 的 TIM1_MspPostInit 里（高边 P-MOS + 1k 上拉到 5V，
 * 必须用开漏才能真的关断），结论就是上面这两行。
 *
 * 【改极性只有这一个开关】整幅变负片、红出青、白出黑，都是这一个宏写反了。
 * 不要用 K0/K1 去"修颜色" —— K 只负责把位平面的 R 与 B 对调。
 * 现场判据：L0 三路全灭、L15 三路全亮。 */
#define SCAN_LED_CCR_INVERT  1      /* 1 = 亮 ∝ per-CCR（**与一阶段 rgb_set 一致，实测为准**） */

/* ---- 三通道白平衡 ----
 *
 * 【为什么要有】R/G/B 三颗灯芯和各自的限流电阻都不一样，同一级数下亮度差得很远。
 * 旧固件三路共用一张 16 级表，于是任何合成色（黄/青/品红/白）都偏绿偏蓝。
 * 实机手调得到的等亮度点是 R:G:B = 15:6:4，折成千分比就是下面三个默认值：
 * 绿每级约比红亮 2.5 倍、蓝约 3.75 倍。
 *
 * 【公式】白平衡只作用在"级数 → 等级"这一层，且只在建表时算一次
 * （像素中断只查表，不做乘法）：
 *     l   = lv * gain_x100/100 * wb[ch]/1000      （整数，先增益、后白平衡）
 *     l   = min(l, 15)
 *     CCR = per − per*l/15                        （SCAN_LED_CCR_INVERT 的口径）
 *
 * 【硬规则 1】lv == 0 必须精确得到 l == 0 ⇒ CCR = per ⇒ 全灭。
 *   系数再小也不许把 0 级抬起来，否则黑场发灰、每帧的黑区都在漏光。
 *
 * 【硬规则 2】lv > 0 但算出来 l == 0 时必须强制 l = 1。
 *   蓝的系数只有 267‰：lv = 1/2/3 时算出来都是 0。不强制的话图像暗部的蓝会整段
 *   消失（蓝通道 lv1..3 直接黑），暗部立刻偏黄/偏绿 —— 这比"少一级"难看得多。
 *   这条不是凑亮度，是保住"有信号就至少有一点输出"的下限。
 *
 * 三个系数都是千分比（0..1000，>1000 按 1000 钳），1000 = 该通道的基准亮度。
 * 运行时可用 W 命令改；三个都设 1000 = 旁路（回到三路共用一张表的行为）。
 * ------------------------------------------------------------------------- */
#define SCAN_WB_CH      3U          /* 通道顺序固定：0=R(PE9) 1=G(PE11) 2=B(PE13) */
#define SCAN_WB_DEF_R   1000U
#define SCAN_WB_DEF_G    925U       /* 2026-12-05 二次标定（红通道提亮之后）。
                                       白场占空比 R 100% / G 86.7% / B 66.7%，线性光通量 254%。
                                       第一次标定是 1000/314/164（g106），那版红被顶死在 100%
                                       而绿只用到 27%，是"红最弱"的状态；那次记录见 docs/09 A1b。
                                       历史别删：以后要判断"红灯到底改没改"，看这组数一眼就知道。 */
#define SCAN_WB_DEF_B    700U
#define SCAN_WB_MAX     1000U       /* 白平衡系数上限（‰） */

/* 级数 → 该通道真正用的等级 0..15（增益与白平衡都在这里生效） */
uint16_t scan_level(uint8_t lv, uint16_t gain_x100, uint16_t wb_permil);

/* 级数 → CCR：等级按 scan_level() 算，极性口径见上（SCAN_LED_CCR_INVERT） */
uint16_t scan_ccr_wb(uint8_t lv, uint32_t per, uint16_t gain_x100, uint16_t wb_permil);

/* 三张表一次建好：lut[ch][lv]，ch = SCAN_WB_CH 的顺序。
 * 3×16×2 = 96 B，RAM 没问题；建一次表 48 次乘除，不能放进像素中断。 */
void     scan_lut_build(uint16_t lut[SCAN_WB_CH][SCAN_LUT_N], uint32_t per,
                        uint16_t gain_x100, const uint16_t wb[SCAN_WB_CH]);

/* 兼容旧接口（不带白平衡 = wb 1000‰）：单测用它证明"旁路 == 旧公式"。 */
uint16_t scan_ccr(uint8_t lv, uint32_t per, uint16_t gain_x100);

/* ------------------------------- 电机闭环 --------------------------------
 *
 * 【唯一设定量是帧率】一帧 = 鼓转一圈，所以
 *     帧率 fps = 1e6 / T_us        （T_us 就是红外索引脉冲的间隔）
 *     目标转速 rpm = 60 × fps
 * 上位机只把 fps 换成 rpm 发下来（m<rpm>），剩下的全在这里解决：
 * 量 IR 中断的实时频率 → 算真实帧率 → 调油门 → 再量。人不需要再给任何油门。
 *
 * 状态机：
 *   IDLE → ARM（油门压最低等驱动板自检）→ SEEK（三角波扫油门找起转点）
 *        → SLOPE（起转后判"油门加大是变快还是变慢"，定死映射方向）
 *        → TRACK（小信号 PI 稳在目标转速）
 *        → FAULT（扫满仍无反馈；目标还在的话会自己重来）
 *
 * 为什么 SEEK 要来回扫：MF937 是自带驱动的成品电机，死区、斜率、起转油门都没有
 * 实测数据；这块板的 RGB 也已经证明"极性和手册可能相反"，所以不能假设"油门越大
 * 越快"，只能扫一遍看它到底在哪一段动起来。
 * 扫满 3 个来回仍然一个可信脉冲都没有才判 FAULT（这时是真的没接线/没上电）。
 * ------------------------------------------------------------------------- */
#define SCAN_MOT_ARM_MS        2000U   /* 最低油门保持时长（驱动板自检窗口） */
#define SCAN_MOT_STEP_MS         20U   /* SEEK / SLOPE / TRACK 的节拍 */
#define SCAN_MOT_SEEK_PM_STEP     2U   /* 每拍动多少 ‰（2‰/20ms = 100‰/s）。
                                        * 慢一点：找不到起转点时会一路扫到 950‰，
                                        * 250‰/s 意味着 4 s 就到满速，来不及反应；
                                        * 100‰/s 给到 9.5 s，且中途随时能停。 */
#define SCAN_MOT_SEEK_PM_MAX     950U  /* 三角波的顶点。留 5% 余量：1000‰ 时引脚是
                                        * 恒定电平，而这块驱动板是【低电平有效】，恒低
                                        * 就是满速。任何时候都要输出方波，不许输出直流
                                        * （详见 03 文档第 7 节）。 */
#define SCAN_MOT_SEEK_ROUNDS      3U   /* 扫这么多来回还没有脉冲才算失败 */
#define SCAN_MOT_SLOPE_DELTA    120U   /* SLOPE 阶段试探时加多少 ‰ */
#define SCAN_MOT_SLOPE_MS       500U   /* SLOPE 每段的稳定时间 */
#define SCAN_MOT_PM_SLEW          3U   /* 闭环输出每拍最多变化 ‰（3‰/20ms = 150‰/s）。
                                        * 切帧率时电流会冲，这里是最后一道"不许多给"
                                        * 的硬闸，别为了让响应更快而调大。 */
#define SCAN_MOT_INTEG_MAX      700    /* 积分限幅 ‰。要给够：SEEK 抓到的起转点可能
                                        * 正好在"刚起转就是高转速"的陡段上，前馈会
                                        * 偏几百‰，全靠积分把这一点补回来。 */
#define SCAN_MOT_STALL_MS      1200U   /* TRACK 里这么久没有可信脉冲 → 退回 SEEK */
#define SCAN_MOT_E_MAX           800   /* 误差限幅 rpm，防一次冲过大 */
#define SCAN_MOT_SLOW_MS        3000U  /* 扫到 ≥700‰ 还一个反馈都没有，最多再撑这么久
                                        * 就收油判故障——不许在"没反馈+高油门"里长待 */
#define SCAN_MOT_RETRY_MAX          3U /* 自动重来最多这么多次，之后要等新命令 */
#define SCAN_MOT_RETRY_MS       8000U  /* FAULT 之后多久自己重来一遍。
                                        * 台架上很实用：红外/电机插上去的那一刻，
                                        * 不用重新上电、不用再发命令，它自己会重新找起转点。 */
#define SCAN_MOT_PM_MAX          950U   /* 同上：闭环也不许把引脚推成恒定电平 */

/* ---- 目标转速梯度（治"切帧率时拉太猛"）----
 *
 * 【为什么要有这一层】若 m<rpm> 直接把 rpm_t 改成新值，PI 一拍就看见 2100 rpm 的
 * 误差，积分一路顶到 +700‰、输出冲到 950‰ —— 不管电机实际需不需要。现在
 * rpm_goal 是"命令要的"，rpm_t 是"真正喂给 PI 的"，按下面两个梯度爬：PI 永远
 * 只看到一点点误差，油门自然跟着平滑走。
 *
 * 单位 rpm/s。换算：
 *   300 → 2400 rpm  约 3.5 s（600/s）
 *   1200 → 1800 rpm 约 1.0 s
 *   2400 → 300 rpm  约 2.3 s（900/s）
 *
 * 运行时可用 J<n> / j<n> 改，不用重编。
 * 注意：降速也走梯度，所以 m0 / s 不是"立刻断油门"，从 2400 rpm 停下来要 2~3 s；
 * 真要立刻断油门发 S（大写）。
 * ------------------------------------------------------------------------- */
#define SCAN_MOT_RPM_UP_S        600U  /* 升速梯度 rpm/s */
#define SCAN_MOT_RPM_DOWN_S      900U  /* 降速梯度 rpm/s（停机也走这条） */

typedef enum {
  SCAN_MOT_IDLE = 0,
  SCAN_MOT_ARM,
  SCAN_MOT_SEEK,
  SCAN_MOT_SLOPE,
  SCAN_MOT_TRACK,
  SCAN_MOT_FAULT
} scan_mot_st;

typedef struct {
  uint8_t  st;
  /* dir = 0（默认）：油门 0 → CCR = 0 → 引脚恒高 → 停。
   * dir = 1：映射反过来（CCR = per − CCR），油门 0 → 引脚恒低 = 满速，别用错。
   *
   * 实测定死：这块驱动板【低电平有效】。把停机电平写成恒低，上电就是满油门，
   * 所以默认 0 —— 停机永远落在"恒高"这一侧。
   * SLOPE 阶段会实测复核一次，但只有 autodir = 1 时才允许自动翻转；默认 0：
   * 极性一旦实测确认，就不要再让它自己猜，误判一次就是把停机值变成满油门。
   * app.c 的 mot_apply() 按这一位决定 CCR 怎么算，本文件只管逻辑。 */
  uint8_t  dir;
  uint8_t  up;           /* SEEK：1 = 正在加油门，0 = 正在收油门 */
  uint8_t  n_pulse;      /* 本轮 SEEK/SLOPE 里收到的可信脉冲数 */
  uint8_t  slope_step;   /* SLOPE 子步骤：0 基线 / 1 试探 / 2 已判定 */
  uint8_t  autodir;      /* 1 = 允许 SLOPE 阶段自动翻转映射方向。默认 0：
                          * 这块板的极性已经两次实测定死（低电平有效），
                          * 再让它自动翻，一旦误判就是把停机值变成满油门。 */
  uint16_t rpm_goal;     /* 命令直接要的目标（阶跃进来） */
  uint16_t rpm_t;        /* 真正喂给 PI 的目标，按 rpm_up_s / rpm_down_s 逼近 rpm_goal */
  uint16_t rpm_up_s;     /* 升速梯度 rpm/s */
  uint16_t rpm_down_s;   /* 降速梯度 rpm/s */
  uint16_t rpm_now;      /* 最近一次由 IR 周期算出的转速（0 = 没有测量） */
  uint16_t pm;           /* 当前油门输出 ‰ */
  uint16_t ff;           /* 前馈：SEEK 找到的起转油门 */
  uint16_t seek_pm;      /* SEEK 的三角波当前位置 */
  uint16_t rpm_base;     /* SLOPE 基线转速 */
  int32_t  integ;        /* 积分项 ‰（= i_raw/1e6，只是给人看/打印用的视图） */
  int32_t  i_raw;        /* 积分项的累计原值，单位 ‰×1e6。
                          * 为什么要单独存：每次增量只有 ki×e×dt ≈ 0.8‰，
                          * 直接用 ‰ 做整数加法会被整除成 0，积分永远不起来。 */
  int32_t  kp_milli;     /* ‰/rpm × 1000 */
  int32_t  ki_milli;     /* ‰/(rpm·s) × 1000 */
  uint32_t t_arm;
  uint32_t t_step;
  uint32_t t_slew;       /* SLOPE 阶段油门斜坡的上一拍时刻 */
  uint32_t t_idx;        /* 最近一次【被接受的】索引脉冲的时刻 */
  uint32_t t_fault;      /* 进 FAULT 的时刻（自动重试用） */
  uint32_t t_high;       /* 第一次扫过 700‰ 的时刻，0 = 还没到过 */
  uint8_t  n_round;      /* SEEK 已经扫了几个来回 */
  uint8_t  n_retry;      /* 已经从 FAULT 里自动重来过几次 */
  uint32_t n_fault;
  uint32_t n_track;
} scan_mot_t;

void     scan_mot_init(scan_mot_t *m);
void     scan_mot_arm(scan_mot_t *m, uint32_t now_ms);
void     scan_mot_stop(scan_mot_t *m);                   /* 立刻收油（安全口） */
void     scan_mot_coast(scan_mot_t *m);                  /* 按梯度减速到 0，再进 IDLE */
void     scan_mot_set_rpm(scan_mot_t *m, uint16_t rpm);  /* 只写 rpm_goal，不阶跃 */
void     scan_mot_set_pi(scan_mot_t *m, int32_t kp_milli, int32_t ki_milli);
void     scan_mot_set_slew(scan_mot_t *m, uint16_t up_s, uint16_t down_s);

/* 每 10 ms 调一次即可（内部按 STEP_MS 自己分频）。
 *   t_us     : 最近一次【被接受的】索引间隔（实测值，建议传 EMA 后的值），
 *              **0 = 目前没有有效测量**。绝不能拿"标称 50 ms"来顶替：
 *              那会让 PI 以为已经稳在 1200 rpm，误差 0、油门一动不动。
 *   have_idx : 自上次调用以来是否收到过【被接受的】索引脉冲（毛刺不算）
 * 返回这一拍该输出的油门 ‰。 */
uint16_t scan_mot_step(scan_mot_t *m, uint32_t now_ms, uint32_t t_us, uint8_t have_idx);

/* 索引脉冲被"故意屏蔽"期间（失锁注入，串口 b<ms>）每拍调一次：
 * 把"多久没有可信脉冲"的计时停住。不调的话 TRACK 在 SCAN_MOT_STALL_MS(1200 ms)
 * 之后会自己退回 SEEK 去扫油门 —— 那正好破坏了"屏蔽期间占空比不变"这个前提。
 * 它只动 t_idx，不改 rpm_goal / pm / 积分，所以屏蔽结束时油门还是原值。 */
void     scan_mot_hold_index(scan_mot_t *m, uint32_t now_ms);
uint16_t scan_mot_rpm(uint32_t t_us);
const char *scan_mot_name(uint8_t st);

/* IR 周期 → 帧率 ×100（19.97 fps 打印成 1997）。给状态行用。 */
uint32_t scan_t_us_to_fps_x100(uint32_t t_us);

#ifdef __cplusplus
}
#endif

#endif /* __SCAN_H */
