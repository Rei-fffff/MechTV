/* ============================================================================
 * app.c —— 设备层：上位机推图 + 索引同步 + 像素引擎 + 电机闭环调度
 *
 * 这一层只做三件事：读寄存器、写寄存器、按顺序调下面五层（core / proto / scan /
 * audio / wire）。所有"该输出什么"的决定都在那些层里 —— 这里不做协议解析、
 * 不做时序判定、不做 PI 运算。
 *
 * 数据通路（一帧的一生）：
 *
 *   PC ──串口 921600──► DMA2_Stream5 环形缓冲
 *                          │ 主循环按 NDTR 差值取出新字节
 *                          ▼
 *                    wire_feed() 按包头分三路
 *                          │ AA 55
 *                          ▼
 *                    proto_rx_byte() 状态机（找 AA55 / 收 600B / 验 CRC）
 *                          │ 校验通过
 *                          ▼
 *                    写进"空闲缓存" ──► s_pend（待提交）
 *                          │ 索引脉冲（PB8 上升沿）那一刻
 *                          ▼
 *                    s_active = s_pend（一条赋值，画面不会撕裂）
 *                          │ 每个 TIM1 更新（8 kHz = 每 125 µs 一个像素槽）
 *                          ▼
 *                    PE9/PE11/PE13 三路 PWM ──► P-MOS ──► 灯芯
 *
 * 为什么帧切换必须卡在索引脉冲上：像素引擎是从"帧起点"一格格往下推的，中途换缓冲
 * 会让这一帧一半旧图一半新图（撕裂）。
 *
 * 音频走同一根线：AA 55 图像帧、AA 56 音频包、文本命令由 wire.c 按包头分流 ——
 * 图像/文本进 proto.c，音频进 audio.c 的环形缓冲，再由 TIM6(16 kHz) 触发
 * DAC1(PA4) + DMA1_Stream5 连续播放。三路互不干扰。
 * 出声只有两个来源：A1（受控播放）和 P（提示音）；收到音频包不会自动出声。
 *
 * 中断里做事的三处（其余都在主循环）：HAL_GPIO_EXTI_Callback（索引）、
 * app_tim1_uev（像素）、dac_fill（音频），外加 USB 中断里的 app_cdc_rx_push。
 * 它们各自的约束写在对应函数上。
 * ========================================================================== */
#include "app.h"

#include "main.h"
#include "audio.h"
#include "core.h"
#include "proto.h"
#include "scan.h"
#include "wire.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "dac.h"

#include <stdio.h>
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* ============================ 0. 可调参数 ============================ */

/* 三条"别让一次脏测量把闭环带崩"的硬约束，分布在两个文件里，改动时一起看：
 *   1. core.c 给索引间隔加了绝对物理下限 CORE_IDX_T_MIN_US（10 ms）：
 *      电机 PWM 耦合进来的假边沿不再被"失锁恢复"分支原样采纳。
 *   2. scan.c 的 TRACK 挡住两种脏测量：t_us == 0（没新测量）和跳变 > 50% 的。
 *   3. idx_meas_valid()：测量有效窗口用失锁门限（1.4×T+3 ms），不写死 200 ms，
 *      否则会和 5 fps 档（一圈正好 200 ms）撞车。
 */
#define APP_VER              "P2H-v13"     /* v13 = 二次标定：默认 1000/925/700, g100 */

/* 串口：PC 端面板默认 921600（BAUD_LIST 第一项）。改了这里 PC 也要跟着改。 */
#define APP_BAUD             921600U

/* DMA 接收环形缓冲。20 fps × 608 B = 12.2 kB/s，主循环最慢 1 ms 醒一次，
 * 2048 B 够顶 160 ms 的卡顿。必须是 2 的幂，取模才能变成位与。 */
#define APP_RX_DMA_LEN       2048U

/* USB CDC 接收环形缓冲（核心板 Type-C 枚举出来的虚拟串口）。
 * 为什么单独一条：本机没有独立 USB-TTL，上位机只能走这条 CDC。
 * 4096 B 能一次吞下 6 帧 608 B，主循环再慢也不会把整帧挤掉。 */
#define APP_CDC_RING         4096U

/* ---- 音频（DAC1/PA4 + TIM6 + DMA1_Stream5）三个必须记住的数 ----
 *
 *   APP_AUD_TIM6_ARR     : 采样节拍。TIM6 时钟 = 84 MHz（APB1 42 MHz ×2），
 *                          84e6/(5249+1) = 16 000 Hz 整。DAC 每来一次触发搬一个
 *                          样本，所以"还原 16 kHz 采样率"只有一个前提：触发就是
 *                          16 kHz。CubeMX 生成的 10499 是 8 kHz，会把所有音频压低
 *                          一个八度（听着发闷、像慢放），所以这里是运行时改 ARR。
 *   APP_AUD_DMA_SAMPLES  : DMA 缓冲长度，单位是【半字】不是字节。1024 半字 = 2 KB
 *                          = 64 ms。
 *   APP_AUD_DMA_HALF     : 半缓冲 = 一次回调填 512 个样本 = 32 ms 的音频。
 *
 * 缓冲必须放普通 SRAM（0x2000_0000）。CCM(0x1000_0000) 是 CPU 私有的，DMA1 根本
 * 读不到，放进去不会报错，只会一直播 0 —— 那种坑最难查。
 */
#define APP_AUD_TIM6_ARR     5249U
#define APP_AUD_DMA_SAMPLES  1024U
#define APP_AUD_DMA_HALF     512U
#define APP_AUD_DAC_SHIFT    4U        /* 8 bit → 12 bit：sample << 4 */

/* 提示音收尾要等几个 DMA 半缓冲才敢停 DAC/TIM6。
 * 为什么不是"响完立刻停"：dac_fill() 写进去的那一半要 32 ms 之后才开始播，
 * 提示音结束时最后写进去的部分（含淡出尾巴）其实还在缓冲里排着队；立刻
 * aud_stop() 会把它掐掉，那就是一声"咔"。等 2 次（64 ms）覆盖一个完整周期，
 * 代价只是"响完再静 64 ms"，人耳察觉不到。 */
#define APP_AUD_DMA_DRAIN    2U

/* 相位 offset（单位：像素槽）。索引脉冲到"第 0 列真正进入视窗"之间有一个
 * 固定的几何/电气延时，用这个整数去补。为什么默认 1 而不是 0：
 * TIM1 的 CCR 是预装载的，中断里写进去的值要到【下一个】更新事件才生效，
 * 于是"写第 k 个像素"实际显示在"第 k+1 个槽"。默认 1 正好抵掉这一格。
 * 剩下的机械相位现场用 f<n> 命令微调（调到单列图案竖直、边缘不歪）。 */
#define APP_PIX_OFFSET_DEF   1U

/* 亮度增益 ×100：100 = 1.00×，上限 400。
 * 默认 100 = 不加增益，全交给白平衡那组数决定。
 * （历史：一度用过 106 配 1000/314/164；2026-12-05 二次标定后回到 100 配 1000/925/700。） */
#define APP_GAIN_DEF         100U

/* ---- RGB 通道顺序：默认【不交换】----
 *
 * 这块板上"哪一路是哪颗灯珠"跟丝印/网表一致，一个都不换：
 *   PE9(CH1)  → Q1 → R5 → H7 第 4 脚（丝印 R）
 *   PE11(CH2) → Q2 → R6 → H7 第 2 脚（丝印 G）
 *   PE13(CH3) → Q3 → R7 → H7 第 1 脚（丝印 B）
 *
 * 【别用交换去"修颜色"】颜色不对先查 scan.h 的 SCAN_LED_CCR_INVERT —— 极性写反会把
 * 一张正片显示成负片，红才会跑成黄/青。判据：纯色整幅（全红/全绿/全蓝）出红/绿/蓝；
 * 只要有一路出双色，先查极性。
 *
 * 0 = 不交换（当前）；1 = R/B 对调（只留给"换灯芯/换线"的极端情况）。
 * 运行时也能用串口 K0 / K1 切，不用重烧。
 */
#define APP_LED_SWAP_RB      0

/* 上电显示哪张本地图案（没收到 PC 帧时用它） */
#define APP_PAT_DEF          ((uint8_t)SCAN_PAT_BARS)

/* 多久没收到 PC 的合法帧就回落本地图案 */
#define APP_FRAME_TIMEOUT_MS 2000U

/* 电机制式：0 = 20 kHz 低电平占空比（MF937 内置驱动，一阶段验过） */
#define APP_MOT_MODE         0

/* 上电是否自动起转。**必须是 0**。
 * 驱动板是低电平有效，只要上电自动 arm，SEEK 就会把油门扫上去，鼓在"没人命令"的
 * 情况下自己转。现在的规矩是：没收到上位机的 m<rpm>（= 用户设的帧率）之前，
 * 电机一动不动。（app_loop 里那段 #if 是留给临时想自动起转的开关。） */
#define APP_MOT_AUTO_ARM     0

/* STATUS(PE5 / 板上 STATUS 双针) 的唯一职责：
 *   **收到一次红外中断就闪一下，闪完就灭。**
 * 锁定/失锁/心跳一概不往这颗灯上画 —— 那样做指示灯会和图像状态搅在一起，看不出
 * 到底是谁在亮。三路 RGB(PE9/PE11/PE13) 只归像素引擎，这里一个字都不许写。
 *
 * APP_LED_PULSE_MS 单位 ms，分辨率 1 ms（HAL_GetTick）：
 *   4 ms：20 fps 下占空比 8%，肉眼是"一下"，示波器也抓得住；40 fps（25 ms 一圈）
 *   时 16%，仍然不会糊成常亮。超过 20 ms，帧率一高就常亮，别改大。
 */
#define APP_LED_PULSE_MS     4U

/* ============================ 1. 状态 ============================ */

/* --- 索引 --- */
static core_idx_t  s_idx;
static volatile uint32_t s_exti_cnt;
static volatile uint8_t  s_idx_evt;      /* 自上次电机节拍以来收到过索引 */

/* 相位重置时被吃掉的"迟到更新事件"次数（状态行 uif=）。
 * 这个数【不是错误】——它记录"这一圈本来会发生一次像素抢跑（整幅左跳一格），
 * 现在被清标志吃掉了"。它持续增长而画面不跳，就证明抖动确实出自这个竞态、
 * 且已经被消除。它一直是 0，说明转速太稳没撞上，那抖动另有原因。 */
static volatile uint32_t s_uif_swallow;

/* --- 帧三级缓存 ---
 * 为什么是 3 块而不是 2 块：一块正在显示（active）、一块等着下一个索引提交
 * （pending），还要有一块给正在到达的新帧写。只有 2 块时，"新帧"没有地方落，
 * 只能写进 pending 里 —— 而 pending 随时可能被索引中断提成 active，就会撕裂。 */
static uint8_t        s_buf[3][PROTO_DATA_BYTES];
static const uint8_t *volatile s_active;        /* 只在 EXTI 里写，其余地方读 */
static const uint8_t *s_pend;
static volatile uint8_t s_pend_ready;

/* --- 收帧 --- */
static proto_rx_t     s_rx;
static uint8_t        s_sink[PROTO_DATA_BYTES]; /* 3 块都占着时的丢弃区 */
static uint8_t        s_st[PROTO_DATA_BYTES];   /* 自检用的临时区 */
static DMA_HandleTypeDef s_hdma_rx;
static uint8_t        s_dma_buf[APP_RX_DMA_LEN];
static uint16_t       s_dma_pos;
static uint32_t       s_rx_bytes;
static uint32_t       s_fr_ok;                  /* 收到的合法帧数 */
static uint32_t       s_fr_drop;                /* 收到但没地方放、被丢掉的帧数 */
static uint32_t       s_seq_last;
static uint8_t        s_seq_have;
static uint32_t       s_bad_run;                /* 连续坏帧计数（>50 提示波特率/接线） */

/* --- 音频 ---
 * s_ring   ：4096 B 样本环形缓冲，主循环写（audio_rx 收包）、DMA 回调读
 * s_audio  ：音频包状态机（AA 56 / LEN / SEQ / DATA / CRC）
 * s_wire   ：同一根线上的三路分流（图像 AA55 / 音频 AA56 / 文本行）
 * s_aud_en ：1 = "受控播放态"（A1 生效）。只有它为 1 时 dac_fill() 才从环形缓冲
 *            取样本、也只有它为 1 时 aud_check() 才不计提示音收尾。
 *            它不负责起播 —— 起播只认 A1。
 * s_aud_on ：DMA + TIM6 是否真的在跑；状态行的 aud= 直接反映它
 * s_aud_ur ：半缓冲没被填满的次数（每次 = 32 ms 静音，听感上是"一顿"）。
 *            只在受控播放态且有包进来过时计，见 dac_fill()。 */
static audio_ring_t   s_ring;
static audio_rx_t     s_audio;
static wire_t         s_wire;
static uint16_t       s_dac_dma[APP_AUD_DMA_SAMPLES];   /* 2 KB，普通 SRAM（DMA1 到不了 CCM） */
static uint8_t        s_dac_tmp[APP_AUD_DMA_HALF];      /* 取样本的临时区，只有 CPU 碰 */
static volatile uint8_t  s_aud_en;                      /* 上电必须为 0：不发 A1 就不出声 */
static volatile uint8_t  s_aud_on;
static volatile uint32_t s_aud_ur;
static volatile uint32_t s_aud_fill;                    /* 回调次数：证明 DMA 真在跑 */
static uint8_t        s_aud_dma_warned;
static volatile uint32_t s_aud_rx_ms;                   /* 最近一次收到合法音频包的时刻 */

/* --- 提示音 ---
 * s_beep        ：正弦发生器的状态（相位/包络/位置），只有 dac_fill() 推进它
 * s_beep_req/_on：P 命令写下的"从头播一次"请求，由 dac_fill() 取走
 *                 （为什么不在 cmd_line 里直接 start：见 case 'P' 的说明）
 * s_beep_st     ：0 = 没在响；1 = 正在响；2 = 响完了，正在等 DMA 把尾巴放完
 * s_beep_n      ：累计下发过几次提示音（状态行 bpn=）
 * s_beep_drain_fill：进入 2 的那一刻 s_aud_fill 的值，用来数"过了几个半缓冲" */
static audio_beep_t      s_beep;
static volatile uint32_t s_beep_req;
static volatile uint8_t  s_beep_req_on;
static uint8_t           s_beep_st;
static uint32_t          s_beep_drain_fill;
static uint32_t          s_beep_n;

/* --- 红外/索引这条线的电平观测（诊断用）---
 * s_ir_lvl       ：PB8 当前电平（1 = 没有光/被挡住，0 = 收到光）
 * s_ir_low_seen  ：上电以来有没有见过低电平（做过一次"挡住/短接"就会置 1） */
static uint8_t        s_ir_lvl;
static uint8_t        s_ir_low_seen;
/* FG(PB7) 边沿计数：只做诊断用。板上 R9 把 FG 上拉到 3V3，
 * 电机转起来 FG 就会被驱动板拉低；主循环轮询计边沿，就能回答"电机到底转没转"，
 * 不用示波器也不用听声音。FG 到 PB7 是这块板本来就有的连线，不改硬件。 */
static uint32_t       s_fg_cnt;
static uint8_t        s_fg_last;

/* --- USB CDC 收帧（核心板 Type-C）---
 * 单生产者/单消费者：head 只在 USB 中断里改，tail 只在主循环里改，
 * 两个都是 16 位且缓冲区是 2 的幂，所以不需要关中断也不会读撕裂。 */
static uint8_t           s_cdc_ring[APP_CDC_RING];
static volatile uint16_t s_cdc_head;
static volatile uint16_t s_cdc_tail;
static uint32_t          s_cdc_bytes;           /* CDC 累计收到多少字节（诊断用） */

/* --- 显示 --- */
/* 3×16 亮度表：lut[通道][级数]，通道顺序 = scan.h 的 SCAN_WB_CH（0=R PE9、
 * 1=G PE11、2=B PE13，物理灯芯口径）。三路共用一张表会让同一级数下绿/蓝明显比红
 * 亮、合成色全部偏绿蓝，所以每通道各一张。
 * 表只在建表时算（gain + wb），像素中断里只做两次查表，没有乘法。 */
static uint16_t s_lut[SCAN_WB_CH][SCAN_LUT_N];
/* 每通道白平衡系数（‰，0..1000）。默认按实机标定 R:G:B = 15:6:4 折算，
 * W 命令可在运行时改；1000/1000/1000 = 旁路（回到旧行为）。 */
static uint16_t s_wb[SCAN_WB_CH] = { SCAN_WB_DEF_R, SCAN_WB_DEF_G, SCAN_WB_DEF_B };
static volatile uint16_t s_pix;                 /* 下一槽要装载的像素号 */
static uint16_t s_offset = APP_PIX_OFFSET_DEF;  /* 相位补偿（槽）。50 列时会到 0..799，
                                                 * 必须是 uint16 —— 以前是 uint8，>255 会被截断 */
static uint16_t s_gain   = APP_GAIN_DEF;
/* L 命令：把三路 RGB 压在一个固定亮度级上，绕过图案/帧/索引。
 * 用途只有一个：灯芯到底哪种极性才对，用它 30 秒就能看出来。 */
static uint8_t  s_led_hold;
/* L<r>,<g>,<b> 单通道：三路各带自己的 CCR。
 * 存三个 CCR 是为了像素中断能直接写；另外存一份"级数"（s_led_hold_lv），这样 W 改了
 * 白平衡（或索引重建了表）之后能把这三个 CCR 按新表重算一遍。 */
static uint16_t s_led_hold_r;
static uint16_t s_led_hold_g;
static uint16_t s_led_hold_b;
static uint8_t  s_led_hold_lv[SCAN_WB_CH];
/* R/B 通道顺序的运行时开关（串口 K 命令改，像素中断里读，8 bit 原子）。
 * 默认必须与一阶段一致（不交换）。留着它只为"换灯芯/换线"这种极端情况能当场切，
 * 别拿它修颜色 —— 颜色不对先查 scan.h 的 SCAN_LED_CCR_INVERT。 */
static volatile uint8_t s_swap_rb = APP_LED_SWAP_RB;
/* n 命令：无索引自由运行。没有红外脉冲时也能出图（像素走 TIM1 自己的 8 kHz，
 * 帧边界用 s_pix 回绕代替索引）。用途：红外没修好时先验灯芯/图案/上位机推流。 */
static uint8_t  s_free;
static volatile uint8_t s_blank = 1U;           /* 1 = 全黑（没锁 / 还没起转） */
static uint8_t  s_pat    = APP_PAT_DEF;
static uint32_t s_last_frame_ms;
static uint32_t s_frames;                       /* 索引提交过的帧数 */
static uint32_t s_per;                          /* 当前像素周期计数数（ARR+1） */
static volatile uint8_t s_sync_cnt;             /* SYNC 测试脚高电平还剩几槽 */

/* 画面从哪来：
 *   SRC_PC  —— 跟着上位机走（自己推来一帧就显示一帧）
 *   SRC_PAT —— 显示本地测试图案
 * s_src_forced = 1 表示是用户按 KEY1 主动要看的图案，这时 PC 帧不许抢回来；
 * 否则（比如掉帧 2 s 自动回落的图案）PC 一恢复就自动切回去。 */
#define SRC_PC   0U
#define SRC_PAT  1U
static uint8_t  s_src = SRC_PAT;
static uint8_t  s_src_forced;
static uint8_t  s_pat_shown;                    /* 当前画面是不是本地图案 */

/* --- 按键 / 灯 --- */
static core_key_t s_key[3];

static volatile uint32_t s_led_until_ms;
static uint8_t    s_led_blink;      /* 锁定灯模式 / E 命令自检用 */
static uint32_t   s_blink_ms;
static uint8_t    s_led_test_n;     /* E 命令：还要翻转几次 */

/* --- 电机 --- */
static scan_mot_t s_mot;
static uint32_t   s_mot_tick;
static uint16_t   s_duty_pm;
static uint8_t    s_open_en;                    /* 1 = 手动油门 */
static uint16_t   s_open_pm;
static uint8_t    s_sweep;                      /* 1 = 台架扫描（不看索引的纯开环） */
static uint16_t   s_sweep_pm;
static uint32_t   s_sweep_t;
static uint8_t    s_mot_st_last;                /* 状态一变化就打一行日志 */
static uint32_t   s_arm_at_ms;                  /* 上电后延迟自动 arm 的时刻，0 = 已处理 */

/* --- 其它 --- */
static uint32_t s_status_ms;
static uint32_t s_boot_ms;
static uint8_t  s_warned_bad;

/* ============================ 2. 小工具 ============================ */

static void led_set(uint8_t on)
{
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin,
                    (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void lock_set(uint8_t on)
{
  HAL_GPIO_WritePin(LOCK_GPIO_Port, LOCK_Pin,
                    (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void cs_enter(uint32_t *save)
{
  *save = __get_PRIMASK();
  __disable_irq();
}

static void cs_exit(uint32_t save)
{
  __set_PRIMASK(save);
}

/* ============================ 3. printf 重定向 ============================
 * USART1(PA9/PA10) + USB CDC(核心板 Type-C)。CDC 按行缓冲：CDC_Transmit_FS 不拷贝
 * 数据，它把调用者的指针直接交给 USB 外设，所以必须攒够一行再整包发。
 * 主机没枚举完就整行丢掉，绝不死等（否则主循环会被一个没插的 USB 卡住）。
 *
 * APP_CDC_TX_SIZE = 448：状态行实测约 400 字节，448 让整行一次发出去，代价 448 B RAM。
 * 若一行超过 448（只会在"所有计数器同时逼近 2^32"时出现），会被切成两次 CDC 传输，
 * 第二次万一拿到 USBD_BUSY，那一截就被静默丢掉 —— 上位机看到半行。
 * ========================================================================= */
#define APP_CDC_TX_SIZE 448U

static uint8_t  s_cdc_tx[APP_CDC_TX_SIZE];
static uint16_t s_cdc_len;

static void cdc_tx_flush(void)
{
  USBD_CDC_HandleTypeDef *hcdc;
  uint32_t guard = 0U;

  if (s_cdc_len == 0U) {
    return;
  }
  hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if ((hcdc == NULL) || (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)) {
    s_cdc_len = 0U;
    return;
  }
  if (CDC_Transmit_FS(s_cdc_tx, s_cdc_len) == USBD_OK) {
    while ((hcdc->TxState != 0U) && (++guard < 2000000UL)) {
      /* 等 USB 取走这一包 */
    }
  }
  s_cdc_len = 0U;
}

int __io_putchar(int ch)
{
  uint8_t c = (uint8_t)ch;

  (void)HAL_UART_Transmit(&huart1, &c, 1U, 5U);

  if (s_cdc_len < APP_CDC_TX_SIZE) {
    s_cdc_tx[s_cdc_len] = c;
    s_cdc_len++;
  }
  if ((c == (uint8_t)'\n') || (s_cdc_len >= APP_CDC_TX_SIZE)) {
    cdc_tx_flush();
  }
  return ch;
}

int __io_getchar(void)
{
  return -1;
}

/* ============================ 4. 像素引擎 ============================ */

/* 把 16 级亮度编译成 3×16 个 CCR。per = ARR+1。
 * 三路各用自己的白平衡系数（s_wb），逐通道各一张表 —— 这里算完，中断里只查表。
 * 只能在"比像素中断更高优先级"的上下文里调用（EXTI）或关中断调用（主循环），
 * 否则像素中断可能读到重建了一半的表。 */
static void lut_build(uint32_t per)
{
  scan_lut_build(s_lut, per, s_gain, s_wb);
}

/* 把 s_led_hold_lv[]（L 命令记下的级数）按当前 3×16 表重算成 CCR 并写出去。
 * W 改白平衡之后必须走这一下，否则 L 压着的那三路还停在旧表的数上；
 * 单通道 L<r>,<g>,<b> 与 L<n> 共用这条路径 —— L<n> 只是三路级数相同，
 * 查各自的表之后自然变成 (15, 6, 4) 那种"看起来白"的组合。 */
static void led_hold_apply(void)
{
  s_led_hold_r = s_lut[0][s_led_hold_lv[0]];
  s_led_hold_g = s_lut[1][s_led_hold_lv[1]];
  s_led_hold_b = s_lut[2][s_led_hold_lv[2]];
  TIM1->CCR1 = s_led_hold_r;
  TIM1->CCR2 = s_led_hold_g;
  TIM1->CCR3 = s_led_hold_b;
}

/* 装载第 i 个像素（i = row*25+col）。
 * 这是唯一碰 TIM1->CCR 的地方，中断里直接调，必须短。
 * 位平面的三路偏移是常量（0/200/400），所以三个通道各是一次取字节 + 移位。 */
static void eng_load(uint16_t i)
{
  const uint8_t *p = s_active;
  uint16_t j;
  uint8_t  sh;
  uint8_t  r;
  uint8_t  g;
  uint8_t  b;

  if (s_led_hold != 0U) {
    /* L 系列命令把三路压死：不看图案、不看索引。
     * 单通道（L<r>,<g>,<b>）时三路各用各的 CCR，同亮度（L<n>）时按各自的表查。 */
    TIM1->CCR1 = s_led_hold_r;
    TIM1->CCR2 = s_led_hold_g;
    TIM1->CCR3 = s_led_hold_b;
    return;
  }
  if ((p == NULL) || (s_blank != 0U)) {
    /* 0 级 = 黑场。lv=0 在 scan_level() 里被硬规则①钉成 0，所以三路都是 CCR=per；
     * 仍按通道各查各的表，保证"每一路只看自己的表"这条规则不被绕过。 */
    TIM1->CCR1 = s_lut[0][0];
    TIM1->CCR2 = s_lut[1][0];
    TIM1->CCR3 = s_lut[2][0];
    return;
  }

  j  = (uint16_t)(i >> 1);
  sh = (uint8_t)(((i & 1U) != 0U) ? 0U : 4U);
  r  = (uint8_t)((p[j] >> sh) & 0x0FU);
  g  = (uint8_t)((p[(uint16_t)PROTO_PLANE_BYTES + j] >> sh) & 0x0FU);
  b  = (uint8_t)((p[(uint16_t)(2U * PROTO_PLANE_BYTES) + j] >> sh) & 0x0FU);

  /* 通道顺序见 APP_LED_SWAP_RB 的注释：默认 0（与一阶段一致，不交换）。
   * 白平衡系数跟着【物理灯芯/引脚】走，不跟着图上的颜色走：
   * 交换只改"哪一路的位平面喂给哪个引脚"，表号仍然按引脚所属通道取
   * （PE9 是 B 灯 → s_lut[2]，PE13 是 R 灯 → s_lut[0]），所以 K1 不改变系数归属。
   * 别处（L 命令、黑场）三路同值，不受影响。串口 K0 / K1 切换。 */
  if (s_swap_rb != 0U) {
    TIM1->CCR1 = s_lut[2][b];   /* PE9  → 灯芯的 B（仅"换灯芯/换线"时才这么用） */
    TIM1->CCR2 = s_lut[1][g];
    TIM1->CCR3 = s_lut[0][r];   /* PE13 → 灯芯的 R */
  } else {
    TIM1->CCR1 = s_lut[0][r];   /* PE9  → 灯芯的 R（一阶段口径，当前） */
    TIM1->CCR2 = s_lut[1][g];
    TIM1->CCR3 = s_lut[2][b];   /* PE13 → 灯芯的 B */
  }
}

/* TIM1 更新中断（8 kHz），由 stm32f4xx_it.c 的 USER CODE 区调用。
 * 一个中断 = 一个像素槽 = 一个 PWM 周期。
 * 这里改 CCR 是【立即生效】的（tim.c 没开 OCxPE 预装载，CubeMX 默认就不开），
 * 所以本拍写进去的就是紧接着那个槽的亮度。帧首对齐只由 EXTI 里的 s_offset 负责，
 * 别在这里再加减。 */
void app_tim1_uev(void)
{
  s_pix = (uint16_t)(s_pix + 1U);
  if (s_pix >= (uint16_t)PROTO_PX) {
    s_pix = 0U;
    /* 自由运行：没有索引脉冲时，用"扫完一帧"当帧边界提交新帧 */
    if ((s_free != 0U) && (s_pend_ready != 0U)) {
      s_active     = s_pend;
      s_pend_ready = 0U;
      s_frames++;
    }
  }
  eng_load(s_pix);

  /* SYNC：帧起点拉高，两个槽后拉低（示波器用来对 IDX 的相位） */
  if (s_sync_cnt != 0U) {
    s_sync_cnt--;
    if (s_sync_cnt == 0U) {
      GPIOE->BSRR = (uint32_t)SYNC_Pin << 16;      /* 置低 */
    }
  }

  /* ROW：行边界方波（25 槽 = 3.125 ms 半周期）。纯输出脚，拔了也不影响成像。 */
  if (((s_pix / (uint16_t)SCAN_W) & 1U) != 0U) {
    GPIOE->BSRR = ROW_Pin;
  } else {
    GPIOE->BSRR = (uint32_t)ROW_Pin << 16;
  }
}

/* ============================ 5. 帧缓存（主循环侧） ============================ */

/* 找一块既不是 active、也不是 pending、也不是"当前这一帧正在往里写"的缓存。
 *
 * 第三个条件（s_rx.dst）最容易漏：解析器在两个事件之间会一直往同一块缓存里写，
 * 如果这块缓存被 pattern_show() 借走并提交成 pending，等它变成 active 时，
 * 正在到达的下一帧就会直接写进正在显示的那块 —— 画面出现一条随机花带。
 * 三块都不空就返回 NULL（调用方改用 s_sink 丢弃，宁可丢帧也不撕裂）。 */
static uint8_t *buf_free(void)
{
  const uint8_t *a;
  const uint8_t *p;
  const uint8_t *d;
  uint32_t save;
  uint8_t  k;

  cs_enter(&save);
  a = s_active;
  p = (s_pend_ready != 0U) ? s_pend : NULL;
  d = s_rx.dst;
  cs_exit(save);

  for (k = 0U; k < 3U; k++) {
    if ((s_buf[k] != a) && (s_buf[k] != p) && (s_buf[k] != d)) {
      return s_buf[k];
    }
  }
  return NULL;
}

/* 交给索引中断去提交。只写两个字节，关中断几十个周期。 */
static void buf_publish(uint8_t *b)
{
  uint32_t save;

  cs_enter(&save);
  s_pend       = b;
  s_pend_ready = 1U;
  cs_exit(save);
}

/* 显示一张本地图案。返回 1 = 已经提交给索引中断；0 = 三块缓存都占着，稍后再试
 * （上位机正在猛推帧时会出现，下一次帧边界腾出来就成功了）。 */
static uint8_t pattern_show(uint8_t pat)
{
  uint8_t *dst = buf_free();

  s_pat = pat;
  if (dst == NULL) {
    return 0U;
  }
  scan_pattern(pat, dst);
  buf_publish(dst);
  s_pat_shown = 1U;
  return 1U;
}

/* ============================ 5b. 音频 ============================
 *
 * 通路：串口字节 → wire_feed() 认出 AA 56 → audio_rx 攒满 256 个样本并验 CRC
 *       → push 进 s_ring(4096 B) → DMA 半满/全满回调从 s_ring 取 512 个样本、
 *       左移 4 位变成 12 位 DAC 值 → TIM6(16 kHz) 每个触发搬一个到 DAC1(PA4)
 *       → 外接 PAM8403。整条链路没有一次中断里做浮点、printf 或显存拷贝。
 *
 * 为什么要环形缓冲 + DMA 双缓冲：串口包是"一坨 256 个样本 16 ms"地到，DAC 要
 * "每 62.5 µs 一个"地平着出。中间必须有缓冲把这两件事解耦，否则主循环只要被
 * 电机/索引打断几毫秒，喇叭里就是一次断续。
 *
 * 两条硬规矩（"声音只能由命令产生"）：
 *   1. 收到音频包【不】起播。出声只有两个来源：A1（受控播放）、P（提示音）。
 *   2. 提示音在 dac_fill() 里饱和【相加】到音频样本上，不覆盖。
 * ========================================================================= */

/* 往 DMA 缓冲的某一半填数据。half = 0 填前半，APP_AUD_DMA_HALF 填后半。
 * 只在 DMA 回调里调用（中断上下文），所以：取不到数据就填中点，不打印、不等待。 */
static void dac_fill(uint16_t half)
{
  uint16_t *dst = &s_dac_dma[half];
  uint16_t  i   = 0U;
  uint16_t  n   = 0U;
  uint8_t   bp;

  /* 提示音请求先落账（P 命令只在这里真正 start，理由见 cmd_line 的 case 'P'）。
   * 放在取样本之前：这一半 512 个样本的第一个就正好是提示音的起点。 */
  if (s_beep_req_on != 0U) {
    uint32_t f = s_beep_req;

    s_beep_req_on = 0U;                 /* 先清再 start：同一条 P 不会播两遍 */
    audio_beep_start(&s_beep, f);
  }

  /* 【只有受控播放态才从环形缓冲取样本】。
   * 为什么中断里还要判这一下：提示音在"音频没放"时也要响，那时 DAC 是被提示音
   * 临时拉起来的，而环形缓冲里可能攒着几百毫秒"还没被 A1 接管"的样本（上电就
   * 一直在收包）或者 A0 之后只用来验包的样本。不挡这一下，按 P 会先吐一段旧
   * 音频出来，提示音反而听不清；挡了之后提示音就是"在中点上响"。 */
  if (s_aud_en != 0U) {
    n = audio_ring_pull(&s_ring, s_dac_tmp, APP_AUD_DMA_HALF);
    for (; i < n; i++) {
      dst[i] = (uint16_t)((uint16_t)s_dac_tmp[i] << APP_AUD_DAC_SHIFT);
    }
  }
  /* 存货不够：剩下的全部写中点（0x800 = 静音）。不重复最后一个样本——
   * 那样直流分量会留着，功放那头听着是"嗡"而不是安静。 */
  for (; i < APP_AUD_DMA_HALF; i++) {
    dst[i] = AUDIO_MID_DAC;
  }
  /* 欠载只在"受控播放态 + 真的收到过包"时计。A0 之后、纯提示音期间的空环
   * 都是正常状态，计进去只会让上位机看到的 aur 一直涨，失去诊断价值。 */
  if ((n < APP_AUD_DMA_HALF) && (s_aud_en != 0U) && (s_audio.n_ok > 0U)) {
    s_aud_ur++;
  }

  /* 提示音：饱和相加，不覆盖音频。bp 在这一半里不再重读——提示音正好在这一半
   * 播完也没关系，剩下的 audio_beep_next() 一律返回 0，相加等于没加。 */
  bp = audio_beep_active(&s_beep);
  if (bp != 0U) {
    for (i = 0U; i < APP_AUD_DMA_HALF; i++) {
      dst[i] = audio_mix_dac(dst[i], audio_beep_next(&s_beep));
    }
  }
  s_aud_fill++;
}

/* F4 HAL 的 DAC 通道 1 两个回调（名字已在 stm32f4xx_hal_dac.h 里核对过：
 *   HAL_DAC_ConvHalfCpltCallbackCh1 / HAL_DAC_ConvCpltCallbackCh1）。
 * HAL 里是 __weak 空函数，这里给出强符号就顶上去了。
 * 节拍：512 样本 / 16 kHz = 32 ms 一次。 */
void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac)
{
  (void)hdac;
  dac_fill(0U);
}

void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac)
{
  (void)hdac;
  dac_fill((uint16_t)APP_AUD_DMA_HALF);
}

/* 音频已移除：原来的 aud_start() 只被 A1 命令调用，命令改成空操作后它成了死代码，
 * 留着会触发 -Wunused-function。声音改由上位机在电脑上播放，板上不再起 DAC/TIM6。 */
/* 停播：关 DMA，把 DHR 写回中点，等下一次 TIM6 触发把它搬进 DOR，再停 TIM6。
 * 为什么不能"先停 TIM6 再写 DHR"：DAC 工作在触发模式（T6_TRGO），
 * DHR→DOR 只在触发沿发生；定时器一停，DHR 写得再对也搬不出去，
 * 输出就卡在最后一个样本上——那就是喇叭里一声"啪"的直流。
 * 16 kHz 下 1 ms 里有 16 个触发沿，等这一下足够，代价可以忽略。 */
static void aud_stop(void)
{
  (void)HAL_DAC_Stop_DMA(&hdac, DAC_CHANNEL_1);
  (void)HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, AUDIO_MID_DAC);
  HAL_Delay(1U);
  (void)HAL_TIM_Base_Stop(&htim6);
  s_aud_on = 0U;
}

/* 收到合法音频包时只做两件事：样本入环（audio_rx 里已经做了）、记下"最近收到音频
 * 包的时刻"。**绝不自己起播。**
 * 若允许"第一包到了就 aud_start()"，上位机只要还在推包（哪怕人已经点了暂停），声音
 * 就会自己回来 —— 现场结论会变成"暂停键失效"。
 * 现在出声只认两条命令：A1（受控播放）、P（提示音）。这个函数一个字都不碰 DMA/TIM6，
 * 所以"收到包"这件事在电气上不可能再产生声音。 */
static void aud_on_packet(void)
{
  s_aud_rx_ms = HAL_GetTick();
}

/* 主循环每圈调一次，管两件事：① 提示音收尾（响完 + DMA 尾巴放完之后停 DAC）；
 * ② DMA 请求被 HAL 关掉时把 aud= 降回 0（DAC DMA underrun 的错误路径会把
 * DMAEN1 清掉），否则状态行还写着 aud=1，人只会以为功放坏了。
 *
 * 【收尾为什么分两步】：dac_fill() 写进去的那一半要 32 ms 之后才开始播，所以
 * "提示音生成完"不等于"提示音放完"。先等 audio_beep_active() 落 0，再等
 * APP_AUD_DMA_DRAIN 个半缓冲（64 ms），最后才 aud_stop()。少等这一步，
 * 淡出尾巴会被掐掉，喇叭里就是一声"咔"。
 *
 * 【为什么不能在中断里 aud_stop()】：它要 HAL_DAC_Stop_DMA + 写 DHR +
 * HAL_Delay(1)（等 TIM6 把中点搬进 DOR）+ 停 TIM6，几十微秒到 1 ms 的忙等，
 * 放在 32 ms 一次的回调里会把 8 kHz 的像素中断/串口接收挤开。
 *
 * 【调用频率 = 主循环一圈一次】：app_loop() 里没有 delay，空闲时一圈几十微秒
 * （几十 kHz），所以"响完 → 记进 2"的正常延迟 ≤ 0.1 ms；最坏情况是正好赶上每秒
 * 一次的状态行 printf（约 300 字符，逐字符 HAL_UART_Transmit，约 3.5 ms）或
 * e/z 这类打印命令，一圈 5~8 ms。
 *
 * 【P 到彻底安静的整条时间线】（都以主循环一圈 ≤ 8 ms 计）：
 *   请求落账 ≤ 32 ms（等下一个半缓冲回调）+ 响 100 ms（1600 样本）
 *   + 收尾 64 ms（两个半缓冲）+ 主循环 ≤ 8 ms  ≈ 130~200 ms。
 * 其中"出声"发生在 P 之后 32~64 ms（音频正在放时快一些，需要临时起 DAC 时慢一些），
 * 听感上是一声"嘀"，不会拖成一次音频故障。 */
static void aud_check(void)
{
  /* --- ① 提示音状态机（0 没响 / 1 正在响 / 2 响完了等尾巴） --- */
  if (audio_beep_active(&s_beep) != 0U) {
    s_beep_st = 1U;                     /* 还在响（重播时也从 2 拉回 1） */
  } else if (s_beep_st == 1U) {
    /* 刚刚响完：受控播放态下不用收尾（DAC 本来就该开着放音频）；
     * 否则进 2，等 DMA 把最后写进去的那几十个样本放完。 */
    s_beep_st = (uint8_t)((s_aud_en == 0U) ? 2U : 0U);
    s_beep_drain_fill = s_aud_fill;
  }

  if (s_beep_st == 2U) {
    if (s_aud_en != 0U) {
      s_beep_st = 0U;                   /* 期间 A1 生效了：DAC 还要放音频，不能停 */
    } else if (s_aud_on == 0U) {
      s_beep_st = 0U;                   /* 已经有人停过（A0）：不用再停一次 */
    } else if ((uint32_t)(s_aud_fill - s_beep_drain_fill) >= (uint32_t)APP_AUD_DMA_DRAIN) {
      s_beep_st = 0U;
      aud_stop();
      printf("[P2H] 提示音播完：不在受控播放态，DAC/TIM6 已收（DHR=%04X）\r\n",
             (unsigned)AUDIO_MID_DAC);
    }
  }

  /* --- ② DMA 被硬件关掉 --- */
  if ((s_aud_on != 0U) && ((hdac.Instance->CR & DAC_CR_DMAEN1) == 0U)) {
    s_aud_on = 0U;
    if (s_aud_dma_warned == 0U) {
      s_aud_dma_warned = 1U;
      printf("[P2H] WARN 音频 DMA 被硬件关掉（underrun/总线错误）：发 A1 重开\r\n");
    }
  }
}

/* ============================ 6. 收帧 ============================ */

static void cmd_line(const char *s, uint8_t n);
static void probe_report(void);      /* v 命令：PA1/PA2 当电压表（实现在 §9b） */

/* 一个字节先过 wire（三路分流），再按事件分派。
 *
 * 这里不是 proto_rx_byte() 直连：同一根线上还跑着 AA 56 音频包，必须先由 wire.c
 * 按包头决定这一包归谁，否则音频样本会被当成半截帧头。
 * dst 在每个图像帧事件之后重新分配（一帧的数据必须连续写在同一块缓存里）。 */
static void rx_byte(uint8_t b)
{
  wire_ev_t ev = wire_feed(&s_wire, b);

  switch (ev) {
    case WIRE_EV_FRAME: {
      uint8_t *used = s_rx.dst;
      /* 该不该显示这一帧：正在跟 PC 走，或者虽然显示着图案但那是自动回落的 */
      uint8_t want = (uint8_t)(((s_src == SRC_PC) || (s_src_forced == 0U)) ? 1U : 0U);

      if ((want != 0U) && (used != NULL) && (used != s_sink)) {
        if ((s_src != SRC_PC) && (s_pat_shown != 0U)) {
          printf("[P2H] 收到上位机帧 -> 切回 PC 画面\r\n");
        }
        buf_publish(used);
        s_fr_ok++;
        s_last_frame_ms = HAL_GetTick();
        s_src           = SRC_PC;
        s_pat_shown     = 0U;

        if (s_seq_have != 0U) {
          uint8_t gap = (uint8_t)((s_rx.seq - s_seq_last) & 0xFFU);
          if (gap > 1U) {
            s_fr_drop += (uint32_t)(gap - 1U);   /* PC 发得比鼓快，正常 */
          }
        }
        s_seq_last = s_rx.seq;
        s_seq_have = 1U;
      } else {
        s_fr_drop++;                            /* 没有空缓存 / 用户不让它抢：这帧不要 */
      }

      s_bad_run = 0U;
      {
        uint8_t *next = buf_free();
        s_rx.dst = (next != NULL) ? next : s_sink;
      }
      break;
    }

    case WIRE_EV_BAD:
      s_bad_run++;
      if ((s_bad_run == 50U) && (s_warned_bad == 0U)) {
        s_warned_bad = 1U;
        printf("[P2H] WARN 连续坏帧 50 个：先查波特率(应 %lu)与 TX/RX 是否交叉\r\n",
               (unsigned long)APP_BAUD);
      }
      break;

    case WIRE_EV_TEXT:
      /* 注意：proto.c 在返回 TEXT 之前已经把 txt_n 清零了（它自己要把行号归零
       * 好收下一行），所以这里再看 s_rx.txt_n 永远是 0 —— cmd_line() 里的
       * "n == 0 就 return" 会把每一条命令都吞掉，串口上一个键都不响应。
       * 长度只能从已经补好 '\0' 的字符串自己量。 */
      cmd_line(s_rx.txt, (uint8_t)strlen(s_rx.txt));
      break;

    case WIRE_EV_AUDIO:
      /* 一包 256 个样本已经进了环形缓冲（audio_rx 里验过 CRC）。
       * 这里不再判断"该不该起播"，只记时刻 —— 出声只认 A1 和 P。 */
      aud_on_packet();
      break;

    case WIRE_EV_AUDIO_BAD:
      /* 音频坏包自己记在 s_audio.n_bad/n_crc 里，不并进图像那个 s_bad_run
       * （否则线上偶尔坏一包音频就会触发"连续坏帧 50 个，查波特率"那条提示）。 */
      break;

    default:
      break;
  }
}

/* 从 DMA 环形缓冲里把新到的字节取出来喂给状态机。
 * NDTR 是"还剩多少没写"，所以已写位置 = 长度 - NDTR。 */
static void rx_poll(void)
{
  uint16_t pos;
  uint16_t guard = 0U;

  /* 流没开（DMA 起失败 / 被某次 Abort 停了）时 NDTR 可能是 0 或不动，
   * 直接拿它算位置会得到 2048，等于每次都把整个缓冲区当"新数据"再吃一遍。 */
  if ((DMA2_Stream5->CR & DMA_SxCR_EN) == 0U) {
    return;
  }
  pos = (uint16_t)((uint16_t)APP_RX_DMA_LEN - (uint16_t)DMA2_Stream5->NDTR);
  if (pos >= (uint16_t)APP_RX_DMA_LEN) {
    pos = 0U;
  }
  while ((s_dma_pos != pos) && (guard < (uint16_t)APP_RX_DMA_LEN)) {
    uint8_t b = s_dma_buf[s_dma_pos];

    s_dma_pos = (uint16_t)(s_dma_pos + 1U);
    if (s_dma_pos >= (uint16_t)APP_RX_DMA_LEN) {
      s_dma_pos = 0U;
    }
    s_rx_bytes++;
    rx_byte(b);
    guard++;
  }
}

/* ---------------- USB CDC 那一路（核心板 Type-C，上位机走这条） ----------------
 *
 * 两条入口、同一个状态机：USART1 的 DMA 和 CDC 的 OUT 端点都把字节交给
 * rx_byte()，所以"上位机推图"和"串口助手敲命令"走哪条都能用。
 * 只要不同时往两个口灌数据就不会互相干扰（真的同时灌，CRC 会挡掉坏帧）。
 */

/* 在 USB 中断上下文里调用：只拷贝，不解析、不 printf。 */
void app_cdc_rx_push(const uint8_t *p, uint32_t n)
{
  uint16_t h = s_cdc_head;
  uint32_t i;

  if ((p == NULL) || (n == 0U)) {
    return;
  }
  for (i = 0U; i < n; i++) {
    uint16_t nh = (uint16_t)((h + 1U) & (uint16_t)(APP_CDC_RING - 1U));

    if (nh == s_cdc_tail) {
      break;                    /* 满了：丢最新字节，让主循环先追上来 */
    }
    s_cdc_ring[h] = p[i];
    h = nh;
  }
  s_cdc_head = h;
  s_cdc_bytes += n;
}

/* 主循环里把 CDC 缓冲抽干，喂同一个状态机。 */
static void rx_poll_cdc(void)
{
  uint16_t guard = 0U;

  while ((s_cdc_tail != s_cdc_head) && (guard < (uint16_t)APP_CDC_RING)) {
    uint8_t b = s_cdc_ring[s_cdc_tail];

    s_cdc_tail = (uint16_t)((s_cdc_tail + 1U) & (uint16_t)(APP_CDC_RING - 1U));
    s_rx_bytes++;
    rx_byte(b);
    guard++;
  }
}

/* ============================ 7. 电机 ============================ */

/* 当前使用的电机制式。APP_MOT_MODE 只是上电默认值，运行时可用 M<0|1|2> 切换：
 *   A(0) 20 kHz 低电平占空比   B(1) 2 kHz 低电平占空比   C(2) 50 Hz 舵机 1–2 ms
 * 为什么要能切：MF937 到底吃哪种至今没有实测记录，A 不转不代表电机坏，
 * 换一种制式就是十几秒的事，不该为此重编译一遍。 */
static uint8_t s_mot_mode = (uint8_t)APP_MOT_MODE;

/* 油门 → CCR。
 * dir = 0：CCR 随油门增大（"低电平占空比"制式，默认）
 * dir = 1：映射反了（scan.c 的 SLOPE 阶段实测判定），把 CCR 翻成 per-CCR。
 *          这样"油门 0 = 最短高电平"的停机语义不变，只是加速方向反过来。 */
static void mot_apply(uint16_t pm)
{
  const core_mot_cfg_t *c   = core_mot_cfg(s_mot_mode);
  uint32_t              ccr = core_mot_permil_to_ccr(s_mot_mode, (uint32_t)pm);

  if ((s_mot.dir != 0U) && (c->ocpol_high == 0U)) {
    ccr = (c->arr + 1UL) - ccr;
  }
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, ccr);
}

static void mot_setup_mode(uint8_t mode)
{
  TIM_OC_InitTypeDef    oc = {0};
  const core_mot_cfg_t *c  = core_mot_cfg(mode);

  (void)HAL_TIM_PWM_Stop(&htim4, TIM_CHANNEL_1);

  htim4.Init.Prescaler         = c->psc;
  htim4.Init.Period            = c->arr;
  htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  (void)HAL_TIM_PWM_Init(&htim4);

  oc.OCMode     = TIM_OCMODE_PWM1;
  oc.Pulse      = core_mot_permil_to_ccr(mode, 0U);        /* 先写停值 */
  oc.OCPolarity = (c->ocpol_high != 0U) ? TIM_OCPOLARITY_HIGH : TIM_OCPOLARITY_LOW;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  (void)HAL_TIM_PWM_ConfigChannel(&htim4, &oc, TIM_CHANNEL_1);

  (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);

  s_mot_mode = mode;
  s_duty_pm  = 0U;
  mot_apply(0U);
}

/* KEY3 的当前电平。只用来显示/提示，不再拿它当"总闸门"——
 * 电平门控有个致命坑：自锁开关停在按下位（或者上电瞬间 100 nF 还没充到高）
 * 就会被判成"一直按着"，于是电机永远起不来，而且命令行也不吭声。
 * 现在改成【边沿切换】：拨一下 = 停/跑 切换，电平和能不能起转无关。 */
static uint8_t key3_level(void)
{
  return (uint8_t)((HAL_GPIO_ReadPin(KEY3_GPIO_Port, KEY3_Pin) == GPIO_PIN_RESET) ? 1U : 0U);
}

static void mot_report_ccr(uint32_t pm)
{
  printf("[P2H] motor pm=%lu‰ -> CCR1=%lu (ARR=%lu)\r\n",
         (unsigned long)pm,
         (unsigned long)TIM4->CCR1,
         (unsigned long)TIM4->ARR);
}

/* 这一拍的索引测量还算不算数。
 *
 * 判据和失锁门限用同一套（1.4×T + 3 ms），不再写死 200 ms ——
 * 写死 200 ms 正好和 5 fps 档撞车：300 rpm 一圈就是 200 000 us，于是有一半时间
 * 判"没有测量"，rpm 在 300 和 -- 之间跳；更要紧的是 mot_service 拿不到测量时
 * t_us=0，闭环会把它当成 0 rpm 去算误差（+1200，限幅到 +800），每圈把油门顶一下。
 *
 * 注意这里用的是【两次中断的间隔】(t_ema_us / last_gap_us)，不是中断的绝对时刻。 */
static uint8_t idx_meas_valid(void)
{
  if (s_idx.last_gap_us == 0U) {
    return 0U;                        /* 上电还没量到过一个完整间隔 */
  }
  return (uint8_t)(((TIM5->CNT - s_idx.t_last_us) <=
                    core_idx_lost_threshold_us(s_idx.t_ema_us)) ? 1U : 0U);
}

/* 电机启停切换：自锁开关拨一下 = 切换一次；串口 a / s 也走这两条路 */
static void motor_toggle(uint32_t now)
{
  if (s_sweep != 0U) {
    s_sweep = 0U;
    printf("[P2H] 台架扫描中止\r\n");
  }
  s_open_en = 0U;
  s_open_pm = 0U;

  if ((s_mot.st == (uint8_t)SCAN_MOT_IDLE) || (s_mot.st == (uint8_t)SCAN_MOT_FAULT)) {
    scan_mot_arm(&s_mot, now);
    printf("[P2H] motor -> ARM（最低油门 %u ms 解锁，然后 SEEK 找起转点）\r\n",
           (unsigned)SCAN_MOT_ARM_MS);
  } else {
    /* 拨到"停"：同样走降速梯度，不硬断 */
    scan_mot_coast(&s_mot);
    printf("[P2H] motor -> 降速停机（梯度 %u rpm/s）\r\n",
           (unsigned)s_mot.rpm_down_s);
  }
}

static void mot_service(uint32_t now)
{
  uint8_t  have;
  uint8_t  masked;
  uint16_t pm;
  uint32_t save;
  uint32_t t_meas = 0U;      /* 0 = 这一拍没有可信的转速测量 */

  if ((now - s_mot_tick) < 10U) {
    return;
  }
  s_mot_tick = now;

  cs_enter(&save);
  have = s_idx_evt;
  s_idx_evt = 0U;
  /* 只把"仍然有效的那个间隔"当测量值：判据见 idx_meas_valid()。
   * 拿标称 50 ms 顶替会让 PI 以为转速已经是 1200 rpm、误差 0、油门不动。 */
  if (idx_meas_valid() != 0U) {
    t_meas = s_idx.t_ema_us;
  }
  masked = core_idx_masked(&s_idx, TIM5->CNT);
  cs_exit(save);

  /* 屏蔽索引期间（b<ms>）：把 TRACK 的"多久没脉冲"计时停住。
   * 否则 1.2 s 后它会退回 SEEK 去扫油门，占空比就不动了 —— 而这一轮的
   * 前提正是"屏蔽期间转速/占空比保持不变"。 */
  if (masked != 0U) {
    scan_mot_hold_index(&s_mot, now);
  }

  if (s_sweep != 0U) {
    /* 台架扫描：不看索引、不走状态机，就是一步一步把油门抬上去。
     * 用途只有一个——把"板子到底有没有在发油门"和"电调/电机为什么不转"分开。 */
    if ((now - s_sweep_t) >= 1200U) {
      s_sweep_t = now;
      if (s_sweep_pm >= 1000U) {
        s_sweep    = 0U;
        s_sweep_pm = 0U;
        printf("[P2H] 台架扫描结束（0..1000‰ 全给过一遍）\r\n");
      } else {
        s_sweep_pm = (uint16_t)(s_sweep_pm + 100U);
      }
    }
    pm = s_sweep_pm;
  } else {
    pm = (s_open_en != 0U) ? s_open_pm
                           : scan_mot_step(&s_mot, now, t_meas, have);
  }

  /* 状态一变就打一行：ARM/SEEK/SLOPE/TRACK/FAULT 的时间点全在串口里，出问题一眼能对 */
  if (s_mot.st != s_mot_st_last) {
    s_mot_st_last = s_mot.st;
    printf("[P2H] motor 状态 -> %s（pm=%u‰ ff=%u‰ dir=%u）\r\n",
           scan_mot_name(s_mot.st), (unsigned)pm,
           (unsigned)s_mot.ff, (unsigned)s_mot.dir);
    if (s_mot.st == (uint8_t)SCAN_MOT_SLOPE) {
      printf("[P2H] 起转点 pm=%u‰，正在判定油门方向（1 s）\r\n", (unsigned)pm);
    }
    if (s_mot.st == (uint8_t)SCAN_MOT_TRACK) {
      printf("[P2H] 进闭环：目标 %u rpm = %u.%01u fps，前馈 %u‰，映射 dir=%u\r\n",
             (unsigned)s_mot.rpm_t,
             (unsigned)(s_mot.rpm_t / 60U), (unsigned)((s_mot.rpm_t % 60U) / 6U),
             (unsigned)s_mot.ff, (unsigned)s_mot.dir);
    }
    if (s_mot.st == (uint8_t)SCAN_MOT_FAULT) {
      printf("[P2H] 油门 0→1000‰ 来回扫了 %u 遍仍然没有一个可信索引脉冲，先按这个顺序查：\r\n"
             "        1) CN1 第 5 脚有没有 6–12 V（SW4 电机开关合上了吗）\r\n"
             "        2) CN1 第 4 脚 FG/第 3 脚 FR 是否接好；红外对管 IR_OUT/IR_IN1 是否插上\r\n"
             "        3) 发 M1 再 m，换个 PWM 制式（MF937 的输入定义还没有实测记录）\r\n"
             "        4) 发 w 看 TIM4 寄存器快照\r\n",
             (unsigned)SCAN_MOT_SEEK_ROUNDS);
    }
  }

  if (pm != s_duty_pm) {
    s_duty_pm = pm;
    mot_apply(pm);
    if (s_sweep != 0U) {
      mot_report_ccr(pm);
    }
  }
}

/* 寄存器快照：判断"到底卡在 MCU 还是卡在电调/接线"用的 */
static void reg_dump(void)
{
  printf("[W] TIM4   CR1=%04lX CCER=%04lX CCR1=%lu ARR=%lu PSC=%lu SR=%04lX\r\n",
         (unsigned long)TIM4->CR1,   (unsigned long)TIM4->CCER,
         (unsigned long)TIM4->CCR1,  (unsigned long)TIM4->ARR,
         (unsigned long)TIM4->PSC,   (unsigned long)TIM4->SR);
  printf("[W] GPIOB  MODER=%08lX OTYPER=%08lX AFRL=%08lX IDR=%08lX (PB8/IR=%lu PB7/FG=%lu)\r\n",
         (unsigned long)GPIOB->MODER, (unsigned long)GPIOB->OTYPER,
         (unsigned long)GPIOB->AFR[0], (unsigned long)GPIOB->IDR,
         (unsigned long)((GPIOB->IDR >> 8) & 1UL), (unsigned long)((GPIOB->IDR >> 7) & 1UL));
  printf("[W] TIM1   CR1=%04lX BDTR=%04lX CCER=%04lX ARR=%lu CCR1=%lu CCR2=%lu CCR3=%lu\r\n",
         (unsigned long)TIM1->CR1,   (unsigned long)TIM1->BDTR, (unsigned long)TIM1->CCER,
         (unsigned long)TIM1->ARR,   (unsigned long)TIM1->CCR1, (unsigned long)TIM1->CCR2,
         (unsigned long)TIM1->CCR3);
  printf("[W] GPIOE  MODER=%08lX OTYPER=%08lX ODR=%04lX (PE9/11/13=RGB PE5=STATUS)\r\n",
         (unsigned long)GPIOE->MODER, (unsigned long)GPIOE->OTYPER, (unsigned long)GPIOE->ODR);
  printf("[W] DMA2S5 CR=%08lX NDTR=%lu | USART1 CR1=%08lX CR3=%08lX SR=%04lX\r\n",
         (unsigned long)DMA2_Stream5->CR, (unsigned long)DMA2_Stream5->NDTR,
         (unsigned long)USART1->CR1, (unsigned long)USART1->CR3,
         (unsigned long)USART1->SR);
  printf("[W] KEY3电平=%u  duty=%u  mot=%s(%s)  open=%u/%u  sweep=%u/%u\r\n",
         (unsigned)key3_level(), (unsigned)s_duty_pm,
         scan_mot_name(s_mot.st), core_mot_cfg(s_mot_mode)->name,
         (unsigned)s_open_en, (unsigned)s_open_pm,
         (unsigned)s_sweep, (unsigned)s_sweep_pm);
}

/* ============================ 8. 索引 / 灯 ============================ */

static void idx_service(uint32_t now)
{
  uint8_t  lost_now;
  uint32_t save;
  uint32_t idle_us;

  /* 脉冲迟迟不来 → 立刻判失锁并熄灯。否则像素引擎会拿着最后一个 T 空转，
   * 画面变成一条固定亮度的滚动乱码。 */
  cs_enter(&save);
  lost_now = core_idx_timeout_lost(&s_idx, TIM5->CNT);
  cs_exit(save);
  if ((lost_now != 0U) && (s_free == 0U)) {
    s_blank = 1U;
    eng_load(0U);
    lock_set(0U);
  }

  /* 闲置 2 s：把 T 回到 1200 rpm 的基线，状态行显示 "--" 而不是陈旧值 */
  cs_enter(&save);
  idle_us = TIM5->CNT - s_idx.t_last_us;
  if ((s_idx.seen != 0U) && (idle_us > 2000000UL)) {
    s_idx.seen        = 0U;
    s_idx.t_ema_us    = 50000U;
    s_idx.last_gap_us = 0U;
    s_idx.lost        = 0U;
    s_idx.recover_cnt = 0U;
  }
  cs_exit(save);

  /* E 命令：把 STATUS 灯每 100 ms 翻一次，翻 20 次（约 2 s）。
   * 用来单独验证"灯和 STATUS 那两根针是好的"，不依赖索引脉冲。 */
  if (s_led_test_n != 0U) {
    if ((now - s_blink_ms) >= 100U) {
      s_blink_ms = now;
      s_led_blink = (uint8_t)((s_led_blink == 0U) ? 1U : 0U);
      s_led_test_n--;
      led_set((s_led_test_n == 0U) ? 0U : s_led_blink);
    }
    return;
  }

  /* STATUS：只有一件事——中断闪灯到点就灭。
   * 这里不再有"锁定常亮 / 失锁 0.5 s 闪"那套，灯只反映红外中断。 */
  if ((s_led_until_ms != 0U) && ((int32_t)(now - s_led_until_ms) >= 0)) {
    s_led_until_ms = 0U;
    led_set(0U);
  }
}

/* 索引中断里做的事（HAL 的 EXTI 回调，20~40 Hz，不追求极致快） */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  core_idx_verdict_t v;
  uint32_t now_us;

  if (GPIO_Pin != IDX_Pin) {
    return;
  }

  now_us = TIM5->CNT;                 /* 1 MHz 自由计数，只读不清零 */

  /* b<ms>：屏蔽窗口内的边沿一律吞掉 = 模拟"整段光路被挡住"。
   * 放在 s_exti_cnt++ 之前是故意的：exti 统计的是【被处理过的】边沿，
   * 这样 exti == ok + gl + lost 的守恒关系仍然成立；
   * 屏蔽本身由 mask_cnt 单独记账（状态行的 mskn=）。 */
  if (core_idx_masked(&s_idx, now_us) != 0U) {
    return;
  }

  s_exti_cnt++;
  v = core_idx_feed(&s_idx, now_us);

  /* STATUS(PE5)：**收到一次红外中断就闪一下**，闪完由主循环（idx_service）熄灭。
   * 放在判定之前：中断确实来过，灯就该有反应——哪怕这个沿后面被判成毛刺。
   * 判据的细节看状态行的 ok=/gl=/lock=，不靠这颗灯。
   * 注意：这里只碰 PE5。三路 RGB(PE9/11/13) 的 CCR 只由像素引擎 eng_load() 写。 */
  s_led_until_ms = HAL_GetTick() + APP_LED_PULSE_MS;
  led_set(1U);

  if (v == CORE_IDX_OK) {
    /* slots = PROTO_PX：一圈有多少个像素槽。25 列是 400，50 列是 800，
     * ARR 系数随之从 0.42·T 变成 0.21·T —— 由 core 按参数算，这里不写常数。 */
    uint32_t arr = core_t_us_to_arr_n(s_idx.t_ema_us, (uint32_t)PROTO_PX);

    /* 只有【被接受的】脉冲才算"电机在转"。毛刺/失锁恢复期里的边沿不算——
     * 否则电机状态机会被一个噪声边沿骗进 TRACK，之后一直拿标称 T 算误差 0，
     * 结果就是"上电一直显示锁定、电机却一点油门都没有"。 */
    s_idx_evt = 1U;

    /* ================= 相位重置必须整段原子 =================
     *
     * 【现象】画面时不时【整幅左跳一格】，下一圈又自己跳回来。
     *
     * 【机理】下面这段要跑十几微秒（lut_build 是 48 次乘除）。TIM1 的更新事件
     * 是自由跑的，有约 (处理时长 ÷ 单槽时长) 的概率正好落进这段窗口里：
     *   ① UIF 被置起；
     *   ② EXTI 优先级 0 高于像素中断 1，像素中断被挡住；
     *   ③ 本函数返回后，那个"迟到的"更新才被执行一次 s_pix++；
     *   ④ 于是这一圈从 offset+1 开始 —— 整幅左跳一格；下一圈没撞上又跳回来。
     * 20 fps 时 12 µs/125 µs ≈ 10%，50 fps 时 ≈ 24%，所以"帧率越高越容易跳"。
     *
     * 【修法】关更新中断 → 改 ARR → 立即装载 → 干活 → 计数器归零 →
     * 【最后】把这一段里产生的所有更新事件清掉 → 再开中断。
     * 清标志放在最后是关键：窗口内任何时刻落进来的更新都要一并吃掉；
     * 计时反正要从 CNT=0 重新算，不需要那一次。
     */
    __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE);

    TIM1->ARR = arr;
    /* 立即装载新周期：否则它要等下一个更新事件才生效，每圈第 0 槽仍用旧周期 */
    TIM1->EGR = TIM_EGR_UG;
    /* UG 自己会置 UIF，先清掉，否则下面的诊断计数每圈都会 +1、失去意义 */
    TIM1->SR  = (uint16_t)~TIM_SR_UIF;

    if (s_pend_ready != 0U) {
      s_active     = s_pend;          /* 帧边界提交：一条赋值，原子 */
      s_pend_ready = 0U;
      s_frames++;
    }
    s_blank = 0U;
    s_per   = arr + 1U;
    lut_build(s_per);                 /* 按新 per 重建 3×16 表 */
    s_pix   = (uint16_t)s_offset;
    eng_load(s_pix);                  /* 先把帧首那一列写进去 */

    if ((TIM1->SR & TIM_SR_UIF) != 0U) {
      s_uif_swallow++;                /* 这一圈确实被迟到的更新撞上了（诊断 uif=） */
    }
    TIM1->CNT = 0U;                   /* 相位对齐：新的 400 个槽从这里算起 */
    TIM1->SR  = (uint16_t)~TIM_SR_UIF;/* 吃掉本段（含 UG）产生的所有更新事件 */
    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);

    lock_set(1U);

    GPIOE->BSRR = SYNC_Pin;           /* SYNC 拉高，两个槽后在像素中断里拉低 */
    s_sync_cnt  = 2U;
  } else if (v == CORE_IDX_LOST) {
    s_blank = 1U;
    eng_load(0U);
    lock_set(0U);
  }
}

/* ============================ 9. 命令 ============================ */

static void help(void)
{
  printf("\r\n"
         "[P2H] 命令（一行一条，回车结束）：\r\n"
         "  ?        本帮助 + 当前状态\r\n"
         "  p<n>     显示本地图案 0八色条 1全白 2第0行 3第0列 4灰阶 5棋盘 6十字\r\n"
         "  p        下一张图案（等同按键 KEY1）\r\n"
         "  c        交回上位机（收到帧就显示帧）\r\n"
         "  a        强制重走一遍解锁序列（一般不用：发 m 已经含解锁）\r\n"
         "  s        降速停机（按 j 定的梯度收油，退到 0 才进 IDLE）\r\n"
         "  S        立刻停机（硬断油门，安全出口）\r\n"
         "  m<rpm>   设定目标转速 = 60 × 帧率，0 = 按梯度降速；发这一条就会自己起转\r\n"
         "  o<pm>    手动油门 ‰（0..1000，调试用，会脱离闭环）\r\n"
         "  M<0|1|2> 电机制式：0=20kHz占空比 1=2kHz占空比 2=50Hz舵机（换完发 t 扫一遍）\r\n"
         "  k<n>     PI 比例 ‰/rpm ×1000（默认 300）\r\n"
         "  i<n>     PI 积分 ‰/(rpm·s) ×1000（默认 200）\r\n"
         "  J<n>     升速梯度 rpm/s（默认 600；帧率往上切时的加速度上限）\r\n"
         "  j<n>     降速梯度 rpm/s（默认 900；往下切和停机都用它）\r\n"
         "  L            释放 RGB（回到图案/帧）\r\n"
         "  L<0-15>      三路固定在该亮度级（判灯芯极性用）\r\n"
         "  L<r>,<g>,<b> 三路各自固定，如 L15,0,8（上位机 LED 单通道测试用）\r\n"
       "  K      打印 R/B 通道顺序；K0 = 不换（默认，R→PE9）K1 = 换（R→PE13）\r\n"
         "  E      STATUS(PE5) 灯自检：闪 20 次\r\n"
          "  （音频已移除：A/P/F 保留为空操作，声音由上位机在电脑上播放）\r\n"
         "  n      无索引自由运行 开/关（红外没修好时先验灯和推流）\r\n"
         "  b<ms>   屏蔽索引脉冲 ms 毫秒（失锁注入，模拟遮挡；b0 取消，上限 1500）\r\n"
         "  g<n>     亮度增益 %%（默认 100，上限 400）\r\n"
         "  W        打印白平衡 wb（‰）与三路在 16 级上的实际等级\r\n"
         "  W <r> <g> <b>  改白平衡，如 W1000,925,700（现默认值）；1000/1000/1000 = 旁路\r\n"
         "  f<n>     相位 offset（像素槽，默认 1）\r\n"
         "  B<n>     改波特率（115200/230400/460800/921600）\r\n"
         "  t        台架扫描：0→1000‰ 每 1.2 s 加 100‰，不看索引，验电调/接线\r\n"
         "  w        寄存器快照（TIM4 / GPIOB / DMA2S5 / USART1）\r\n"
         "  v        电压表：PA1 / PA2 读 mV（量 IR_IN、发射管节点用）\r\n"
         "  x        自检：组一帧再自己解一遍（不打 PC 也能验协议）\r\n"
         "  e        打印统计  z 清零统计\r\n");
}

static long arg_num(const char *s, uint8_t n)
{
  uint8_t i = 1U;
  long    v = 0;

  while ((i < n) && ((s[i] == ' ') || (s[i] == '=') || (s[i] == ':'))) {
    i++;
  }
  while ((i < n) && (s[i] >= '0') && (s[i] <= '9')) {
    v = (v * 10L) + (long)(s[i] - '0');
    i++;
  }
  return v;
}

/* 解析 "L" 之后的 "r,g,b"（各 0..15）。返回解析出的个数，格式不对返回 0。
 *
 * 【只认逗号】遇到 ',' 才把当前数字收进 out[]；空格 / '=' / ':' 只是"跳过"，数字
 * 累加器【不清零】。所以 "L15,0,8" 与 "L 15,0,8" 都对，而 "L15 0 8" 会被解析成
 * 一个值（15）—— 调用方会把它当成"单级"分支，静默把三路都设成同一个数。
 * 详见 docs/06 第 1.1 节。
 *
 * 为什么不用 sscanf：newlib-nano 下它会把一大坨格式化代码拖进来，这里只认十进制
 * 数字、逗号和几个分隔符，手写更小也更好测。 */
static uint8_t parse3_levels(const char *s, uint8_t n, uint8_t out[3])
{
  uint8_t  i;
  uint8_t  k    = 0U;
  uint8_t  have = 0U;
  uint16_t acc  = 0U;

  for (i = 1U; i < n; i++) {
    char c = s[i];

    if ((c >= '0') && (c <= '9')) {
      acc = (uint16_t)((acc * 10U) + (uint16_t)(c - '0'));
      if (acc > 15U) { acc = 15U; }
      have = 1U;
    } else if (c == ',') {
      if ((have == 0U) || (k >= 3U)) { return 0U; }
      out[k] = (uint8_t)acc;
      k++;
      acc  = 0U;
      have = 0U;
    } else if ((c == ' ') || (c == '=') || (c == ':')) {
      /* 分隔符，跳过 */
    } else {
      return 0U;
    }
  }
  if ((have == 0U) || (k >= 3U)) { return 0U; }
  out[k] = (uint8_t)acc;
  k++;
  return k;
}

/* 解析 "W" 之后的三个十进制数（各 0..vmax，超过就钳到 vmax）。返回解析出的个数。
 *
 * 【只认逗号】理由同 parse3_levels：空格只是"跳过"，不 flush 累加器，所以
 * "W 1000 925 700" 会被解析成【一个】值（1000）→ 调用方判定格式不对、打印用法，
 * 白平衡不会被修改。必须写成 "W1000,400,267" 或 "W 1000,400,267"。
 * 分隔符认 ','；' ' / '=' / ':' 接受但只当跳过。
 *
 * 和 parse3_levels 一样手写不用 sscanf：newlib-nano 下 sscanf 会拖进一大坨代码。 */
static uint8_t parse3_u16(const char *s, uint8_t n, uint16_t out[3], uint16_t vmax)
{
  uint8_t  i;
  uint8_t  k    = 0U;
  uint8_t  have = 0U;
  uint32_t acc  = 0U;

  for (i = 1U; i < n; i++) {
    char c = s[i];

    if ((c >= '0') && (c <= '9')) {
      acc = (acc * 10U) + (uint32_t)(c - '0');
      if (acc > (uint32_t)vmax) { acc = (uint32_t)vmax; }
      have = 1U;
    } else if (c == ',') {
      if ((have == 0U) || (k >= 3U)) { return 0U; }
      out[k] = (uint16_t)acc;
      k++;
      acc  = 0U;
      have = 0U;
    } else if ((c == ' ') || (c == '=') || (c == ':')) {
      /* 分隔符，跳过 */
    } else {
      return 0U;
    }
  }
  if ((have == 0U) || (k >= 3U)) { return 0U; }
  out[k] = (uint16_t)acc;
  k++;
  return k;
}

/* W（无参数）：打印当前 wb 与三路在 16 级上的**实际等级**。
 * 打印等级而不是 CCR 的理由：等级是"这一级有多少亮度"的唯一口径（0..15），
 * CCR 还取决于 per（≈21000，随转鼓转速变），现场看等级更直观。
 * 需要换算时：CCR = per - per*l/15（SCAN_LED_CCR_INVERT=1 的口径）。 */
static void wb_report(void)
{
  static const char nm[SCAN_WB_CH] = { 'R', 'G', 'B' };
  uint8_t ch;
  uint8_t i;

  printf("[P2H] RGB wb=%u/%u/%u（‰，R/G/B；1000/1000/1000 = 旁路白平衡）\r\n",
         (unsigned)s_wb[0], (unsigned)s_wb[1], (unsigned)s_wb[2]);
  for (ch = 0U; ch < (uint8_t)SCAN_WB_CH; ch++) {
    printf("[P2H] %c lv:", nm[ch]);
    for (i = 0U; i < (uint8_t)SCAN_LUT_N; i++) {
      printf(" %u", (unsigned)scan_level(i, s_gain, s_wb[ch]));
    }
    printf("（gain=%u%%）\r\n", (unsigned)s_gain);
  }
}

static void baud_set(uint32_t baud)
{
  printf("[P2H] baud -> %lu （PC 端要改成同一个）\r\n", (unsigned long)baud);

  (void)HAL_UART_DeInit(&huart1);
  huart1.Init.BaudRate = baud;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
    Error_Handler();
  }
  (void)HAL_DMA_Abort(&s_hdma_rx);
  (void)HAL_DMA_Start(&s_hdma_rx, (uint32_t)(&huart1.Instance->DR),
                      (uint32_t)s_dma_buf, APP_RX_DMA_LEN);
  SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
  s_dma_pos = 0U;
  proto_rx_init(&s_rx, s_sink, PROTO_DATA_BYTES);
  wire_reset(&s_wire);        /* 线上那半个包在改波特率之后已经没意义了 */
  printf("[P2H] baud = %lu ok\r\n", (unsigned long)baud);
}

static void stats_dump(void)
{
  printf("[P2H] exti=%lu frames=%lu fr_ok=%lu fr_drop=%lu bad=%lu ok=%lu gl=%lu lost=%lu "
         "mskn=%lu uif=%lu mot=%s pm=%u ff=%u int=%ld per=%lu off=%u gain=%u\r\n",
         (unsigned long)s_exti_cnt,
         (unsigned long)s_frames,
         (unsigned long)s_fr_ok,
         (unsigned long)s_fr_drop,
         (unsigned long)s_rx.n_bad,
         (unsigned long)s_idx.ok_cnt,
         (unsigned long)s_idx.glitch_cnt,
         (unsigned long)s_idx.lost_cnt,
         (unsigned long)s_idx.mask_cnt,
         (unsigned long)s_uif_swallow,
         scan_mot_name(s_mot.st),
         (unsigned)s_duty_pm,
         (unsigned)s_mot.ff,
         (long)s_mot.integ,
         (unsigned long)s_per,
         (unsigned)s_offset,
         (unsigned)s_gain);

  /* 音频单开一行：这一路的计数器比图像多，塞进上面那行会把状态行撑太长。 */
  printf("[P2H] aud on=%u en=%u arb=%u/%u aur=%lu fill=%lu aok=%lu aba=%lu "
         "acrc=%lu aseq=%lu aovf=%lu adrop=%lu wtag=%lu bp=%u bpn=%lu alast=%lu\r\n",
         (unsigned)s_aud_on,
         (unsigned)s_aud_en,
         (unsigned)audio_ring_level(&s_ring),
         (unsigned)AUDIO_RING_SIZE,
         (unsigned long)s_aud_ur,
         (unsigned long)s_aud_fill,
         (unsigned long)s_audio.n_ok,
         (unsigned long)s_audio.n_bad,
         (unsigned long)s_audio.n_crc,
         (unsigned long)s_audio.n_gap,
         (unsigned long)audio_ring_overflow(&s_ring),
         (unsigned long)s_audio.n_ring_drop,
         (unsigned long)s_wire.n_tag_bad,
         /* bp 与状态行同一个口径：DAC 真在跑 + 发生器没走完才算"在响" */
         (unsigned)(((s_aud_on != 0U) && (audio_beep_active(&s_beep) != 0U)) ? 1U : 0U),
         (unsigned long)s_beep_n,
         (unsigned long)(HAL_GetTick() - s_aud_rx_ms));   /* alast = 距上一包音频的 ms */
}

/* 目标板自检：本地组一帧 → 逐字节喂给解析器 → 比对数据。
 * 这条命令的价值：没有 PC、没有逻辑分析仪时，也能证明"协议这一层"是好的。 */
static void selftest(void)
{
  static uint8_t frame[PROTO_FRAME_BYTES];
  proto_rx_t     t;
  uint16_t       i;
  uint16_t       n;
  proto_ev_t     ev;
  uint8_t        ok = 0U;

  scan_pattern((uint8_t)SCAN_PAT_CROSS, s_st);
  n = proto_build_frame(s_st, 7U, frame);

  proto_rx_init(&t, s_sink, PROTO_DATA_BYTES);
  memset(s_sink, 0, sizeof(s_sink));
  for (i = 0U; i < n; i++) {
    ev = proto_rx_byte(&t, frame[i]);
    if (ev == PROTO_EV_FRAME) {
      ok = (uint8_t)(memcmp(s_sink, s_st, PROTO_DATA_BYTES) == 0 ? 1U : 0U);
    }
  }
  /* 再验一次容错：把一帧的第一个数据字节改坏，必须报 BAD 而不是当成好帧 */
  frame[6] ^= 0xFFU;
  proto_rx_init(&t, s_sink, PROTO_DATA_BYTES);
  for (i = 0U; i < n; i++) {
    ev = proto_rx_byte(&t, frame[i]);
    if (ev == PROTO_EV_FRAME) {
      ok = 0U;
    }
  }
  if (t.n_bad != 1U) {
    ok = 0U;
  }

  printf("[P2H] selftest %s (crc=0x%04X len=%u)\r\n",
         (ok != 0U) ? "PASS" : "FAIL",
         (unsigned)proto_crc16(&frame[2], PROTO_HDR_BYTES + PROTO_DATA_BYTES),
         (unsigned)n);
  s_rx.dst = buf_free();
  if (s_rx.dst == NULL) {
    s_rx.dst = s_sink;
  }
}

static void cmd_line(const char *s, uint8_t n)
{
  long v;

  if (n == 0U) {
    return;
  }
  v = arg_num(s, n);

  switch (s[0]) {
    case '?':
    case 'h':
      help();
      stats_dump();
      break;

    case 'p':
      if ((n > 1U) && (v >= 0L) && (v < (long)SCAN_PAT_COUNT)) {
        s_pat = (uint8_t)v;
      } else {
        s_pat = (uint8_t)((s_pat + 1U) % (uint8_t)SCAN_PAT_COUNT);
      }
      s_src        = SRC_PAT;
      s_src_forced = 1U;          /* 串口/按键点图的优先，PC 帧先别抢 */
      if (pattern_show(s_pat) == 0U) {
        s_pat_shown = 0U;         /* 稍后由主循环补上 */
      }
      printf("[P2H] pattern = %s（发 c 回到上位机画面）\r\n", scan_pat_name(s_pat));
      break;

    case 'c':
      s_src        = SRC_PC;
      s_src_forced = 0U;
      printf("[P2H] 交回上位机：收到帧就显示帧，没帧显示 %s\r\n", scan_pat_name(s_pat));
      break;

    case 'a':
      s_sweep   = 0U;
      s_open_en = 0U;
      s_open_pm = 0U;
      scan_mot_arm(&s_mot, HAL_GetTick());
      printf("[P2H] motor ARM：最低油门保持 %u ms，然后 SEEK 找起转点\r\n",
             (unsigned)SCAN_MOT_ARM_MS);
      break;

    case 's':
      /* 停机也走降速梯度：只把目标压到 0，TRACK 按 rpm_down_s 慢慢退油门，退到 0
       * 才进 IDLE。从 2400 rpm 停下来约 2.3 s。要立刻断油门用大写的 S。 */
      s_open_en = 0U;
      s_open_pm = 0U;
      if ((s_mot.st == (uint8_t)SCAN_MOT_IDLE) || (s_mot.st == (uint8_t)SCAN_MOT_FAULT)) {
        scan_mot_stop(&s_mot);
        s_duty_pm = 0U;
        mot_apply(0U);
        printf("[P2H] motor STOP（本来就没油）\r\n");
      } else {
        scan_mot_coast(&s_mot);
        printf("[P2H] motor 降速停机：目标 0，梯度 %u rpm/s（急着断发 S）\r\n",
               (unsigned)s_mot.rpm_down_s);
      }
      break;

    case 'S':
      /* 立刻收油：安全出口。电机停转、状态机回 IDLE，不做斜坡。 */
      s_sweep   = 0U;
      s_open_en = 0U;
      s_open_pm = 0U;
      scan_mot_stop(&s_mot);
      s_duty_pm = 0U;
      mot_apply(0U);
      printf("[P2H] motor HARD STOP（立刻收油）\r\n");
      break;

    case 'm':
      scan_mot_set_rpm(&s_mot, (uint16_t)v);
      /* 【帧率就是唯一的开关】上位机拖一下滑条只会发这一条 m<rpm>，
       * 不会再单独发 a。所以这里必须自己解锁：目标 > 0 且当前停着/报错过，
       * 就重新走一遍 ARM→SEEK→TRACK。 */
      if ((v > 0L) && ((s_mot.st == (uint8_t)SCAN_MOT_IDLE) ||
                       (s_mot.st == (uint8_t)SCAN_MOT_FAULT))) {
        s_sweep   = 0U;
        s_open_en = 0U;
        s_open_pm = 0U;
        scan_mot_arm(&s_mot, HAL_GetTick());
      }
      if (v == 0L) {
        /* m0 = 停机：同样不许手工油门/台架扫描顶着，否则梯度根本走不下去 */
        s_sweep   = 0U;
        s_open_en = 0U;
        s_open_pm = 0U;
      }
      printf("[P2H] 目标 %ld rpm（%ld.%01ld fps）%s\r\n",
             v, v / 60L, (v % 60L) / 6L,
             (v == 0L) ? "：按梯度降速" : "：按梯度加速 + 闭环");
      break;

    case 'b':
      /* b<ms>：屏蔽索引脉冲 ms 毫秒 —— 电子化的"遮挡光路"，给失锁保护做注入。
       *
       * 它做的事只有一件：这段窗口里的 IDX 边沿不进 core_idx_feed()。之后的
       * 全部行为都是既有逻辑自然跑出来的，不是另写一套：
       *   · 1.4T+3 ms 之后 core_idx_timeout_lost() 判失锁 -> 熄灯、lock=0、丢本帧；
       *   · 油门不动：TRACK 里 t_us==0 不更新 rpm_now，且 mot_service 会调
       *     scan_mot_hold_index() 把 STALL 计时停住，状态机不退回 SEEK；
       *   · 放开后第 1 个脉冲只记时刻、第 2 个用实测间隔重锁（core.c 的两脉冲恢复），
       *     也就是"自动重同步 + 丢一帧"。
       * b0 = 立刻取消；上限 CORE_IDX_MASK_MAX_MS（1500 ms，为什么见 core.h）。
       * 只在 TRACK（闭环稳态）下用：SEEK/SLOPE 阶段屏蔽会打乱起转判定。 */
      if (n <= 1U) {
        printf("[P2H] b<ms> 屏蔽索引脉冲 ms 毫秒（b0 取消）。上限 %u ms，已屏蔽 %lu 次，"
               "当前 %s\r\n",
               (unsigned)CORE_IDX_MASK_MAX_MS, (unsigned long)s_idx.mask_cnt,
               (core_idx_masked(&s_idx, TIM5->CNT) != 0U) ? "正在屏蔽" : "没在屏蔽");
      } else {
        uint32_t save;
        uint32_t ms = (v < 0L) ? 0UL : (uint32_t)v;

        if (ms > CORE_IDX_MASK_MAX_MS) {
          printf("[P2H] 上限 %u ms，已钳位（再长会撞上 2 s 闲置基线重置）\r\n",
                 (unsigned)CORE_IDX_MASK_MAX_MS);
          ms = CORE_IDX_MASK_MAX_MS;
        }
        cs_enter(&save);
        core_idx_mask(&s_idx, TIM5->CNT, ms);
        cs_exit(save);
        if (ms == 0UL) {
          printf("[P2H] 屏蔽取消\r\n");
        } else {
          printf("[P2H] 屏蔽 %lu ms（第 %lu 次）：接下来这段没有索引脉冲，"
                 "应看到 lock=0、lost+1，duty 不变\r\n",
                 (unsigned long)ms, (unsigned long)s_idx.mask_cnt);
          if (s_mot.st != (uint8_t)SCAN_MOT_TRACK) {
            printf("[P2H] 注意：当前电机是 %s，不是 TRACK —— 屏蔽只对闭环稳态有意义\r\n",
                   scan_mot_name(s_mot.st));
          }
        }
      }
      break;

    case 'n':
      /* n：无索引自由运行 开/关。
       * 开的时候立刻把待显示的那一帧提成当前帧，并清掉 blank，
       * 于是不需要红外脉冲也能在灯上出图（验灯芯/图案/上位机推流用）。 */
      s_free = (uint8_t)((s_free == 0U) ? 1U : 0U);
      if (s_free != 0U) {
        uint32_t sv;

        if (s_active == NULL) {
          (void)pattern_show(s_pat);
        }
        cs_enter(&sv);
        if (s_pend_ready != 0U) {
          s_active     = s_pend;
          s_pend_ready = 0U;
          s_frames++;
        }
        cs_exit(sv);
        s_blank = 0U;
        s_pix   = 0U;
        eng_load(0U);
        printf("[P2H] 自由运行 ON（不看索引，帧边界 = TIM1 回绕）\r\n");
      } else {
        s_blank = 1U;
        eng_load(0U);
        printf("[P2H] 自由运行 OFF（回到索引同步）\r\n");
      }
      break;

    case 'E':
      /* E：STATUS(PE5) 闪 20 次（2 s），不依赖索引，纯验灯/接线 */
      s_led_test_n = 20U;
      s_blink_ms   = HAL_GetTick();
      printf("[P2H] STATUS LED 自检：闪 20 次\r\n");
      break;

    case 'A':
    case 'P':
    case 'F':
      /* 音频功能已移除：板上不再收音频包、不再起 DAC/TIM6，声音改由上位机在电脑上播。
       * 这三条键保留成空操作，一是免得老脚本发过来变成"不认识 'A'"，二是上位机连上时
       * 会例行发一条 A0，留着它更省事。 */
      printf("[P2H] 音频已移除（改由电脑播放）\r\n");
      break;
    case 'K':
      /* K      -> 打印当前通道顺序
       * K0 / K1 -> 不换 / 交换 R 与 B（下一个像素就生效，不用重烧） */
      if (n > 1U) {
        s_swap_rb = (uint8_t)((v != 0L) ? 1U : 0U);
      }
      printf("[P2H] R/B 通道顺序 = %u（%s）；PE9=CCR1 PE13=CCR3\r\n",
             (unsigned)s_swap_rb,
             (s_swap_rb != 0U) ? "交换：R→PE13" : "不换：R→PE9（一阶段口径）");
      printf("[P2H] 颜色不对先查 scan.h 的 SCAN_LED_CCR_INVERT，别用 K 去凑\r\n");
      break;

    case 'L': {
      /* L              -> 释放，回到图案/帧
       * L<0-15>        -> 三路同亮度（判灯芯极性用；按各自白平衡查表，L15 就是"白"）
       * L<r>,<g>,<b>   -> 三路各自固定（配上位机"LED 单通道测试"用）
       * 三者都绕过图案/帧/索引：写进 CCR 后像素引擎不再碰，直到再发 L 释放。
       *
       * 关于"总控失效"：单通道是各查各的 3×16 表，所以增益 g 只在**发命令那一刻**
       * 参与换算；命令发完后再改 g 只会重建 LUT，不会回头改这三个 CCR ——
       * 这正是上位机要的"总控失效、按单通道设定来"。（W 改白平衡是例外：
       * 它会把 L 压着的三路按新表重算一遍，见 led_hold_apply()。） */
      uint8_t lv[3];

      if (n <= 1U) {
        s_led_hold = 0U;
        printf("[P2H] RGB 交回图案/帧\r\n");
      } else if (parse3_levels(s, n, lv) == 3U) {
        s_led_hold_lv[0] = lv[0];
        s_led_hold_lv[1] = lv[1];
        s_led_hold_lv[2] = lv[2];
        s_led_hold       = 1U;
        led_hold_apply();
        printf("[P2H] RGB 单通道 R=%u G=%u B=%u -> CCR %u/%u/%u（per=%lu）\r\n",
               (unsigned)lv[0], (unsigned)lv[1], (unsigned)lv[2],
               (unsigned)s_led_hold_r, (unsigned)s_led_hold_g, (unsigned)s_led_hold_b,
               (unsigned long)s_per);
      } else {
        long lvv = (v < 0L) ? 0L : ((v > 15L) ? 15L : v);

        s_led_hold_lv[0] = (uint8_t)lvv;
        s_led_hold_lv[1] = (uint8_t)lvv;
        s_led_hold_lv[2] = (uint8_t)lvv;
        s_led_hold       = 1U;
        led_hold_apply();
        printf("[P2H] RGB 固定 %ld 级 -> CCR %u/%u/%u（wb %u/%u/%u，per=%lu，ARR=%lu）\r\n",
               lvv, (unsigned)s_led_hold_r, (unsigned)s_led_hold_g, (unsigned)s_led_hold_b,
               (unsigned)s_wb[0], (unsigned)s_wb[1], (unsigned)s_wb[2],
               (unsigned long)s_per, (unsigned long)TIM1->ARR);
      }
      break;
    }

    case 'o':
      if (v < 0L) {
        v = 0L;
      }
      /* 上限压到 950：1000‰ 时引脚是恒定电平，而这块驱动板低电平有效，
       * 恒定低 = 满油门。调试命令也不许把电机推到"没有方波"的状态。 */
      if (v > (long)SCAN_MOT_PM_MAX) {
        v = (long)SCAN_MOT_PM_MAX;
      }
      scan_mot_stop(&s_mot);
      s_open_en = 1U;
      s_open_pm = (uint16_t)v;
      printf("[P2H] motor 手动油门 = %ld ‰（脱离闭环，a 可恢复）\r\n", v);
      break;

    case 'k':
      scan_mot_set_pi(&s_mot, (int32_t)v, -1);
      printf("[P2H] kp = %ld ‰/rpm ×1000\r\n", v);
      break;

    case 'i':
      scan_mot_set_pi(&s_mot, -1, (int32_t)v);
      printf("[P2H] ki = %ld ‰/(rpm·s) ×1000\r\n", v);
      break;

    case 'J':
      /* 升速梯度 rpm/s（0 表示不改）。帧率切换时的"加速度上限"。 */
      if (v > 0L) {
        scan_mot_set_slew(&s_mot, (uint16_t)v, 0U);
      }
      printf("[P2H] 升速梯度 = %u rpm/s（降速 %u rpm/s）\r\n",
             (unsigned)s_mot.rpm_up_s, (unsigned)s_mot.rpm_down_s);
      break;

    case 'j':
      /* 降速梯度 rpm/s（停机也走这条） */
      if (v > 0L) {
        scan_mot_set_slew(&s_mot, 0U, (uint16_t)v);
      }
      printf("[P2H] 升速梯度 = %u rpm/s（降速 %u rpm/s）\r\n",
             (unsigned)s_mot.rpm_up_s, (unsigned)s_mot.rpm_down_s);
      break;

    case 'g':
      if ((v < 10L) || (v > 400L)) {
        printf("[P2H] 增益范围 10..400\r\n");
      } else {
        uint32_t save;

        s_gain = (uint16_t)v;
        cs_enter(&save);          /* 表要重建，别让像素中断读到半张表 */
        lut_build(s_per);
        cs_exit(save);
        printf("[P2H] gain = %ld %%\r\n", v);
      }
      break;

    case 'W': {
      /* W                -> 打印当前 wb 与三路 16 级实际等级
       * W <r> <g> <b>    -> 改白平衡（‰，各 0..1000，超界钳到 1000），立刻重建 3×16 表
       *                     `W 1000 1000 1000` = 旁路白平衡（回到旧行为，对比实验用）
       *
       * 为什么改完要立刻重建 + 重写 CCR：重建只花 3×16 次乘除（≈96 B 表），
       * 而标定时人要在同一个画面下反复试系数 —— 不重建就得重烧一遍，
       * 现场根本标不出来。重建期间关中断，理由与 g<n> 完全一样：
       * 像素中断（8 kHz）不能读到半张表，否则会闪一帧错色。
       * 关中断里只做查表和三次写 CCR，不做乘除 —— 乘除都在 scan_lut_build 里。 */
      uint16_t wb[3];

      if (parse3_u16(s, n, wb, (uint16_t)SCAN_WB_MAX) == 3U) {
        uint32_t save;

        s_wb[0] = wb[0];
        s_wb[1] = wb[1];
        s_wb[2] = wb[2];
        cs_enter(&save);
        lut_build(s_per);
        if (s_led_hold != 0U) {
          led_hold_apply();     /* L 压着三路：按新表把那三个 CCR 重算一遍 */
        } else {
          eng_load(s_pix);      /* 常规路径：把当前像素按新表重新写一遍 */
        }
        cs_exit(save);
      } else if (n > 1U) {
        printf("[P2H] 用法：W 或 W <r> <g> <b>（各 0..1000 ‰）\r\n");
      }
      wb_report();
      break;
    }

    case 'f':
      if ((v < 0L) || (v >= (long)PROTO_PX)) {
        printf("[P2H] offset 范围 0..399 槽\r\n");
      } else {
        uint32_t save;

        s_offset = (uint16_t)v;
        cs_enter(&save);
        s_pix = (uint16_t)s_offset;
        eng_load(s_pix);
        cs_exit(save);
        printf("[P2H] offset = %ld 槽\r\n", v);
      }
      break;

    case 'M':
      if ((v >= 0L) && (v < (long)CORE_MOT_MODE_NUM)) {
        scan_mot_stop(&s_mot);
        s_sweep   = 0U;
        s_open_en = 0U;
        mot_setup_mode((uint8_t)v);
        printf("[P2H] 电机制式 -> %s（停止 CCR=%lu，满油门 CCR=%lu）\r\n",
               core_mot_cfg((uint8_t)v)->name,
               (unsigned long)core_mot_permil_to_ccr((uint8_t)v, 0U),
               (unsigned long)core_mot_permil_to_ccr((uint8_t)v, 1000U));
        printf("[P2H] 接着发 t 扫一遍；哪个制式能让电机转就用哪个\r\n");
      } else {
        printf("[P2H] 制式只有 0/1/2\r\n");
      }
      break;

    case 't':
      /* 台架扫描：不看索引、不看状态机，纯开环一步一步加。
       * 这一条能把"MCU 在不在发油门"和"电调/接线为什么不动"彻底分开：
       * 扫的时候 CCR1 会从 0 一路涨到 4200，串口每一档都打出来。 */
      scan_mot_stop(&s_mot);
      s_open_en  = 0U;
      s_sweep    = 1U;
      s_sweep_pm = 0U;
      s_sweep_t  = HAL_GetTick();
      s_duty_pm  = 0U;
      mot_apply(0U);
      printf("[P2H] 台架扫描开始：0→1000‰，每 1.2 s 加 100‰（不看索引）\r\n");
      printf("[P2H] 空载请先夹住电机/卸掉鼓；扫到 1000‰ 会一直保持到扫完\r\n");
      printf("[P2H] 若 CCR1 在涨而电机不转 → 问题在电调供电/接线/电机，不在 MCU\r\n");
      break;

    case 'w':
      reg_dump();
      break;

    case 'v':
      /* 电压表：PA1 / PA2 用 ADC1 读，单位 mV。
       * 用途：手上没有万用表时量红外那一小段电路——
       *   把 IR_IN 测试针用杜邦线接到 PA1(排针上)，
       *   不遮挡应接近 0 mV（接收管导通、把 100k 拉低），
       *   遮挡或没光则接近 3300 mV（100k 上拉把节点顶到 3V3）。
       *   再把 R1(100Ω) 与发射管之间那点接到 PA2，可看发射管是否真的在通流
       *   （约 1100~1400 mV = 在亮；≈3300 mV = 没电流，管子/焊点有问题）。 */
      probe_report();
      break;

    case 'B':
      if ((v == 115200L) || (v == 230400L) || (v == 460800L) || (v == 921600L)) {
        baud_set((uint32_t)v);
      } else {
        printf("[P2H] 只支持 115200 / 230400 / 460800 / 921600\r\n");
      }
      break;

    case 'x':
      selftest();
      break;

    case 'e':
      stats_dump();
      break;

    case 'z':
      s_exti_cnt = 0U;
      s_frames   = 0U;
      s_fr_ok    = 0U;
      s_fr_drop  = 0U;
      s_rx_bytes = 0U;
      s_bad_run  = 0U;
      s_warned_bad = 0U;
      s_ir_low_seen = 0U;
      s_uif_swallow = 0U;          /* 相位重置的抢跑计数一起清 */
      /* 音频那一路的计数器一起清（环形缓冲里的样本不动：清统计不该造成断音） */
      s_aud_ur                  = 0U;
      s_aud_fill                = 0U;
      s_audio.n_ok              = 0U;
      s_audio.n_bad             = 0U;
      s_audio.n_crc             = 0U;
      s_audio.n_gap             = 0U;
      s_audio.n_ring_drop       = 0U;
      s_audio.seq_have          = 0U;
      s_wire.n_tag_bad          = 0U;
      s_beep_n                  = 0U;     /* 提示音次数同理：只清计数，不打断正在响的 */
      printf("[P2H] 统计已清零\r\n");
      break;

    default:
      printf("[P2H] 不认识 '%c'，发 ? 看命令表\r\n", s[0]);
      break;
  }
}

/* ============================ 9b. 电压表（诊断用） ============================
 *
 * 手上没有万用表时，用 PA1 / PA2 这两根 ADC 脚当电压表量红外那一小段电路。
 * 直接写寄存器，不初始化 HAL 的 ADC：它只在 `v` 命令里用一次，不占中断、不影响时序。
 *
 *   PA1 = ADC1_IN1   PA2 = ADC1_IN2
 * 接法（杜邦线，一根就够）：
 *   · IR_IN 测试针 → PA1：不遮挡应≈0 mV（接收管导通把 100 k 拉低），
 *                          遮挡/没光≈3300 mV（100 k 上拉顶到 3V3）。
 *   · R1(100Ω) 与发射管之间 → PA2：≈1100–1400 mV 表示发射管在通流（在亮）；
 *                                  ≈3300 mV 表示没电流，管子/焊点/极性有问题。
 */
static void adc_probe_init(void)
{
  static uint8_t inited;
  GPIO_InitTypeDef g = {0};

  if (inited != 0U) {
    return;
  }
  inited = 1U;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  g.Pin  = GPIO_PIN_1 | GPIO_PIN_2;
  g.Mode = GPIO_MODE_ANALOG;
  g.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &g);

  __HAL_RCC_ADC1_CLK_ENABLE();
  ADC123_COMMON->CCR = (1UL << 16);          /* ADCPRE=01 → PCLK2/4 = 21 MHz（上限 36） */
  ADC1->CR1  = 0U;
  ADC1->CR2  = 0U;
  ADC1->SMPR2 = (7UL << 3) | (7UL << 6);     /* ch1 / ch2：480 周期采样 */
  ADC1->SQR1 = 0U;                            /* 序列长度 = 1 */
  ADC1->CR2 |= ADC_CR2_ADON;

  for (volatile uint32_t i = 0U; i < 20000UL; i++) { }   /* tSTAB */
}

static uint16_t adc_mv(uint8_t ch)
{
  uint32_t guard = 0U;
  uint32_t raw;

  ADC1->SQR3 = (uint32_t)ch;
  ADC1->CR2 |= ADC_CR2_SWSTART;
  while (((ADC1->SR & ADC_SR_EOC) == 0U) && (++guard < 200000UL)) { }
  raw = ADC1->DR & 0x0FFFU;
  return (uint16_t)((raw * 3300UL) / 4095UL);
}

static void probe_report(void)
{
  uint16_t a1;
  uint16_t a2;

  adc_probe_init();
  a1 = adc_mv(1U);
  a2 = adc_mv(2U);

  printf("[V] PA1=%u mV  PA2=%u mV  PB8(IDX)=%u  ir_low_seen=%u\r\n",
         (unsigned)a1, (unsigned)a2,
         (unsigned)s_ir_lvl, (unsigned)s_ir_low_seen);
  printf("[V] 判读：PA1≈0 收光正常 / ≈3300 没光；PA2≈1200 发射管在通流 / ≈3300 没电流\r\n");
}

/* ============================ 10. 状态行 ============================ */

/* 这一行的格式与 PC 端 protocol.parse_status() 对齐（key=value 空格分隔）。
 * PC 端拿 rpm 做两件事：①"跟随转速"定帧率 ②热模型估温。改了字段名要同步改 PC。
 *
 * line[] 的长度是按"每个计数器都到 4294967295"算出来的上界，不是拍脑袋：
 * 当前所有字段全按最大值实算约 473 字节（含 uif= 与 w=），加结尾 NUL 要 474，所以给 480。
 * 下面 n < sizeof(line) 只是兜底 —— 真被截断的整行会被静默丢掉
 * （面板上表现为"状态行没了"），所以宁可给宽一点。
 *
 * 【已知不一致】CDC 那一路的行缓冲仍是 448（APP_CDC_TX_SIZE），小于这里的 480。
 * 实测行约 400 字节，正常跑不触发；只有"所有计数器同时逼近 2^32"这种不现实场景
 * 才会被切成两包。要彻底对齐得把 APP_CDC_TX_SIZE 也加到 480（+32 B RAM）。 */
static void status_report(uint32_t now)
{
  char     line[480];
  int      n;
  char     s_t[16];
  char     s_rpm[12];
  char     s_fps[12];
  char     s_arr[12];
  uint32_t t_us;
  uint32_t rpm;
  uint32_t fps_x100;
  uint32_t arr;
  uint32_t msk_left;
  uint8_t  measured;

  if ((now - s_status_ms) < 1000UL) {
    return;
  }
  s_status_ms = now;

  /* 有没有"可信的"转速：必须真的量到过间隔，而且还没超过失锁门限（判据同 idx_meas_valid）。
   * 只按 seen 判断会拿标称 50 ms 冒充 1200 rpm —— 电机停着也报 1200，最误导人。 */
  t_us     = s_idx.last_gap_us;
  measured = idx_meas_valid();
  if (measured == 0U) {
    t_us = 0U;
  }

  rpm = (t_us != 0U) ? (60000000UL / t_us) : 0UL;
  fps_x100 = scan_t_us_to_fps_x100(t_us);
  arr = core_t_us_to_arr_n(t_us, (uint32_t)PROTO_PX);

  if (measured != 0U) {
    (void)snprintf(s_t,   sizeof(s_t),   "%lu", (unsigned long)t_us);
    (void)snprintf(s_rpm, sizeof(s_rpm), "%lu", (unsigned long)rpm);
    (void)snprintf(s_fps, sizeof(s_fps), "%lu.%02lu",
                   (unsigned long)(fps_x100 / 100UL), (unsigned long)(fps_x100 % 100UL));
    (void)snprintf(s_arr, sizeof(s_arr), "%lu", (unsigned long)arr);
  } else {
    (void)snprintf(s_t,   sizeof(s_t),   "--");
    (void)snprintf(s_rpm, sizeof(s_rpm), "--");
    (void)snprintf(s_fps, sizeof(s_fps), "--");
    (void)snprintf(s_arr, sizeof(s_arr), "--");
  }

  /* 屏蔽还剩多少毫秒（0 = 没在屏蔽）。只读一次 TIM5，免得两个值对不上。 */
  {
    uint32_t now_us = TIM5->CNT;

    msk_left = (core_idx_masked(&s_idx, now_us) != 0U)
                   ? (s_idx.mask_until_us - now_us) : 0UL;
  }

  n = snprintf(line, sizeof(line),
      "[S1] t=%lu T=%sus rpm=%s fps=%s lock=%u ok=%lu gl=%lu lost=%lu msk=%lu mskn=%lu uif=%lu "
      "duty=%u ccr=%lu k3=%u "
      "bad=%lu drop=%lu rok=%lu fok=%lu seq=%u off=%u per=%lu w=%u gain=%u rx=%lu cdc=%lu ir=%u irl=%u "
      "fg=%lu fr=%u aud=%u arb=%u aur=%lu aok=%lu aba=%lu bp=%u bpn=%lu src=%s mot=%s dir=%u\r\n",
      (unsigned long)((now - s_boot_ms) / 1000UL),
      s_t,
      s_rpm,
      s_fps,
      (unsigned)(((s_idx.lost == 0U) && (measured != 0U)) ? 1U : 0U),
      (unsigned long)s_idx.ok_cnt,
      (unsigned long)s_idx.glitch_cnt,
      (unsigned long)s_idx.lost_cnt,
      (unsigned long)msk_left,
      (unsigned long)s_idx.mask_cnt,
      (unsigned long)s_uif_swallow,   /* uif = 被吃掉的迟到更新事件次数（抖动诊断） */
      (unsigned)s_duty_pm,
      (unsigned long)TIM4->CCR1,
      (unsigned)key3_level(),
      (unsigned long)s_rx.n_bad,
      (unsigned long)s_fr_drop,
      (unsigned long)s_rx.n_ok,      /* rok = 收到并通过校验的帧数（proto 计数器） */
      (unsigned long)s_frames,       /* fok = 真正提交上屏的帧数 */
      (unsigned)s_seq_last,
      (unsigned)s_offset,
      (unsigned long)s_per,
      (unsigned)PROTO_W,             /* w = 列数（上位机据此自动适配帧长） */
      (unsigned)s_gain,
      (unsigned long)s_rx_bytes,
      (unsigned long)s_cdc_bytes,
      (unsigned)s_ir_lvl,
      (unsigned)s_ir_low_seen,
      (unsigned long)s_fg_cnt,
      (unsigned)((GPIOE->ODR & GPIO_PIN_6) != 0U ? 1U : 0U),
      (unsigned)s_aud_on,                        /* aud = 是否真的在放 */
      (unsigned)audio_ring_level(&s_ring),       /* arb = 环形缓冲当前字节数 */
      (unsigned long)s_aud_ur,                   /* aur = 半缓冲没填满的次数（只在受控播放态计） */
      (unsigned long)s_audio.n_ok,               /* aok = 收到的合法音频包数 */
      (unsigned long)s_audio.n_bad,              /* aba = 音频坏包数 */
      /* bp = 提示音是否正在响（DAC 真在跑且发生器没走完）；bpn = 累计下发次数 */
      (unsigned)(((s_aud_on != 0U) && (audio_beep_active(&s_beep) != 0U)) ? 1U : 0U),
      (unsigned long)s_beep_n,
      (s_src_forced != 0U) ? "FORCE" : ((s_src == SRC_PC) ? "PC" : "PAT"),
      (s_sweep != 0U) ? "SWEEP" : scan_mot_name(s_mot.st),
      (unsigned)s_mot.dir);

  /* 走 printf（= USART1 + USB CDC 两路），不要再直接 HAL_UART_Transmit：
   * 那样只有 PA9 上有状态行，上位机连的是核心板 Type-C 的虚拟串口，
   * 面板上的 rpm/lock 永远是 "--"。 */
  if ((n > 0) && (n < (int)sizeof(line))) {
    printf("%s", line);
  }
}

/* ============================ 11. 初始化 ============================ */

static uint8_t rx_dma_start(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* USART1_RX 固定走 DMA2 Stream5 通道 4（RM0090 表 43）。
   * 用循环模式：不产生"传完了"的事件，主循环靠 NDTR 差值自己追进度，
   * 所以整条接收链没有一个中断，8 kHz 的像素中断不会被它拖。 */
  s_hdma_rx.Instance                 = DMA2_Stream5;
  s_hdma_rx.Init.Channel             = DMA_CHANNEL_4;
  s_hdma_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
  s_hdma_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
  s_hdma_rx.Init.MemInc              = DMA_MINC_ENABLE;
  s_hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  s_hdma_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
  s_hdma_rx.Init.Mode                = DMA_CIRCULAR;
  s_hdma_rx.Init.Priority            = DMA_PRIORITY_HIGH;
  s_hdma_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;

  if (HAL_DMA_Init(&s_hdma_rx) != HAL_OK) {
    return 0U;
  }
  if (HAL_DMA_Start(&s_hdma_rx, (uint32_t)(&huart1.Instance->DR),
                    (uint32_t)s_dma_buf, APP_RX_DMA_LEN) != HAL_OK) {
    return 0U;
  }
  SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
  s_dma_pos = 0U;
  return 1U;
}

void app_init(void)
{
  uint32_t i;
  uint8_t *dst;

  s_boot_ms   = HAL_GetTick();
  s_status_ms = s_boot_ms;
  s_mot_tick  = s_boot_ms;

  /* --- 灯先灭：统一走 3×16 亮度表的 0 级，极性只在 scan_ccr() 里定义一次 --- */
  {
    /* 【先把像素时钟设成当前列数对应的上电值】
     * tim.c 里 CubeMX 写的是 ARR=20999，那是 25 列（400 槽）的 1200 rpm 值。
     * 50 列（800 槽）时每槽时间要减半，必须改成 10499，否则：
     *   · 状态行的 per= 从上电起就报错；
     *   · 没有索引脉冲时（自由运行 n、或电机还没起转）画面会被拉成 2 倍宽。 */
    uint32_t arr0 = core_t_us_to_arr_n(50000UL, (uint32_t)PROTO_PX);
    uint32_t per  = arr0 + 1U;

    TIM1->ARR = arr0;
    s_per     = per;
    lut_build(per);
    TIM1->CCR1 = s_lut[0][0];         /* 0 级 = 黑（lv=0 恒为 CCR=per，见 scan.h） */
    TIM1->CCR2 = s_lut[1][0];
    TIM1->CCR3 = s_lut[2][0];
  }
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);   /* 8 kHz 像素中断 */

  led_set(0U);
  lock_set(0U);
  GPIOE->BSRR = (uint32_t)(SYNC_Pin | ROW_Pin) << 16;

  /* --- T1：TIM5 起 1 MHz 自由计数器，量索引周期用 --- */
  TIM5->CNT = 0U;
  (void)HAL_TIM_Base_Start(&htim5);

  /* --- FR(PE6)：电机方向脚。板上 CN1_3 直连 PE6，没有上下拉，
   * 复位后是浮空输入 —— 驱动板很可能因此判成"方向未定义"直接不转。
   * 这里明确拉高（正转），把"转不转"和"方向"这两件事分开。 --- */
  {
    GPIO_InitTypeDef fr = {0};

    fr.Pin   = GPIO_PIN_6;
    fr.Mode  = GPIO_MODE_OUTPUT_PP;
    fr.Pull  = GPIO_NOPULL;
    fr.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_6, GPIO_PIN_SET);
    HAL_GPIO_Init(GPIOE, &fr);
  }

  /* --- 电机：先把 CCR 写成 0（= 恒高 = 停），再起 PWM --- */
  mot_setup_mode((uint8_t)APP_MOT_MODE);
  scan_mot_init(&s_mot);
  mot_apply(0U);

  /* --- 收帧 --- */
  proto_rx_init(&s_rx, s_sink, PROTO_DATA_BYTES);
  s_active = NULL;
  s_pend   = NULL;
  dst      = buf_free();
  s_rx.dst = (dst != NULL) ? dst : s_sink;

  /* --- 音频：先把三层的对象接好。DAC/TIM6 上电【不】起：
   * 只有 A1（受控播放）或 P（提示音）才会让它们跑起来（见 §5b）。
   * 顺序讲究：wire 要拿着 proto 和 audio 的指针，所以两个 init 必须在它前面。 */
  audio_ring_init(&s_ring);
  audio_rx_init(&s_audio, &s_ring);
  audio_beep_init(&s_beep);
  wire_init(&s_wire, &s_rx, &s_audio);

  /* TIM6 重装成 16 kHz。CubeMX 生成的是 ARR=10499（8 kHz），
   * 拿它播 16 kHz 采样的音频会低一个八度。这里只改运行时参数，
   * 不动 CubeMX 的 tim.c（下次生成也不会被覆盖掉）。 */
  htim6.Init.Period = APP_AUD_TIM6_ARR;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) {
    printf("[P2H] WARN TIM6 重装失败：音频会按 8 kHz 播（低一个八度）\r\n");
  }

  if (rx_dma_start() == 0U) {
    printf("[P2H] WARN DMA 接收起不来，收不到上位机的图\r\n");
  }

  /* --- 按键 --- */
  for (i = 0U; i < 3U; i++) {
    core_key_init(&s_key[i]);
  }
  core_idx_init(&s_idx, 50000U);      /* 标称 1200 rpm 的基线 */

  /* KEY3 的初值直接灌进消抖器，避免"开关本来就停在按下位"在上电 20 ms 后被
   * 当成一次真实按键事件（那会把刚起转的电机又停掉）。 */
  {
    uint8_t k3 = key3_level();

    s_key[2].raw    = k3;
    s_key[2].stable = k3;
  }
  /* 自动起转不在这里做：上电瞬间 PE4 上的 100 nF 还没充到高电平，
   * 这时候读 KEY3 很容易读成"按下"。推迟到主循环里 200 ms 之后再武装。 */
  s_arm_at_ms = s_boot_ms + 200U;

  /* --- 本地图案先垫上：没接 PC 也能看见东西 --- */
  s_src        = SRC_PAT;
  s_src_forced = 0U;              /* 不强制：上位机一推图就自动切过去 */
  s_pat_shown  = 0U;
  (void)pattern_show(APP_PAT_DEF);

  /* --- banner：把"配错了会静默出错"的几项直接打出来 --- */
  printf("\r\n\r\n");
  printf("==================================================\r\n");
  printf("[P2H] NJUST JLC-CUP mech-scan TV  ver %s\r\n", APP_VER);
  printf("[P2H] build %s %s\r\n", __DATE__, __TIME__);
  printf("[P2H] SYSCLK=%lu Hz\r\n", (unsigned long)SystemCoreClock);
  printf("[P2H] TIM1 per=%lu -> %lu Hz（一个周期 = 一个像素）\r\n",
         (unsigned long)__HAL_TIM_GET_AUTORELOAD(&htim1) + 1U,
         (unsigned long)(168000000UL / (__HAL_TIM_GET_AUTORELOAD(&htim1) + 1U)));
  printf("[P2H] TIM5 psc=%lu -> %lu Hz（1 µs 时基）\r\n",
         (unsigned long)htim5.Init.Prescaler,
         (unsigned long)(84000000UL / (htim5.Init.Prescaler + 1UL)));
  printf("[P2H] UART1 %lu 8N1，DMA2_Stream5 循环收帧\r\n", (unsigned long)APP_BAUD);
  printf("[P2H] 协议：608 B/帧（AA55 + 600B RGB444 位平面 + CRC16）\r\n");
  printf("[P2H] 音频：%u Hz / 8bit / 单声道，DAC1(PA4) + TIM6(ARR=%lu) + DMA1_Stream5\r\n",
         (unsigned)AUDIO_SAMPLE_HZ, (unsigned long)htim6.Init.Period);
  printf("[P2H] 音频包 263 B（AA56 + 256 样本 + CRC16），DMA %u 半字（半缓冲 32 ms），环 %u B\r\n",
         (unsigned)APP_AUD_DMA_SAMPLES, (unsigned)AUDIO_RING_SIZE);
  printf("[P2H] 音频出声只认命令：A1 = 受控播放（首次前先 A1，收包只会进缓冲）；"
         "P = 提示音 %u ms/%lu Hz 默认档\r\n",
         (unsigned)AUDIO_BEEP_MS, (unsigned long)(AUDIO_BEEP_HZ_X100 / 100UL));
  printf("[P2H] 帧缓存 3×600B，索引脉冲处整帧提交\r\n");
  {
    const uint32_t need_ccxp = (uint32_t)(TIM_CCER_CC1P | TIM_CCER_CC2P | TIM_CCER_CC3P);
    const uint32_t need_od   = (uint32_t)(RGB_R_Pin | RGB_G_Pin | RGB_B_Pin);
    uint32_t ccer   = TIM1->CCER;
    uint32_t otyper = GPIOE->OTYPER;
    uint8_t  pol_ok = (((ccer   & need_ccxp) == need_ccxp) ? 1U : 0U);
    uint8_t  od_ok  = (((otyper & need_od  ) == need_od  ) ? 1U : 0U);

    printf("[P2H] RGB 驱动 polLow=%s openDrain=%s（CCER=%08lX OTYPER=%08lX）\r\n",
           (pol_ok != 0U) ? "OK" : "BAD",
           (od_ok  != 0U) ? "OK" : "BAD",
           (unsigned long)ccer, (unsigned long)otyper);
    if ((pol_ok == 0U) || (od_ok == 0U)) {
      printf("[P2H] WARN 与预期不符：见 scan.h 里 scan_ccr() 的极性说明\r\n");
    }
  }
  /* 白平衡：现场核对"烧的是哪版"最快的一眼。默认 1000/925/700 就是实机标定的
   * R:G:B = 15:6:4；发 W 可在线改，1000/1000/1000 即旁路。 */
  printf("[P2H] RGB wb=%u/%u/%u（‰，R/G/B；W 命令可改）\r\n",
         (unsigned)s_wb[0], (unsigned)s_wb[1], (unsigned)s_wb[2]);
  if (key3_level() != 0U) {
    printf("[P2H] 提示：KEY3 自锁停在按下位（它只管拨动切换，不影响自动起转）\r\n");
  }
  printf("[P2H] 发 ? 看命令表；上位机连上后直接推图即可\r\n");
  printf("==================================================\r\n");
}

/* ============================ 12. 主循环 ============================ */

void app_loop(void)
{
  uint32_t now = HAL_GetTick();

  rx_poll();
  rx_poll_cdc();          /* 核心板 Type-C 那条 CDC：上位机推的帧从这里进来 */

  /* 红外/索引电平：只读一位，主循环几千 Hz，抓得住任何一次闪烁 */
  s_ir_lvl = (uint8_t)(((GPIOB->IDR & (1UL << 8)) != 0UL) ? 1U : 0U);
  if (s_ir_lvl == 0U) {
    s_ir_low_seen = 1U;
  }
  {
    uint8_t fg = (uint8_t)(((GPIOB->IDR & (1UL << 7)) != 0UL) ? 1U : 0U);

    if (fg != s_fg_last) {
      s_fg_last = fg;
      s_fg_cnt++;
    }
  }

  /* 上电 200 ms 后自动起转：等 PE4 上的 100 nF 充起来，别把"电容没充好"读成"按键按下"。
   * 只做一次；之后开关拨动就是停/跑切换。 */
#if (APP_MOT_AUTO_ARM != 0)
  if ((s_arm_at_ms != 0U) && (now >= s_arm_at_ms)) {
    s_arm_at_ms = 0U;
    if (s_mot.st == (uint8_t)SCAN_MOT_IDLE) {
      scan_mot_arm(&s_mot, now);
      printf("[P2H] motor 自动 arm（上电 200 ms 后）\r\n");
    }
  }
#endif

  mot_service(now);
  idx_service(now);
  aud_check();            /* DMA 被硬件关掉时把 aud= 降回 0，别让面板骗人 */

  /* 按键：KEY1 下一张图案、KEY2 交回上位机、KEY3 电机停/跑切换 */
  core_key_scan(&s_key[0], (uint8_t)((HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET) ? 1U : 0U), now);
  core_key_scan(&s_key[1], (uint8_t)((HAL_GPIO_ReadPin(KEY2_GPIO_Port, KEY2_Pin) == GPIO_PIN_RESET) ? 1U : 0U), now);
  core_key_scan(&s_key[2], key3_level(), now);

  if (core_key_take(&s_key[2]) != 0U) {
    motor_toggle(now);
  }

  if (core_key_take(&s_key[0]) != 0U) {
    s_src        = SRC_PAT;
    s_src_forced = 1U;
    s_pat        = (uint8_t)((s_pat + 1U) % (uint8_t)SCAN_PAT_COUNT);
    s_pat_shown  = 0U;          /* 换了图案，必须重建一次 */
    printf("[P2H] KEY1 -> 图案 %s（画面上只有它，直到按 KEY2）\r\n",
           scan_pat_name(s_pat));
  }
  if (core_key_take(&s_key[1]) != 0U) {
    s_src        = SRC_PC;
    s_src_forced = 0U;
    printf("[P2H] KEY2 -> 交给上位机（没图时显示 %s）\r\n", scan_pat_name(s_pat));
  }

  /* 图案该出的时候出：按了键 / 掉帧回落，都在这里补上；
   * 三块缓存都被占着时（上位机猛推帧）会等到下一个帧边界再成功，不用管。 */
  if ((s_src == SRC_PAT) && (s_pat_shown == 0U)) {
    (void)pattern_show(s_pat);
  }

  /* PC 断流：让画面回到本地图案，别停在一张不动的旧图上骗人。
   * 这里不置 s_src_forced，所以上位机一恢复推图就自动切回去。
   *
   * 【比较必须是有符号的】上面的 rx_poll()/rx_poll_cdc() 会收帧，收到就执行
   * s_last_frame_ms = HAL_GetTick()；那个值可能比本轮开头取的 now 更新（tick 刚
   * 跨过 1 ms 边界）。无符号相减会瞬间下溢成 42 亿，于是"刚收到帧"反而被判成
   * "2 秒没收到帧" → 回落色带，下一帧又切回 PC —— 现场就是色带闪个不停，而且
   * 帧率越高撞上边界的概率越大。有符号差同时兼容 HAL_GetTick 的 49 天回绕。 */
  if ((s_src == SRC_PC) && (s_pat_shown == 0U) &&
      ((int32_t)(now - s_last_frame_ms) > (int32_t)APP_FRAME_TIMEOUT_MS)) {
    s_src = SRC_PAT;
    printf("[P2H] %u ms 没收到帧 -> 回落本地图案 %s\r\n",
           (unsigned)APP_FRAME_TIMEOUT_MS, scan_pat_name(s_pat));
  }

  status_report(now);
}
