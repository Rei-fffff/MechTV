/* ============================================================================
 * app.h —— 设备层（二阶段）
 *
 * 分工：
 *   core.c   纯逻辑：转速↔周期↔ARR、索引毛刺/失锁、按键消抖、电机制式表
 *   proto.c  收帧协议：CRC16 / 状态机 / 位平面
 *   scan.c   成像逻辑：测试图案 / 亮度表 / 电机闭环
 *   audio.c  音频：环形缓冲 / AA56 包 / 提示音
 *   wire.c   一根线上的三路分流
 *   app.c    本文件：只做"读寄存器、写寄存器、调度上面几层"，是唯一沾 HAL 的地方
 * ========================================================================== */
#ifndef __APP_H
#define __APP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

void app_init(void);
void app_loop(void);

/* TIM1 更新中断的快速通道。实现在 app.c，由 stm32f4xx_it.c 的 USER CODE 区
 * 直接调用（不走 HAL，省掉一轮状态机判断）。频率 = 8 kHz，函数体必须短：
 * 只做"装下一个像素"。 */
void app_tim1_uev(void);

/* USB CDC 收到的字节交给主循环。**在 USB 中断里调用**，只做拷贝、不解析、不 printf。
 *
 * 为什么要有这条：本机没有独立 USB-TTL，上位机只能走核心板那条 Type-C 枚举出来的
 * 虚拟串口（设备名 COMx，VID:PID = 0483:5740）。固件原来只在 USART1(PA9/PA10)
 * 上收帧，所以上位机把 608 B 一帧发到 COM 口时，CDC 的 OUT 端点收下数据、重新挂上
 * 端点，然后原地丢掉 —— 板上永远显示本地图案，看起来就是"上位机控制不了"。 */
void app_cdc_rx_push(const uint8_t *p, uint32_t n);

#ifdef __cplusplus
}
#endif

#endif /* __APP_H */
