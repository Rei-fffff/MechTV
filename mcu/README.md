# 单片机层 · STM32F407 固件

这是整台机器的"实时性"部分：**8 kHz 的像素中断**、**红外索引同步**、**电机 PI 闭环**。
三者跑在同一颗 168 MHz 的 STM32F407VE 上。

```
上位机 ──USB CDC──▶ wire.c 分流 ──▶ proto.c 帧解析 ──▶ 三缓冲
                                                          │
 鼓转一圈 = 400 槽 = 一帧                                   │ 索引脉冲时整帧提交
                                                          ▼
 红外索引 PB8 ──▶ TIM5(1 MHz) 量 T ──┬──▶ TIM1 ARR = 0.42·T
                                     └──▶ 帧率误差 ──▶ 电机 PI
                                                          │
                              TIM1 三路 PWM ──▶ PE9/PE11/PE13
```

## 目录

```
mcu/
├─ Core/Src/
│  ├─ app.c          设备层：寄存器、中断、调度（唯一 include HAL 的模块）
│  ├─ core.c         纯逻辑：时序换算、索引判据、按键消抖、电机制式表
│  ├─ proto.c        纯逻辑：图像帧协议 + 文本行
│  ├─ scan.c         纯逻辑：测试图案、亮度表、电机闭环
│  ├─ audio.c        纯逻辑：音频环形缓冲（板上已不出声，留给 wire.c 分流用）
│  ├─ wire.c         纯逻辑：一根线上的多路解复用
│  └─ main.c / tim.c / gpio.c / …    CubeMX 生成 + 手工补丁
├─ Core/Inc/         对应头文件
├─ Drivers/          ST HAL + CMSIS（各自许可见 ../THIRD_PARTY.md）
├─ Middlewares/      STM32 USB Device Library（CDC）
├─ USB_DEVICE/       CDC 应用层（usbd_cdc_if.c 把收到的字节转给 app）
├─ Makefile          arm-none-eabi-gcc 构建
├─ cubemx_source.ioc CubeMX 工程文件
├─ F407.code-workspace  VS Code + EIDE 工程
├─ firmware/         预编译的 hex/bin（免工具链直接烧）
└─ tools/            flash.cmd 烧录脚本、pctest 电脑端单测
```

**分层的硬规矩**：`core.c / proto.c / scan.c / audio.c / wire.c` **不许 include 任何 HAL 头文件**。
所以它们能在电脑上用 gcc 直接编译、直接跑单测——`tools/pctest` 就是这么来的。

## 构建

```bash
cd mcu
make -j8 BUILD_DIR=build/Debug TARGET=F407
# 产物：build/Debug/F407.{elf,hex,bin,map}
```

依赖 `arm-none-eabi-gcc` 和 `make`。也可以用 VS Code + EIDE 打开 `F407.code-workspace`，`Ctrl+Shift+B`。

实测产物（P2H-v13）：`text 52 788 / data 352 / bss 31 976`，`.bin` 53 148 B。

## 烧录

```bash
cd mcu
tools\flash.cmd                                          # 会先自检探针和板子 CDC
```

或直接：

```bash
probe-rs download --chip STM32F407VE --protocol swd --speed 100 build/Debug/F407.elf
probe-rs reset   --chip STM32F407VE --protocol swd --speed 100
```

> ⚠️ **烧录前先断电调电源**：MOT_PWM（PB6）板上是 4.7 kΩ 下拉，驱动板低电平 = 转。
> 固件没跑起来时上电，电机会满油门。

## 电脑端单测（不用板子）

```bash
cd mcu/tools/pctest
run_tests.cmd
```

纯 C 直接 `gcc` 编译跑，覆盖 `core.c / scan.c / audio.c / wire.c`，**326 条断言**：

| 模块 | 断言数 | 测什么 |
|---|---|---|
| `core_test` | 116 | 周期/ARR 换算、索引毛刺与失锁、按键消抖、电机制式表 |
| `scan_test` | 62 | 测试图案、3×16 亮度表、电机闭环（用假对象模拟转速） |
| `audio_test` | 109 | 环形缓冲、音频包 CRC、提示音合成 |
| `wire_test` | 39 | 一根字节流里图像/音频/文本三路分流、截断恢复 |

## 关键常量（改之前先读 docs）

| 常量 | 位置 | 当前值 | 含义 |
|---|---|---|---|
| `APP_VER` | `app.c` | `P2H-v13` | 全工程唯一一处版本号 |
| `PROTO_W` / `PROTO_H` | `proto.h` | 25 / 16 | 列数 / 行数，帧长随之推导（608 B） |
| `SCAN_WB_DEF_*` | `scan.h` | 1000 / 925 / 700 | 白平衡（‰），二次标定 |
| `APP_GAIN_DEF` | `app.c` | 100 | 亮度增益 % |
| `SCAN_LED_CCR_INVERT` | `scan.h` | 1 | **CCR 越小越亮**，`CCR=0` 满亮 |
| `APP_FRAME_TIMEOUT_MS` | `app.c` | 2000 | 这么久没收到帧就回落本地图案 |

细节见 [../docs/](../docs/)。
