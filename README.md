# 机械扫描电视 · Mechanical Scanning TV

**一台用旋转鼓做行扫描的 25×16 彩色显示器**：鼓上有 16 个孔，一圈把它分成 16 个 22.5° 的窗口，
每个窗口只放一行；每行再用 TIM1 的三路 PWM 在时间上切出 25 个像素。
一圈 400 个像素槽 = 一幅 25×16 的 RGB444 画面。

STM32F407VE 负责三件事：把上位机推来的帧写进缓存、在**红外索引脉冲**那一瞬整帧切换、
用 PI 闭环把鼓的转速锁到目标帧率上。

| ① 机架：电机 + 夹头 + 红外对管（鼓体已取下） | ② 装上鼓体 |
|---|---|
| ![](docs/images/device.jpg) | ![](docs/images/drum.jpg) |


```
上位机 host/host_min.py ──USB CDC──▶ wire.c 分流 ──▶ proto.c 帧解析 ──▶ 三缓冲
                                                                    │
   鼓转一圈 = 400 个像素槽 = 一帧                                      │ 索引脉冲时整帧提交
                                                                    ▼
   红外索引 PB8 ──▶ TIM5(1 MHz) 量周期 T ──┬──▶ TIM1 ARR（=0.42·T，400 槽均分）
                                           └──▶ 帧率误差 ──▶ 电机 PI 油门
                                                                    │
                                    TIM1 三路 PWM ──▶ PE9/PE11/PE13 三色 LED
```

> **为什么是 25 列？** 不是省钱，是光学极限。实测（`docs/images/stripe_color.png`）：
> 1 像素宽（0.45°）的红绿条纹会糊成均匀黄色，2 像素（0.9°）才分得开——模糊光斑约 0.9°，
> 而 22.5°/25 = 0.9°。**25 列正好卡在极限上，再加列数只是把像素做到光斑以下。**
> 完整的验证过程与数据见 [docs/09](docs/09_边界与已知问题.md) A1b。

---

## 关键指标

| 项 | 值 |
|---|---|
| 分辨率 | 25 × 16 = 400 像素 |
| 色深 | RGB444，每通道 16 级 |
| 一圈像素槽 | 400（每行占 22.5°） |
| 像素中断 | 5–20 kHz（随帧率变化，20 fps 时 8 kHz、每槽 125 µs） |
| 帧率 | 12.5 – 50 fps，由索引周期闭环决定 |
| 帧格式 | 608 B：`AA 55 │ LEN=600 │ SEQ │ FMT=0x01 │ 600 B 位平面 │ CRC16` |
| 串口 | USB CDC（虚拟串口），也可走 UART 921600 |
| 固件版本 | **P2H-v13** |
| 占用 | text 52 788 / data 352 / bss 31 976，`.bin` 53 148 B |

---

## 仓库结构

按"三条链路"分成三层，每一层都能单独看懂、单独构建：

```
MechTV/
├─ hardware/                ① 硬件层：嘉立创 EDA 工程（原理图 + PCB）
│  ├─ MechTV-hardware-2026-10-28.epro2
│  └─ README.md             引脚表、三路 LED 驱动拓扑、危险项
│
├─ mcu/                     ② 单片机层：STM32F407 固件
│  ├─ Core/Src/             app.c（设备层）+ core/proto/scan/audio/wire（纯逻辑）
│  ├─ Core/Inc/             对应头文件
│  ├─ Drivers/              ST HAL + CMSIS
│  ├─ Middlewares/ USB_DEVICE/   USB CDC
│  ├─ Makefile              arm-none-eabi-gcc 构建
│  ├─ cubemx_source.ioc     CubeMX 工程
│  ├─ F407.code-workspace   VS Code + EIDE 工程
│  ├─ firmware/             免工具链直接烧的 hex/bin
│  └─ tools/                flash.cmd 烧录、pctest 电脑端单测（326 条断言）
│
├─ host/                    ③ 上位机层：PyQt5 客户端
│  ├─ host_min.py           主程序：视频/图片/文字 → 25×16 帧
│  ├─ wb_tool.py            白平衡 / 亮度调节工具（独立）
│  └─ requirements.txt
│
├─ docs/                    深度文档（跨三层）：01…09 + 符号索引 + 历史归档
├─ README.md · LICENSE · THIRD_PARTY.md
└─ .gitignore
```

**分层的硬规矩**：`core.c / proto.c / scan.c / audio.c / wire.c` **不许 include 任何 HAL 头文件**。
所以它们能在电脑上用 gcc 直接编译、直接跑单测——`mcu/tools/pctest` 就是这么来的。

## 快速开始

### 1. 固件

两条路，任选：

```bash
# A. 命令行（确认"纯源码能编过"）
cd mcu
make -j8 BUILD_DIR=build/Debug TARGET=F407
# 产物：mcu/build/Debug/F407.{elf,hex,bin,map}
```

```
# B. VS Code + EIDE
打开 F407.code-workspace，Ctrl+Shift+B
```

依赖：`arm-none-eabi-gcc`、`make`（Windows 下建议用 MSYS2 或 STM32 工具链自带的版本）。

### 2. 烧录

```bash
# 板子 CDC 在不在线、探针能不能找到，脚本会先自检
mcu/tools/flash.cmd
```

底层用的是 [probe-rs](https://probe.rs/)（ST-Link / J-Link / DAPLink 都支持）：

```bash
probe-rs download --chip STM32F407VE --protocol swd --speed 100 mcu/build/Debug/F407.elf
probe-rs reset   --chip STM32F407VE --protocol swd --speed 100
```

> ⚠️ **动手改硬件/烧录前必读**：MOT_PWM（PB6）板上是 4.7 kΩ **下拉**，而驱动板是**低电平 = 转**。
> 所以**固件没跑起来时上电，电机会满油门**。烧录失败、擦空后断电再上电，一定先把电调电源断开。
> 详见 [docs/09](docs/09_边界与已知问题.md)。

### 3. 上位机

```bash
pip install -r host/requirements.txt
python host/host_min.py     # 主程序：推视频 / 图片 / 文字
python host/wb_tool.py      # 可选：白平衡与亮度调节
```

连上板子后它会读状态行里的 `w=<列数>` 自动适配帧长，不用手动设分辨率。

---

## 上位机能做什么

| 功能 | 说明 |
|---|---|
| **视频** | ffmpeg 解码 → 25×16，按**实测转速**节流推帧；支持循环、进度条跳转 |
| **图片** | PNG/JPG/BMP/WebP…（Windows 中文路径也没问题） |
| **文字** | 中英文，水平滚动 / 垂直滚动 / 静止，三档字号 |
| **声音** | **不走串口**，由电脑声卡播放，与内容时钟同步（偏差 >250 ms 才纠正） |
| **命令面板** | 直接发固件命令（ASCII、≤63 B），带历史记录 |
| **状态看护** | 1 Hz 解析状态行；鼓没转、画面被 `p<n>` 按住时会明确提示（而不是让你盯着一屏数字猜） |
| **诊断日志** | 落 `host_diag.log`，板子回落的每一秒都有增量可查 |

`host/wb_tool.py` 是独立的白平衡工具：拖滑条即时生效，并显示白场三路的**实际占空比**
（这样能一眼看出哪一路已经顶满、亮度天花板卡在哪）。

---

## 串口命令（节选）

一行一条，回车结束。完整表见 [docs/06](docs/06_命令参考.md)。

| 命令 | 作用 |
|---|---|
| `?` | 帮助 + 当前状态 |
| `m<rpm>` | 目标转速（1200 rpm ≈ 20 fps） |
| `S` | 电机硬停 |
| `c` | 交回上位机（收到帧就显示） |
| `p<n>` / `p` | 显示本地图案 0…6 / 下一张（会抢走画面，需要 `c` 交回） |
| `n` | 自由运行：不看索引，用 TIM1 回绕当帧边界（红外没修好时先验灯） |
| `L<n>` / `L<r>,<g>,<b>` / `L` | 三路强制点亮 / 单通道 / 交回 |
| `W<r>,<g>,<b>` | 白平衡（‰，逗号分隔） |
| `g<n>` | 亮度增益 %（默认 100，上限 400） |
| `f<n>` | 相位补偿（像素槽，默认 1） |
| `e` | 打一批计数器 |

板子每秒还吐一行 `[S1] ...` 状态机可读的键值对（`rpm/lock/rok/fok/drop/bad/…`），
上位机就是靠它做看护的。

---

## 白平衡标定

白场的亮度是**三路里最弱那一路决定的**。当前实机标定（三路限流电阻都是 100 Ω）：

```
默认 W1000,925,700   g100
白场占空比  R 100% │ G 87% │ B 67%      线性光通量 254%
```

红已经顶到 100%，**再想更亮就要动红的限流电阻**（22–24 Ω 是甜点，理论推算见
[docs/09](docs/09_边界与已知问题.md) A1c）。改完用 `host/wb_tool.py` 重标即可。

---

## 文档

| 文档 | 内容 |
|---|---|
| [hardware/](hardware/README.md) | 硬件层：嘉立创工程、引脚表、LED 驱动拓扑 |
| [mcu/](mcu/README.md) | 单片机层：目录、构建、烧录、单测、关键常量 |
| [host/](host/README.md) | 上位机层：安装、功能、白平衡工具用法 |
| [01 系统架构](docs/01_系统架构.md) | 分层、数据流、三个时钟域 |
| [02 索引同步与像素引擎](docs/02_索引同步与像素引擎.md) | 索引判据、相位重置、256 级亮度表 |
| [03 电机闭环](docs/03_电机闭环.md) | ARM/SEEK/SLOPE/TRACK 状态机、PI 与限幅 |
| [04 图像与亮度](docs/04_图像与亮度.md) | 位平面、白平衡、增益、极性 |
| [05 通信协议](docs/05_通信协议.md) | 帧格式、CRC、分流与恢复 |
| [06 命令参考](docs/06_命令参考.md) | 全部命令与状态字段 |
| [07 音频通路](docs/07_音频通路.md) | 历史实现（**板上已不出声**） |
| [08 硬件资源与引脚](docs/08_硬件资源与引脚.md) | 引脚表、驱动拓扑、定时器分配 |
| [09 边界与已知问题](docs/09_边界与已知问题.md) | 设计边界、真实缺陷、**两次白平衡标定记录**、光学极限实测 |

---

## 已知边界

- **横向分辨率 25 列是物理上限**（模糊光斑 ≈0.9°，实测见 docs/09 A1b）；
- 帧率只在 **12.5–50 fps** 内几何成立，超出会被 `core_t_us_to_arr()` 夹住；
- **板上不出声**：音频通路自 v11 起停用（`A`/`P`/`F` 保留为空操作），声音改由电脑播放。
  原因是一首 16 kHz/8 bit 音频要 16 kB/s，和图帧抢同一条 921600 的线；
- 白场亮度受**最弱通道**限制，R 已 100% 占空比，见上文。

---

## 许可

本项目自己写的代码用 **MIT**，见 [LICENSE](LICENSE)。
随仓库分发的 ST HAL / CMSIS / USB Device 库分别遵循原厂许可，见 [THIRD_PARTY.md](THIRD_PARTY.md)。

> 注意：上位机依赖 PyQt5（GPL-3.0 / 商业双许可）。用于闭源商业产品前请先确认合规，
> 或换成 PySide2/6。

---

## 致谢

- 立创杯（JLC-CUP）机械扫描显示赛题提供的硬件平台与鼓体；
- ST 的 HAL/CMSIS、`probe-rs`、以及 ffmpeg 等开源项目。
