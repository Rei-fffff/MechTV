# 第三方组件与许可

本仓库根目录的 `LICENSE`（MIT）**只覆盖本项目自己写的代码**，即：

- `cubemx_source/Core/Src/` 与 `Core/Inc/` 里除 CubeMX 生成文件之外的部分
  （`app.c`、`core.c`、`proto.c`、`scan.c`、`audio.c`、`wire.c` 及其头文件）
- `cubemx_source/Core/Src/` 里对 CubeMX 生成文件做的手工补丁
  （`main.c` 的上电驻车、`stm32f4xx_it.c` 的 TIM1 快速通道）
- `host_min.py`、`wb_tool.py`
- `tools/` 下的单测与脚本
- `docs/` 下的全部文档

下列组件**不属于** MIT 覆盖范围，各自使用原厂许可，仓库内保留了原始 `LICENSE.txt`：

| 组件 | 位置 | 许可 |
|---|---|---|
| STM32F4 HAL Driver | `cubemx_source/Drivers/STM32F4xx_HAL_Driver/` | ST 许可（BSD-3-Clause 风格），见该目录 `LICENSE.txt` |
| CMSIS | `cubemx_source/Drivers/CMSIS/` | Apache-2.0，见 `Drivers/CMSIS/LICENSE.txt` |
| STM32 USB Device Library | `cubemx_source/Middlewares/ST/STM32_USB_Device_Library/` | ST 许可，见该目录 `LICENSE.txt` |
| CubeMX 生成的初始化代码 | `Core/Src/{main,tim,gpio,usart,dac,dma,i2c,spi}.c` 等 | ST 生成的代码，随 HAL 一并分发 |

## 上位机的第三方 Python 包

`host_min.py` / `wb_tool.py` 依赖的 PyQt5、pyserial、numpy、opencv-python、Pillow、
imageio-ffmpeg、just_playback 均通过 `requirements.txt` 安装，**不随本仓库分发**，
各自遵循其自身许可。其中：

- **PyQt5** 为 GPL-3.0 / 商业双许可。如果你要把本项目用于闭源商业产品，
  需要换成 PySide2/PySide6（LGPL）或购买 Qt 商业授权。
- **imageio-ffmpeg** 会在安装时下载 ffmpeg 可执行文件，ffmpeg 为 LGPL/GPL，
  具体取决于其编译选项。

如果你打算把本项目用于商业用途，请先确认上述两点的合规性。
