# 预编译固件

不想装工具链的话，直接把这里的镜像烧进去。

| 文件 | 说明 |
|---|---|
| `MechTV-P2H-v13.hex` | Intel HEX，带地址，适合 ST-Link / CubeProgrammer / J-Flash |
| `MechTV-P2H-v13.bin` | 裸二进制，**必须显式指定烧到 `0x08000000`** |

**版本**：`P2H-v13`（2026-12-05）
**配置**：25 列 × 16 行、RGB444、白平衡 `1000/925/700`、增益 `100`、帧长 608 B

## 烧录

```bash
# probe-rs（推荐，tools/flash.cmd 用的就是它）
probe-rs download --chip STM32F407VE --protocol swd --speed 100 firmware/MechTV-P2H-v13.hex
probe-rs reset   --chip STM32F407VE --protocol swd --speed 100
```

```bash
# 或 STM32CubeProgrammer
STM32_Programmer_CLI -c port=SWD -w firmware/MechTV-P2H-v13.bin 0x08000000 -v -rst
```

## 烧完怎么确认是这版

板子复位后会打一行 banner，里面有 `ver P2H-v13`；连上位机后状态行里应该是：

```
w=25  per=21000  gain=100
```

`W` 命令会回显白平衡，应当是 `wb=1000/925/700`。

## ⚠️ 烧录前务必断电调

MOT_PWM（PB6）板上是 4.7 kΩ 下拉，驱动板**低电平 = 转**。
**固件没跑起来时上电，电机会满油门。** 烧录失败/擦空后，先断电调再上电、重新烧。
细节见 [../../docs/09_边界与已知问题.md](../../docs/09_边界与已知问题.md)。
