# ESP32-S3 舵机固件

## 接线

| 信号 | ESP32-S3 | 说明 |
|---|---|---|
| 舵机 X 信号 | GPIO16 | 50 Hz PWM |
| 舵机 Y 信号 | GPIO17 | 50 Hz PWM |
| 舵机电源 | 独立 5 V / 5 A 以上 | 不要从 ESP32 的 5V 引脚取电 |
| 共地 | GND | 舵机电源 GND 与 ESP32 GND 相连 |

舵机电源端建议并联 1000 µF 电解电容 + 0.1 µF 陶瓷电容。
默认角度范围：X 60–110°，Y 70–130°；180° 舵机水平中位：X 90°、Y 90°。如果实际范围不同，改 `src/main.cpp` 顶部常量。

## 编译/烧录

PlatformIO 打开 `ball\firmware`：

```powershell
cd C:\Users\王宝锋\Desktop\ball\firmware
pio run -t upload
pio device monitor
```

串口监视器波特率 115200。上电后应看到：

```
READY
```

> 如果使用 ESP32-S3 的 USB OTG 口而不是 UART 口，可能需要在 `platformio.ini` 加：
> `build_flags = -DARDUINO_USB_CDC_ON_BOOT=1`
> 先试默认配置；串口能打印 READY 即可。

## 串口协议

- `A,<x角度>,<y角度>\n`：设置两个舵机角度，例如 `A,90.00,90.00\n`
- `C\n` 或 `CENTER\n`：回中心
- `S\n`：查询当前角度，返回 `STATE,x,y`
- 超过 1000 ms 没收到 `A` 命令，自动回中心并打印 `TIMEOUT,CENTER`

## 安全测试建议

1. 先不接舵机（或不装舵盘），烧录后看串口是否 `READY`；
2. 接上舵机，确认收到 `A,90,90` 时舵机在中间；
3. 小步移动，例如 `A,91,90`，确认方向；
4. 确认正常后，再运行电脑端 `scripts\pid_center.py`。
