# Ball-on-Plate Balance

纯视觉板球平衡系统：USB 相机识别小球位置，PC 运行双轴 PID，通过 ESP32-S3 驱动两颗 180° 位置舵机，让小球稳定在板面中心，并能接住轻抛入板的小球。

## 目录结构

```
ball-balance/
├── software/                  Python 视觉、PID、标定脚本与 ESP32 固件
│   ├── config/                相机、板面、PID、舵机配置
│   ├── scripts/               相机测试、标定、球检测、中心 PID
│   ├── firmware/              ESP32-S3 PlatformIO 工程
│   ├── data/                  棋盘格拍摄数据
│   ├── out/                   标定结果与运行截图
│   └── README.md              软件详细说明
├── hardware/
│   ├── 3d/                    3D 打印/结构零件（3MF、SLDPRT）
│   ├── assembly/              SolidWorks 装配体与硬件零件
│   └── README.md              硬件说明
└── references/
    └── FlexBall-main/         参考项目
```

## 当前硬件

- 控制器：ESP32-S3 N16R8（16 MB Flash / 8 MB OPI PSRAM）
- 相机：USB WebCamera，640×480，30 fps
- 舵机：2 × 180° 位置舵机（DS30KG 系列）
- 板面：300 × 300 mm 黑色亚克力板
- 小球：Ø18 mm 银色反光不锈钢球，半径 9 mm
- 舵机电源：独立 5 V，建议 ≥5 A，**必须与 ESP32 共地**

### 引脚

| 信号 | ESP32-S3 |
|---|---|
| X 舵机信号 | GPIO16 |
| Y 舵机信号 | GPIO17 |
| 舵机电源 | 独立 5V |
| 共地 | ESP32 GND |

水平中位：X=90°、Y=90°（1500 µs）。固件使用 50 Hz LEDC PWM。

## 视觉与 PID

- 球检测：去畸变 → 背景差分 → 板面掩膜 → 轮廓/圆度/面积/半径筛选 → 单应变换 `H⁻¹` 到毫米坐标
- 控制：`scripts/pid_center.py`，每轴独立 PID
  ```
  e = target - measured
  theta = Kp·e + Ki·∫e + Kd·d(measured)/dt
  servo = center + sign * board_to_servo * theta
  ```
- 当前 PID 参数为初始值，轻抛接球和中心定点需要在实物上继续调参。
- `scripts/pid_center_360.py` 是此前 360° 连续旋转舵机的实验控制器，当前 180° 舵机不要使用它。

## 快速开始

详细步骤见 [software/README.md](software/README.md)。

```powershell
cd software
python -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe scripts\check_env.py
.venv\Scripts\python.exe scripts\pid_center.py
```

ESP32 固件用 PlatformIO 打开 `software/firmware`，编译并烧录。

> 首次上电请先确认两个舵机在 `A,90,90` 时停止且板子基本水平；手放在电源旁，确认方向后再让程序自动控制。

## 模型文件

- `hardware/3d/`：按零件拆分的 SolidWorks/3MF 模型
- `hardware/assembly/`：总装、万向节、底板、相机支撑、连杆等 SolidWorks 装配体

## 参考

`references/FlexBall-main/` 为板球平衡参考项目，保留其原始 LICENSE。
