# ball —— 纯视觉板球中心定点（PID）

当前阶段目标：**让小球稳定在板子中心（0, 0）不动**。  
路线：USB 相机 → 标定 → 球检测 → 双轴 PID → 舵机。

> 当前已换回 **180° 位置舵机**：使用 `scripts\pid_center.py`，X=GPIO16、Y=GPIO17，水平中位 90°/90°。  
> `scripts\pid_center_360.py` 是此前的 360° 连续旋转舵机实验控制器，当前不要使用。  
> `config\servo.yaml` 当前 `enabled: true`；测试时请先托住球/板，手放在电源旁。

---

## 1. 在 VS Code 里打开

1. 打开 VS Code；
2. `File → Open Folder`，选择 `C:\Users\王宝锋\Desktop\ball`；
3. 按 `Ctrl+Shift+P`，输入 `Python: Select Interpreter`，选：
   ```
   .venv\Scripts\python.exe
   ```
4. 按 `` Ctrl+` `` 打开终端，确认前面有 `(.venv)`。

`.vscode/settings.json` 已经把这个解释器设为默认，通常会自动选中。

---

## 2. 先检查环境

```powershell
python scripts\check_env.py
```

应看到 `cv2`、`numpy`、`serial`、`yaml`、`matplotlib` 都有版本号。

如果提示缺包：

```powershell
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

---

## 3. 目录结构

```
C:\Users\王宝锋\Desktop\ball\
├── .vscode\                 VS Code 配置（解释器、任务、调试）
├── .venv\                   Python 虚拟环境（不要手动改）
├── config\                  所有可调参数
│   ├── camera.yaml          相机/曝光/白平衡/球阈值
│   ├── plate.yaml           板尺寸、棋盘格参数、单应偏移
│   ├── pid.yaml             PID 初始参数（占位，未调）
│   └── servo.yaml           舵机/串口（默认关闭）
├── scripts\
│   ├── check_env.py         环境检查
│   ├── camera_test.py       相机预览（按 q 退出，s 截图）
│   ├── capture_chessboard.py 拍棋盘格（按 s 保存）
│   ├── calibrate_intrinsic.py 算内参 K/dist
│   ├── homography.py        棋盘格单应标定 H
│   ├── ball_check.py        银色球检测 + 像素→毫米预览
│   ├── pid.py               PID 类（双轴共用）
│   └── pid_center.py        中心定点 PID（默认 dry-run）
├── firmware\                ESP32-S3 PlatformIO 工程
│   ├── src\main.cpp         串口协议 + 两路舵机 PWM
│   ├── platformio.ini
│   └── README.md
├── data\
│   ├── calib\               棋盘格照片
│   ├── homography\          单应标定相关图片
│   └── logs\                运行日志
├── out\                     标定结果（intrinsic.npz、homography.npz、截图）
├── docs\
├── requirements.txt
└── README.md
```

---

## 4. 相机说明（已实测）

当前接入的 USB 相机：

| 项 | 值 |
|---|---|
| 名称 | WebCamera (32e6:9221) |
| 最高分辨率 | 1920×1080 |
| 最高帧率 | **30 fps** |
| 默认曝光 | 约 31 ms（会糊，需要改） |
| 驱动 | Windows 自带 `usbvideo` |

`config/camera.yaml` 里已设：

- 640×480 @ 30 fps；
- YUYV；
- 手动曝光 `-8`（DirectShow 下约 3.9 ms）；
- 增益 0；
- 白平衡手动 5000 K。

`config/camera.yaml` 当前是 `device: 1`（DirectShow 顺序：0 = 内置 ASUS，1 = 外接 WebCamera）。如果还是选错，把 0 和 1 互换再试。

---

## 5. 现在按顺序做什么

### 第 1 步：确认相机画面

```powershell
python scripts\camera_test.py
```

- 按 `q` 退出；
- 按 `s` 保存一张 `out\snapshot.png`；
- 看画面是否 640×480、球边缘是否清楚、有没有拖影。

### 第 2 步：拍棋盘格

准备 9×6 内角点、20 mm 方格的棋盘格，放在板面位置，拍 15–20 张不同位置/倾斜：

```powershell
python scripts\capture_chessboard.py
```

按 `s` 保存，按 `q` 退出；照片在 `data\calib\`。  
拍完把实际方格边长填到 `config/plate.yaml` 的 `square_mm`。

### 第 3 步：算内参

```powershell
python scripts\calibrate_intrinsic.py
```

要求：照片 ≥ 10 张（建议 15–20），RMS 重投影误差 < 0.5–1 px。  
结果：`out\intrinsic.npz` 和 `out\undistorted_sample.png`。

### 第 4 步：普通棋盘格单应

把**同一块 8×6 棋盘格**平放在板面上，棋盘中心对准板中心（如果没对准，把偏移量填到 `config\plate.yaml` 的 `homography.board_offset_mm`）：

```powershell
python scripts\homography.py
```

让棋盘完整出现在画面里，按 `s` 保存 `out\homography.npz`，按 `q` 退出。  
如果之前已经算过内参 `out\intrinsic.npz`，脚本会自动先去畸变再算单应。

### 第 5 步：之后（还没写）

1. 球检测（白球阈值 + 轮廓 + 质心）；
2. 像素→毫米（用 `homography.npz`）；
3. 单轴 PID（先只控 X）；
4. 双轴 PID，中心定点稳定；
5. 把 PID 逻辑搬到 ESP32 脱机。

---

## 6. 注意

- 当前已启用 180° 舵机控制（`servo.enabled: true`），首次测试请手放在电源旁；
- PID 参数在 `config/pid.yaml` 里仍是初始值，轻抛接球和定点需要在实物上微调；
- 相机位置稍微变，内参 K/dist 不用重标，重新跑一次 `homography.py` 拍棋盘格即可；
- 相机分辨率/对焦改变，内参要重标；
- 换灯光后要重新调曝光/白平衡/增益，不用重标内参；
- 当前 `.venv` 是用 DSH 自带的 Python 3.12.14 建的；如果你以后自己装了 Python 3.11，可以删掉 `.venv` 重建。

---

## 7. 常用命令

```powershell
python scripts\check_env.py
python scripts\camera_test.py
python scripts\capture_chessboard.py
python scripts\calibrate_intrinsic.py
python scripts\homography.py
```

也可以按 `Ctrl+Shift+P` → `Tasks: Run Task`，选择“环境检查”“相机测试”等。
