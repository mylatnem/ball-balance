"""中心定点 PID：PC 视觉 -> 两轴 PID -> 舵机。

默认是 dry-run：只计算和显示 PID 输出，不向舵机发命令。
要真正控制舵机，先在 config/servo.yaml 里把 enabled 改成 true、填对 COM 口，
并确认 firmware 已烧录、舵机方向和范围正确。

运行：
    python scripts/pid_center.py
按 q 退出；按 s 保存 out/pid_center.png。
"""
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

from camera_test import apply_camera
from ball_check import best_contour
from pid import PID

ROOT = Path(__file__).resolve().parents[1]
CAM_CFG = ROOT / "config" / "camera.yaml"
PLATE_CFG = ROOT / "config" / "plate.yaml"
PID_CFG = ROOT / "config" / "pid.yaml"
SERVO_CFG = ROOT / "config" / "servo.yaml"
HOMO = ROOT / "out" / "homography.npz"
INTRIN = ROOT / "out" / "intrinsic.npz"
BG_PATH = ROOT / "out" / "background.png"


def load_yaml(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def main() -> None:
    cam_cfg = load_yaml(CAM_CFG)
    cam = cam_cfg.get("camera", {})
    ball_cfg = cam_cfg.get("ball", {})

    plate_cfg = load_yaml(PLATE_CFG)
    plate = plate_cfg.get("plate", {})
    plate_w = float(plate.get("width_mm", 300.0))
    plate_h = float(plate.get("height_mm", 300.0))

    pid_cfg = load_yaml(PID_CFG)
    p = pid_cfg.get("pid", {})
    target = pid_cfg.get("target", {})
    target_x = float(target.get("x_mm", 0.0))
    target_y = float(target.get("y_mm", 0.0))

    servo_cfg = load_yaml(SERVO_CFG).get("servo", {})
    servo_enabled = bool(servo_cfg.get("enabled", False))

    if not HOMO.exists():
        raise SystemExit("没有 out/homography.npz，请先运行 homography.py")

    hd = np.load(HOMO)
    H = hd["H"]
    H_inv = hd["H_inv"]
    use_undistort = bool(hd["use_undistort"]) if "use_undistort" in hd else False

    K = dist = None
    if INTRIN.exists():
        idata = np.load(INTRIN)
        if "K" in idata and "dist" in idata:
            K, dist = idata["K"], idata["dist"]

    scale = float(np.sqrt(abs(np.linalg.det(H[:2, :2]))))
    expected_r = scale * float(ball_cfg.get("radius_mm", 9.0))
    min_r = max(4.0, expected_r * float(ball_cfg.get("radius_min_factor", 0.55)))
    max_r = max(min_r + 2.0, expected_r * float(ball_cfg.get("radius_max_factor", 1.6)) + 1.0)

    threshold = tuple(int(v) for v in ball_cfg.get("threshold", [60, 255]))
    min_area = int(ball_cfg.get("min_area_px", 80))
    max_area = int(ball_cfg.get("max_area_px", 2000))
    min_circ = float(ball_cfg.get("min_circularity", 0.6))
    bg_thresh = float(ball_cfg.get("bg_diff_threshold", 10))
    search_radius = float(ball_cfg.get("search_radius_px", 200.0))

    dt = float(p.get("dt_s", 0.033333))
    pid_x = PID(
        p.get("kp", 0.05), p.get("ki", 0.0), p.get("kd", 0.01), dt,
        p.get("out_max_deg", 6.0), p.get("rate_max_deg_s", 150.0),
        p.get("i_max", 20.0), p.get("filter_alpha", 0.3),
    )
    pid_y = PID(
        p.get("kp", 0.05), p.get("ki", 0.0), p.get("kd", 0.01), dt,
        p.get("out_max_deg", 6.0), p.get("rate_max_deg_s", 150.0),
        p.get("i_max", 20.0), p.get("filter_alpha", 0.3),
    )

    # 舵机映射：目前是占位线性映射，真实差动机构需要标定后替换
    center_x = float(servo_cfg.get("center_x_deg", 85.0))
    center_y = float(servo_cfg.get("center_y_deg", 100.0))
    min_x = float(servo_cfg.get("min_x_deg", 60.0))
    max_x = float(servo_cfg.get("max_x_deg", 110.0))
    min_y = float(servo_cfg.get("min_y_deg", 70.0))
    max_y = float(servo_cfg.get("max_y_deg", 130.0))
    gain_x = float(servo_cfg.get("board_to_servo_x", 1.0))
    gain_y = float(servo_cfg.get("board_to_servo_y", 1.0))
    sign_x = float(servo_cfg.get("sign_x", 1))
    sign_y = float(servo_cfg.get("sign_y", 1))

    def map_servo(theta_x: float, theta_y: float) -> tuple[float, float]:
        sx = center_x + sign_x * gain_x * theta_x
        sy = center_y + sign_y * gain_y * theta_y
        sx = min(max(sx, min_x), max_x)
        sy = min(max(sy, min_y), max_y)
        return sx, sy

    # 串口只在 enabled=true 时打开，默认 dry-run
    ser = None
    if servo_enabled:
        import serial
        port = str(servo_cfg.get("port", "COM3"))
        baud = int(servo_cfg.get("baud", 115200))
        try:
            ser = serial.Serial(port, baud, timeout=0.01)
            time.sleep(2.0)          # 等 ESP32 复位完成
            ser.reset_input_buffer()
            ser.write(b"C\n")        # 先回中
            ser.flush()
            print(f"串口已打开: {port} @ {baud}，已发送回中命令")
        except Exception as exc:  # noqa: BLE001
            raise SystemExit(f"打开串口失败 {port}: {exc}")
    else:
        print("DRY-RUN：servo.enabled=false，不会向舵机发命令")

    backend = getattr(cv2, cam.get("backend", "CAP_DSHOW"), cv2.CAP_DSHOW)
    cap = cv2.VideoCapture(int(cam.get("device", 0)), backend)
    if not cap.isOpened():
        raise SystemExit("打不开相机")
    apply_camera(cap, cam)

    plate_corners = np.array([
        [-plate_w / 2, -plate_h / 2],
        [plate_w / 2, -plate_h / 2],
        [plate_w / 2, plate_h / 2],
        [-plate_w / 2, plate_h / 2],
    ], dtype=np.float64).reshape(1, -1, 2)
    plate_px = cv2.perspectiveTransform(plate_corners, H)[0].astype(np.int32)
    center_px = cv2.perspectiveTransform(
        np.array([[[0.0, 0.0]]], dtype=np.float64), H
    )[0, 0]

    bg = cv2.imread(str(BG_PATH), cv2.IMREAD_GRAYSCALE) if BG_PATH.exists() else None
    if bg is None:
        print("警告：没有 out/background.png，PID 将始终认为丢球；请先运行 ball_check.py 按 b 保存空板背景")
    else:
        print("已加载背景:", BG_PATH)

    def detect(gray: np.ndarray, ref: tuple[float, float]):
        # PID 控制阶段只用背景差分，找不到就按“丢球”处理；
        # 不再退回阈值轮廓，避免把高光/噪点当成球导致 PID 乱输出。
        if bg is None or bg.shape != gray.shape:
            return None
        mask = np.zeros(gray.shape, np.uint8)
        cv2.fillPoly(mask, [plate_px], 255)
        diff = cv2.absdiff(gray, bg)
        diff = cv2.GaussianBlur(diff, (5, 5), 1.2)
        _, m = cv2.threshold(diff, bg_thresh, 255, cv2.THRESH_BINARY)
        m = cv2.bitwise_and(m, mask)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        c = best_contour(m, min_area, max_area, min_circ,
                         min_r, max_r, ref, expected_r, search_radius)
        if c is not None:
            return c[0], c[1], c[2], "background"
        return None

    last_pos: tuple[float, float] | None = None
    lost_count = 0
    lost_flag = False
    frame_no = 0

    print("按 q 退出；按 s 保存 out/pid_center.png。")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame_no += 1

        vis = frame
        if use_undistort and K is not None and dist is not None:
            vis = cv2.undistort(frame, K, dist)
        gray = cv2.cvtColor(vis, cv2.COLOR_BGR2GRAY)

        ref = last_pos if last_pos is not None else (float(center_px[0]), float(center_px[1]))
        found = detect(gray, ref)

        if found is not None:
            cx, cy, r, method = found
            last_pos = (cx, cy)
            lost_count = 0
            if lost_flag:
                pid_x.reset()
                pid_y.reset()
                lost_flag = False

            p_h = H_inv @ np.array([cx, cy, 1.0])
            x_mm = p_h[0] / p_h[2]
            y_mm = p_h[1] / p_h[2]

            theta_x = pid_x.step(target_x, x_mm)
            theta_y = pid_y.step(target_y, y_mm)
            sx, sy = map_servo(theta_x, theta_y)

            if ser is not None:
                ser.write(f"A,{sx:.2f},{sy:.2f}\n".encode("ascii"))

            cv2.circle(vis, (int(round(cx)), int(round(cy))),
                       int(round(r)), (0, 255, 0), 2)
            cv2.circle(vis, (int(round(cx)), int(round(cy))),
                       3, (0, 0, 255), -1)
            cv2.putText(vis, f"ball {method}: ({x_mm:.1f}, {y_mm:.1f}) mm",
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (0, 255, 0), 2)
            cv2.putText(vis, f"theta=({theta_x:.2f},{theta_y:.2f}) deg  servo=({sx:.1f},{sy:.1f})",
                        (10, 54), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 255, 0), 1)
            if frame_no % 30 == 0:
                print(f"{method} ball=({x_mm:.1f},{y_mm:.1f})mm "
                      f"theta=({theta_x:.2f},{theta_y:.2f})deg "
                      f"servo=({sx:.1f},{sy:.1f}) {'SERIAL' if ser else 'DRY-RUN'}")
        else:
            lost_count += 1
            if lost_count > 10:
                if not lost_flag:
                    pid_x.reset()
                    pid_y.reset()
                    lost_flag = True
                    if ser is not None:
                        ser.write(b"C\n")
                cv2.putText(vis, "BALL LOST -> center", (10, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            else:
                cv2.putText(vis, "ball lost (holding)", (10, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        cv2.drawMarker(vis, (int(round(center_px[0])), int(round(center_px[1]))),
                       (255, 0, 0), cv2.MARKER_CROSS, 24, 2)
        cv2.putText(vis, "plate center (0,0)",
                    (int(center_px[0]) + 8, int(center_px[1]) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
        cv2.putText(vis, "q=quit  s=save", (10, vis.shape[0] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
        cv2.imshow("pid_center", vis)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            out = ROOT / "out" / "pid_center.png"
            out.parent.mkdir(exist_ok=True)
            cv2.imwrite(str(out), vis)
            print("已保存:", out)
        elif key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    if ser is not None:
        try:
            ser.write(b"C\n")
            ser.flush()
            time.sleep(0.2)
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
