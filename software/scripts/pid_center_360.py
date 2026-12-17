"""360° 连续旋转舵机的实验性中心控制。

思路：
  相机测球位置 p -> 卡尔曼估计 [p, v, a] -> 全状态反馈
  u = -(k_p*e + k_v*v + k_a*a)  -> 作为 360° 舵机的速度指令
  通过现有的 A,<x>,<y> 协议发送：90° + u 是速度偏移，90° 附近停止。

默认 dry-run（servo.enabled=false）；确认方向/限位后再开启。
按 q 退出；按 s 保存 out/pid_center_360.png。
"""
from pathlib import Path
import time

import cv2
import numpy as np
import yaml

from camera_test import apply_camera
from ball_check import best_contour

ROOT = Path(__file__).resolve().parents[1]
CAM_CFG = ROOT / "config" / "camera.yaml"
PLATE_CFG = ROOT / "config" / "plate.yaml"
CTRL_CFG = ROOT / "config" / "pid360.yaml"
SERVO_CFG = ROOT / "config" / "servo.yaml"
HOMO = ROOT / "out" / "homography.npz"
INTRIN = ROOT / "out" / "intrinsic.npz"
BG_PATH = ROOT / "out" / "background.png"


def load_yaml(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


class KF3:
    """[p, v, a] 常加速度模型，观测只有 p。"""

    def __init__(self, dt: float, qp: float, qv: float, qa: float, r: float) -> None:
        self.dt = dt
        self.A = np.array([
            [1.0, dt, 0.5 * dt * dt],
            [0.0, 1.0, dt],
            [0.0, 0.0, 1.0],
        ])
        self.Q = np.diag([qp, qv, qa])
        self.R = np.array([[r]])
        self.H = np.array([[1.0, 0.0, 0.0]])
        self.x = np.zeros((3, 1))
        self.P = np.eye(3) * 100.0

    def reset(self) -> None:
        self.x = np.zeros((3, 1))
        self.P = np.eye(3) * 100.0

    def predict(self) -> None:
        self.x = self.A @ self.x
        self.P = self.A @ self.P @ self.A.T + self.Q

    def update(self, z: float) -> None:
        y = np.array([[z]]) - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(3) - K @ self.H) @ self.P

    @property
    def p(self) -> float:
        return float(self.x[0, 0])

    @property
    def v(self) -> float:
        return float(self.x[1, 0])

    @property
    def a(self) -> float:
        return float(self.x[2, 0])


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def main() -> None:
    cam_cfg = load_yaml(CAM_CFG)
    cam = cam_cfg.get("camera", {})
    ball_cfg = cam_cfg.get("ball", {})
    plate = load_yaml(PLATE_CFG).get("plate", {})
    ctrl = load_yaml(CTRL_CFG).get("pid360", {})
    target = load_yaml(CTRL_CFG).get("target", {})
    servo = load_yaml(SERVO_CFG).get("servo", {})

    plate_w = float(plate.get("width_mm", 300.0))
    plate_h = float(plate.get("height_mm", 300.0))
    target_x = float(target.get("x_mm", 0.0))
    target_y = float(target.get("y_mm", 0.0))

    if not HOMO.exists():
        raise SystemExit("没有 out/homography.npz，请先运行 homography.py")
    if not BG_PATH.exists():
        raise SystemExit("没有 out/background.png，请先运行 ball_check.py 按 b 保存空板背景")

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
    min_area = int(ball_cfg.get("min_area_px", 80))
    max_area = int(ball_cfg.get("max_area_px", 2000))
    min_circ = float(ball_cfg.get("min_circularity", 0.6))
    bg_thresh = float(ball_cfg.get("bg_diff_threshold", 10))
    search_radius = float(ball_cfg.get("search_radius_px", 200.0))

    dt = float(ctrl.get("dt_s", 0.033333))
    kf_x = KF3(dt, float(ctrl.get("q_p", 0.01)), float(ctrl.get("q_v", 1.0)),
               float(ctrl.get("q_a", 100.0)), float(ctrl.get("r_p", 1.0)))
    kf_y = KF3(dt, float(ctrl.get("q_p", 0.01)), float(ctrl.get("q_v", 1.0)),
               float(ctrl.get("q_a", 100.0)), float(ctrl.get("r_p", 1.0)))
    k_p = float(ctrl.get("k_p", 0.002))
    k_v = float(ctrl.get("k_v", 0.006))
    k_a = float(ctrl.get("k_a", 0.006))
    max_offset = float(ctrl.get("max_offset_deg", 4.0))
    u_alpha = float(ctrl.get("u_alpha", 1.0))
    max_u_rate = float(ctrl.get("max_u_rate_deg_per_s", 1e9))
    max_ball = float(ctrl.get("max_ball_mm", 140.0))
    lost_max = int(ctrl.get("lost_frames", 10))
    sign_x = float(ctrl.get("sign_x", 1))
    sign_y = float(ctrl.get("sign_y", 1))
    gain_x = float(ctrl.get("gain_x", 1.0))
    gain_y = float(ctrl.get("gain_y", 1.0))
    k_i = float(ctrl.get("k_i_deg_per_mm_s", 0.0))
    i_limit = float(ctrl.get("i_limit_deg", 0.2))
    i_deadband = float(ctrl.get("i_deadband_mm", 3.0))

    # 固件 A 指令中心是 90°，范围 X 60-110，Y 70-130
    center_x = float(servo.get("center_x_deg", 90.0))
    center_y = float(servo.get("center_y_deg", 90.0))
    min_x = float(servo.get("min_x_deg", 60.0))
    max_x = float(servo.get("max_x_deg", 110.0))
    min_y = float(servo.get("min_y_deg", 70.0))
    max_y = float(servo.get("max_y_deg", 130.0))

    servo_enabled = bool(servo.get("enabled", False))
    ser = None
    if servo_enabled:
        import serial
        port = str(servo.get("port", "COM16"))
        baud = int(servo.get("baud", 115200))
        try:
            ser = serial.Serial(port, baud, timeout=0.01)
            time.sleep(2.0)
            ser.reset_input_buffer()
            ser.write(f"A,{center_x:.2f},{center_y:.2f}\n".encode())
            ser.flush()
            print(f"串口已打开: {port} @ {baud}，已发送中位")
        except Exception as exc:  # noqa: BLE001
            raise SystemExit(f"打开串口失败 {port}: {exc}")
    else:
        print("DRY-RUN：servo.enabled=false，不向舵机发命令")

    backend = getattr(cv2, cam.get("backend", "CAP_DSHOW"), cv2.CAP_DSHOW)
    cap = cv2.VideoCapture(int(cam.get("device", 0)), backend)
    if not cap.isOpened():
        raise SystemExit("打不开相机")
    apply_camera(cap, cam)

    plate_corners = np.array([
        [-plate_w / 2, -plate_h / 2], [plate_w / 2, -plate_h / 2],
        [plate_w / 2, plate_h / 2], [-plate_w / 2, plate_h / 2],
    ], dtype=np.float64).reshape(1, -1, 2)
    plate_px = cv2.perspectiveTransform(plate_corners, H)[0].astype(np.int32)
    center_px = cv2.perspectiveTransform(
        np.array([[[0.0, 0.0]]], dtype=np.float64), H
    )[0, 0]

    bg = cv2.imread(str(BG_PATH), cv2.IMREAD_GRAYSCALE)
    if bg is None:
        raise SystemExit(f"背景图读取失败: {BG_PATH}")

    def detect(gray: np.ndarray, ref: tuple[float, float]):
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

    last_pos = None
    last_ux = 0.0
    last_uy = 0.0
    int_x = 0.0
    int_y = 0.0
    lost = 0
    frame_no = 0
    print("按 q 退出；按 s 保存 out/pid_center_360.png。")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame_no += 1
        vis = cv2.undistort(frame, K, dist) if (use_undistort and K is not None and dist is not None) else frame
        gray = cv2.cvtColor(vis, cv2.COLOR_BGR2GRAY)
        ref = last_pos if last_pos is not None else (float(center_px[0]), float(center_px[1]))
        found = detect(gray, ref)

        ux = uy = 0.0
        if found is not None:
            cx, cy, r, method = found
            last_pos = (cx, cy)
            lost = 0
            p_h = H_inv @ np.array([cx, cy, 1.0])
            x_mm = p_h[0] / p_h[2]
            y_mm = p_h[1] / p_h[2]

            kf_x.predict()
            kf_y.predict()
            kf_x.update(x_mm)
            kf_y.update(y_mm)

            # 全状态反馈：u 是 A 指令偏移（度），给 360 舵机作为速度
            if abs(kf_x.p) > max_ball or abs(kf_y.p) > max_ball:
                kf_x.reset()
                kf_y.reset()
                int_x = 0.0
                int_y = 0.0
                ux = uy = 0.0
            else:
                ex = kf_x.p - target_x
                ey = kf_y.p - target_y
                if abs(ex) > i_deadband:
                    int_x = clamp(int_x + k_i * ex * dt, -i_limit, i_limit)
                else:
                    int_x *= 0.98
                if abs(ey) > i_deadband:
                    int_y = clamp(int_y + k_i * ey * dt, -i_limit, i_limit)
                else:
                    int_y *= 0.98
                ux = gain_x * -(k_p * ex + k_v * kf_x.v + k_a * kf_x.a) - int_x
                uy = gain_y * -(k_p * ey + k_v * kf_y.v + k_a * kf_y.a) - int_y
                ux = clamp(ux, -max_offset, max_offset)
                uy = clamp(uy, -max_offset, max_offset)

                # 低通 + 每秒最大变化量，避免瞬间给出大速度
                ux = last_ux + u_alpha * (ux - last_ux)
                uy = last_uy + u_alpha * (uy - last_uy)
                max_step = max_u_rate * dt
                ux = last_ux + clamp(ux - last_ux, -max_step, max_step)
                uy = last_uy + clamp(uy - last_uy, -max_step, max_step)
                last_ux = ux
                last_uy = uy

            if ser is not None:
                ax = clamp(center_x + sign_x * ux, min_x, max_x)
                ay = clamp(center_y + sign_y * uy, min_y, max_y)
                ser.write(f"A,{ax:.2f},{ay:.2f}\n".encode())

            cv2.circle(vis, (int(round(cx)), int(round(cy))), int(round(r)), (0, 255, 0), 2)
            cv2.putText(vis, f"ball {method}: ({x_mm:.1f}, {y_mm:.1f}) mm",
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
            cv2.putText(vis, f"v=({kf_x.v:.0f},{kf_y.v:.0f}) a=({kf_x.a:.0f},{kf_y.a:.0f}) u=({ux:.2f},{uy:.2f})",
                        (10, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
            if frame_no % 30 == 0:
                print(f"ball=({x_mm:.1f},{y_mm:.1f})mm v=({kf_x.v:.0f},{kf_y.v:.0f}) "
                      f"a=({kf_x.a:.0f},{kf_y.a:.0f}) u=({ux:.2f},{uy:.2f}) "
                      f"{'SERIAL' if ser else 'DRY-RUN'}")
        else:
            lost += 1
            if lost > lost_max:
                kf_x.reset()
                kf_y.reset()
                int_x = 0.0
                int_y = 0.0
                last_ux = 0.0
                last_uy = 0.0
                if ser is not None:
                    ser.write(f"A,{center_x:.2f},{center_y:.2f}\n".encode())
                cv2.putText(vis, "ball lost -> neutral/stop", (10, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        cv2.drawMarker(vis, (int(round(center_px[0])), int(round(center_px[1]))),
                       (255, 0, 0), cv2.MARKER_CROSS, 24, 2)
        cv2.putText(vis, "plate center (0,0)",
                    (int(center_px[0]) + 8, int(center_px[1]) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)
        cv2.putText(vis, "q=quit s=save", (10, vis.shape[0] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
        cv2.imshow("pid_center_360", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            out = ROOT / "out" / "pid_center_360.png"
            out.parent.mkdir(exist_ok=True)
            cv2.imwrite(str(out), vis)
            print("已保存:", out)
        elif key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()
    if ser is not None:
        try:
            ser.write(f"A,{center_x:.2f},{center_y:.2f}\n".encode())
            ser.flush()
            time.sleep(0.2)
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
