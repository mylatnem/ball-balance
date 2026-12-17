"""预览银色反光不锈钢球的检测，并把像素换算成板面毫米坐标。

检测顺序：
1) Hough 圆检测（带位置门限，优先选离上一帧/板中心近的候选）
2) 如果有空板背景 out/background.png，用背景差分找球（对反光球更稳）
3) 阈值轮廓兜底

运行：
    python scripts/ball_check.py
按 b：把当前画面（板面清空、无球）保存为 out/background.png
按 s：保存带检测框的 out/ball_check.png
按 q：退出
"""
from pathlib import Path

import cv2
import numpy as np
import yaml

from camera_test import apply_camera

ROOT = Path(__file__).resolve().parents[1]
CAM_CFG = ROOT / "config" / "camera.yaml"
PLATE_CFG = ROOT / "config" / "plate.yaml"
HOMO = ROOT / "out" / "homography.npz"
INTRIN = ROOT / "out" / "intrinsic.npz"
BG_PATH = ROOT / "out" / "background.png"


def load_yaml(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def best_contour(mask: np.ndarray, min_area: int, max_area: int,
                 min_circ: float, min_r: float, max_r: float,
                 ref: tuple[float, float], expected_r: float,
                 max_dist: float = 1e18):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = 1e18
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area or area > max_area:
            continue
        perim = cv2.arcLength(cnt, True)
        if perim <= 0:
            continue
        circ = 4.0 * np.pi * area / (perim * perim)
        if circ < min_circ:
            continue
        M = cv2.moments(cnt)
        if M["m00"] <= 0:
            continue
        cx = M["m10"] / M["m00"]
        cy = M["m01"] / M["m00"]
        (_, _), r = cv2.minEnclosingCircle(cnt)
        if r < min_r or r > max_r:
            continue
        d = np.hypot(cx - ref[0], cy - ref[1])
        if d > max_dist:
            continue
        score = d + abs(r - expected_r) * 1.5
        if score < best_score:
            best_score = score
            best = (cx, cy, float(r), "contour")
    return best


def main() -> None:
    cfg = load_yaml(CAM_CFG)
    cam = cfg.get("camera", {})
    ball_cfg = cfg.get("ball", {})
    plate_cfg = load_yaml(PLATE_CFG)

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

    plate = plate_cfg.get("plate", {})
    plate_w = float(plate.get("width_mm", 300.0))
    plate_h = float(plate.get("height_mm", 300.0))

    scale = float(np.sqrt(abs(np.linalg.det(H[:2, :2]))))
    ball_radius_mm = float(ball_cfg.get("radius_mm", 9.0))
    expected_r = scale * ball_radius_mm
    min_r = max(4.0, expected_r * float(ball_cfg.get("radius_min_factor", 0.55)))
    max_r = max(min_r + 2.0, expected_r * float(ball_cfg.get("radius_max_factor", 1.6)) + 1.0)

    threshold = tuple(int(v) for v in ball_cfg.get("threshold", [60, 255]))
    min_area = int(ball_cfg.get("min_area_px", 80))
    max_area = int(ball_cfg.get("max_area_px", 2000))
    min_circ = float(ball_cfg.get("min_circularity", 0.6))
    blur_k = int(ball_cfg.get("blur_ksize", 5))
    if blur_k % 2 == 0:
        blur_k += 1
    bg_thresh = float(ball_cfg.get("bg_diff_threshold", 15))
    search_radius = float(ball_cfg.get("search_radius_px", 200.0))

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
    if bg is not None:
        print("已加载背景:", BG_PATH)
    else:
        print("没有背景图：可先拿走球、按 b 保存 out/background.png")

    print(f"plate mask corners: {plate_px.tolist()}")
    print(f"expected ball radius: {expected_r:.1f}px (range {min_r:.1f}-{max_r:.1f})")
    print("按 b 保存空板背景；按 s 保存检测截图；按 q 退出。")

    last_pos: tuple[float, float] | None = None
    frame_no = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        frame_no += 1

        vis = frame
        if use_undistort and K is not None and dist is not None:
            vis = cv2.undistort(frame, K, dist)
        gray = cv2.cvtColor(vis, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (blur_k, blur_k), 1.5)

        mask = np.zeros(gray.shape, np.uint8)
        cv2.fillPoly(mask, [plate_px], 255)

        ref = last_pos if last_pos is not None else (float(center_px[0]), float(center_px[1]))
        found = None

        # 1) 有背景图时优先用背景差分（反光球更稳）
        if bg is not None and bg.shape == gray.shape:
            diff = cv2.absdiff(gray, bg)
            diff = cv2.GaussianBlur(diff, (5, 5), 1.2)
            _, m = cv2.threshold(diff, bg_thresh, 255, cv2.THRESH_BINARY)
            m = cv2.bitwise_and(m, mask)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            c = best_contour(m, min_area, max_area, min_circ,
                             min_r, max_r, ref, expected_r, search_radius)
            if c is not None:
                found = (c[0], c[1], c[2], "background")

        # 2) Hough 圆检测（没有背景图或背景差分没找到时）
        if found is None:
            circles = cv2.HoughCircles(
                blur, cv2.HOUGH_GRADIENT,
                dp=float(ball_cfg.get("hough_dp", 1.2)),
                minDist=float(ball_cfg.get("min_dist_px", 40)),
                param1=float(ball_cfg.get("hough_param1", 80)),
                param2=float(ball_cfg.get("hough_param2", 20)),
                minRadius=int(min_r),
                maxRadius=int(max_r),
            )
            if circles is not None:
                candidates = []
                for c in circles[0]:
                    cx, cy, r = float(c[0]), float(c[1]), float(c[2])
                    if not (0 <= int(cy) < mask.shape[0] and 0 <= int(cx) < mask.shape[1]):
                        continue
                    if mask[int(cy), int(cx)] == 0:
                        continue
                    d = np.hypot(cx - ref[0], cy - ref[1])
                    if d > search_radius:
                        continue
                    score = d + abs(r - expected_r) * 1.5
                    candidates.append((score, cx, cy, r))
                if candidates:
                    candidates.sort()
                    score, cx, cy, r = candidates[0]
                    found = (cx, cy, r, "hough")

        # 3) 阈值轮廓兜底
        if found is None:
            m = cv2.inRange(gray, threshold[0], threshold[1])
            m = cv2.bitwise_and(m, mask)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
            c = best_contour(m, min_area, max_area, min_circ,
                             min_r, max_r, ref, expected_r, search_radius)
            if c is not None:
                found = c

        if found is not None:
            cx, cy, r, method = found
            last_pos = (cx, cy)
            p = H_inv @ np.array([cx, cy, 1.0])
            x_mm = p[0] / p[2]
            y_mm = p[1] / p[2]

            cv2.circle(vis, (int(round(cx)), int(round(cy))),
                       int(round(r)), (0, 255, 0), 2)
            cv2.circle(vis, (int(round(cx)), int(round(cy))),
                       3, (0, 0, 255), -1)
            cv2.putText(vis, f"ball {method}: ({x_mm:.1f}, {y_mm:.1f}) mm",
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 255, 0), 2)
            if frame_no % 30 == 0:
                print(f"{method} px=({cx:.1f},{cy:.1f}) r={r:.1f} mm=({x_mm:.1f},{y_mm:.1f})")
        else:
            cv2.putText(vis, "ball not found", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        # 标出板面原点 (0,0)，方便把球放到真正的板中心
        cv2.drawMarker(vis, (int(round(center_px[0])), int(round(center_px[1]))),
                       (255, 0, 0), cv2.MARKER_CROSS, 24, 2)
        cv2.putText(vis, "plate center (0,0)",
                    (int(center_px[0]) + 8, int(center_px[1]) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 1)

        cv2.putText(vis, "q=quit  s=save  b=background", (10, vis.shape[0] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1)
        cv2.imshow("ball_check", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("b"):
            out = BG_PATH
            out.parent.mkdir(exist_ok=True)
            cv2.imwrite(str(out), gray)
            bg = gray.copy()
            last_pos = None
            print("已保存背景:", out, "（请确认保存时板上没有球）")
        elif key == ord("s"):
            out = ROOT / "out" / "ball_check.png"
            out.parent.mkdir(exist_ok=True)
            cv2.imwrite(str(out), vis)
            print("已保存:", out)
        elif key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
