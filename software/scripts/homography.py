"""普通棋盘格单应标定：板面 mm -> 图像 px。

把同一块 9×6 棋盘格平放在板面上，棋盘中心对准板中心；
运行后按 s 保存 H 到 out/homography.npz，按 q 退出。

如果 out/intrinsic.npz 存在，会先用 K/dist 去畸变再算单应；
没有内参就按原始像素算。
"""
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
CAM_CFG = ROOT / "config" / "camera.yaml"
PLATE_CFG = ROOT / "config" / "plate.yaml"
OUT = ROOT / "out" / "homography.npz"
INTRINSIC = ROOT / "out" / "intrinsic.npz"


def apply_camera(cap: cv2.VideoCapture, cam: dict) -> None:
    fourcc = str(cam.get("fourcc", "YUYV"))
    if len(fourcc) != 4:
        fourcc = "YUYV"
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cam.get("width", 640)))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cam.get("height", 480)))
    cap.set(cv2.CAP_PROP_FPS, float(cam.get("fps", 30)))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, int(cam.get("buffer_size", 1)))
    if cam.get("exposure_mode_manual", True):
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)
    cap.set(cv2.CAP_PROP_EXPOSURE, float(cam.get("exposure", -8)))
    if "gain" in cam:
        cap.set(cv2.CAP_PROP_GAIN, float(cam["gain"]))
    if "auto_wb" in cam:
        cap.set(cv2.CAP_PROP_AUTO_WB, float(cam["auto_wb"]))
    if cam.get("wb_temperature") is not None:
        cap.set(cv2.CAP_PROP_WB_TEMPERATURE, float(cam["wb_temperature"]))


def make_board_points(pattern: tuple[int, int], square_mm: float,
                      offset_mm: tuple[float, float]) -> np.ndarray:
    cols, rows = pattern
    pts = []
    for j in range(rows):
        for i in range(cols):
            pts.append([
                (i - (cols - 1) / 2.0) * square_mm + offset_mm[0],
                (j - (rows - 1) / 2.0) * square_mm + offset_mm[1],
            ])
    return np.array(pts, dtype=np.float64)


def main() -> None:
    with open(CAM_CFG, "r", encoding="utf-8") as f:
        cam = yaml.safe_load(f).get("camera", {})
    with open(PLATE_CFG, "r", encoding="utf-8") as f:
        plate_cfg = yaml.safe_load(f)
    calib_cfg = plate_cfg.get("calibration", {})
    hom_cfg = plate_cfg.get("homography", {})

    pattern = tuple(int(v) for v in calib_cfg.get("board_pattern", [9, 6]))
    square_mm = float(calib_cfg.get("square_mm", 20.0))
    offset = hom_cfg.get("board_offset_mm", [0.0, 0.0])
    offset = (float(offset[0]), float(offset[1]))
    obj = make_board_points(pattern, square_mm, offset)

    K = dist = None
    use_undistort = False
    if INTRINSIC.exists():
        data = np.load(INTRINSIC)
        if "K" in data and "dist" in data:
            K, dist = data["K"], data["dist"]
            use_undistort = True
            print("找到内参，将先做去畸变再算单应。")
    if not use_undistort:
        print("未找到内参，按原始像素算单应（精度略低）。")

    backend = getattr(cv2, cam.get("backend", "CAP_DSHOW"), cv2.CAP_DSHOW)
    cap = cv2.VideoCapture(int(cam.get("device", 0)), backend)
    if not cap.isOpened():
        raise SystemExit("打不开相机")
    apply_camera(cap, cam)

    last_H = None
    print("把棋盘格平放在板面中心，按 s 保存，按 q 退出。")
    while True:
        ok, frame = cap.read()
        if not ok:
            break

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if hasattr(cv2, "findChessboardCornersSB"):
            found, corners = cv2.findChessboardCornersSB(gray, pattern, None)
        else:
            found, corners = cv2.findChessboardCorners(gray, pattern, None)

        if found:
            corners = cv2.cornerSubPix(
                gray, corners, (11, 11), (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
            )
            img_pts = corners.reshape(-1, 2).astype(np.float64)
            if use_undistort:
                img_pts = cv2.undistortPoints(
                    img_pts.reshape(-1, 1, 2), K, dist, P=K
                ).reshape(-1, 2)

            H, _ = cv2.findHomography(obj, img_pts, cv2.RANSAC, 3.0)
            if H is not None:
                last_H = H
                cv2.drawChessboardCorners(frame, pattern, corners, found)
                center = cv2.perspectiveTransform(
                    np.array([[[0.0, 0.0], [50.0, 0.0], [0.0, 50.0]]],
                             dtype=np.float64),
                    H,
                )[0]
                c, ax, ay = center[0], center[1], center[2]
                cv2.arrowedLine(frame, tuple(c.astype(int)),
                                tuple(ax.astype(int)), (0, 0, 255), 2)
                cv2.arrowedLine(frame, tuple(c.astype(int)),
                                tuple(ay.astype(int)), (0, 255, 0), 2)
                cv2.putText(frame, "H ok - press s to save",
                            (10, 24), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (0, 255, 0), 1)
        else:
            cv2.putText(frame, "chessboard not found",
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX,
                        0.6, (0, 0, 255), 1)

        cv2.imshow("homography: s=save, q=quit", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            if last_H is None:
                print("还没有找到棋盘格。")
            else:
                OUT.parent.mkdir(parents=True, exist_ok=True)
                np.savez(
                    OUT,
                    H=last_H,
                    H_inv=np.linalg.inv(last_H),
                    pattern=np.array(pattern),
                    square_mm=square_mm,
                    offset_mm=np.array(offset),
                    use_undistort=use_undistort,
                )
                print("已保存:", OUT)
                print("H =\n", last_H)
        elif key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
