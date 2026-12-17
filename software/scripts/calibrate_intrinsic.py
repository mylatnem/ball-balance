"""用 data/calib/*.png 标定相机内参 K、畸变 dist。"""
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
CALIB_DIR = ROOT / "data" / "calib"
OUT_DIR = ROOT / "out"
PLATE_CFG = ROOT / "config" / "plate.yaml"


def main() -> None:
    with open(PLATE_CFG, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    calib_cfg = cfg.get("calibration", {})
    pattern = tuple(int(v) for v in calib_cfg.get("board_pattern", [9, 6]))
    square_mm = float(calib_cfg.get("square_mm", 20.0))

    files = sorted(CALIB_DIR.glob("*.png"))
    if len(files) < 10:
        raise SystemExit(f"至少需要 10 张（建议 15-20 张），当前只有 {len(files)} 张")

    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square_mm

    objpoints, imgpoints = [], []
    img_size = None

    for fn in files:
        img = cv2.imread(str(fn))
        if img is None:
            print("读图失败:", fn)
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        img_size = gray.shape[::-1]

        if hasattr(cv2, "findChessboardCornersSB"):
            ok, corners = cv2.findChessboardCornersSB(gray, pattern, None)
        else:
            ok, corners = cv2.findChessboardCorners(gray, pattern, None)
        if not ok:
            print("跳过（没找到棋盘）:", fn.name)
            continue

        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001),
        )
        objpoints.append(objp)
        imgpoints.append(corners)
        print("OK:", fn.name, "累计", len(objpoints))

    if len(objpoints) < 10:
        raise SystemExit(f"有效图片只有 {len(objpoints)} 张，太少，请重拍")

    ret, K, dist, rvecs, tvecs = cv2.calibrateCamera(
        objpoints, imgpoints, img_size, None, None
    )
    print("\nRMS 重投影误差 (px):", ret)
    print("K =\n", K)
    print("dist =", dist.ravel())

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    np.savez(
        OUT_DIR / "intrinsic.npz",
        K=K, dist=dist, size=np.array(img_size),
    )
    sample = cv2.imread(str(files[0]))
    if sample is not None:
        cv2.imwrite(str(OUT_DIR / "undistorted_sample.png"), cv2.undistort(sample, K, dist))


if __name__ == "__main__":
    main()
