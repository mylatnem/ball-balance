"""拍棋盘格标定照片：s 保存，q 退出。照片存到 data/calib/。"""
from pathlib import Path

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
CFG_PATH = ROOT / "config" / "camera.yaml"
OUT_DIR = ROOT / "data" / "calib"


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


def main() -> None:
    with open(CFG_PATH, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    cam = cfg.get("camera", {})

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    device = int(cam.get("device", 0))
    backend = getattr(cv2, cam.get("backend", "CAP_DSHOW"), cv2.CAP_DSHOW)
    cap = cv2.VideoCapture(device, backend)
    if not cap.isOpened():
        raise SystemExit("打不开相机")

    apply_camera(cap, cam)
    existing = sorted(OUT_DIR.glob("calib_*.png"))
    n = len(existing)

    print("按 s 保存一张，按 q 退出。当前已有", n, "张。")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        cv2.imshow("capture_chessboard: s=save, q=quit", frame)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("s"):
            fn = OUT_DIR / f"calib_{n:02d}.png"
            cv2.imwrite(str(fn), frame)
            print("已保存", fn)
            n += 1
        elif key == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
