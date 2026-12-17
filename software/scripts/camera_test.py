"""打开 USB 相机，按 config/camera.yaml 设置参数并预览。

运行：
    python scripts/camera_test.py
按 q 退出，按 s 保存一张 out/snapshot.png。
"""
from pathlib import Path
import time

import cv2
import yaml

ROOT = Path(__file__).resolve().parents[1]
CFG_PATH = ROOT / "config" / "camera.yaml"


def load_cfg() -> dict:
    with open(CFG_PATH, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def set_prop(cap: cv2.VideoCapture, name: str, value) -> None:
    prop = getattr(cv2, name, None)
    if prop is None:
        print(f"  [跳过] {name} 当前 OpenCV 不支持")
        return
    if not cap.set(prop, value):
        print(f"  [警告] {name}={value} 设置返回 False")


def apply_camera(cap: cv2.VideoCapture, cam: dict) -> None:
    fourcc = str(cam.get("fourcc", "YUYV"))
    if len(fourcc) != 4:
        fourcc = "YUYV"
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    set_prop(cap, "CAP_PROP_FRAME_WIDTH", int(cam.get("width", 640)))
    set_prop(cap, "CAP_PROP_FRAME_HEIGHT", int(cam.get("height", 480)))
    set_prop(cap, "CAP_PROP_FPS", float(cam.get("fps", 30)))
    set_prop(cap, "CAP_PROP_BUFFERSIZE", int(cam.get("buffer_size", 1)))

    if cam.get("exposure_mode_manual", True):
        set_prop(cap, "CAP_PROP_AUTO_EXPOSURE", 0.25)  # DirectShow: 0.25 = 手动
    else:
        set_prop(cap, "CAP_PROP_AUTO_EXPOSURE", 0.75)

    set_prop(cap, "CAP_PROP_EXPOSURE", float(cam.get("exposure", -8)))
    if "gain" in cam:
        set_prop(cap, "CAP_PROP_GAIN", float(cam["gain"]))

    if "auto_wb" in cam:
        set_prop(cap, "CAP_PROP_AUTO_WB", float(cam["auto_wb"]))
    if cam.get("wb_temperature") is not None:
        set_prop(cap, "CAP_PROP_WB_TEMPERATURE", float(cam["wb_temperature"]))

    for key in ("brightness", "contrast", "sharpness"):
        if key in cam:
            set_prop(cap, f"CAP_PROP_{key.upper()}", float(cam[key]))


def readback(cap: cv2.VideoCapture) -> dict:
    names = [
        "FRAME_WIDTH", "FRAME_HEIGHT", "FPS", "FOURCC",
        "EXPOSURE", "GAIN", "AUTO_WB", "WB_TEMPERATURE",
        "BRIGHTNESS", "CONTRAST", "SHARPNESS",
    ]
    result = {}
    for name in names:
        prop = getattr(cv2, f"CAP_PROP_{name}", None)
        if prop is not None:
            result[name] = cap.get(prop)
    return result


def main() -> None:
    cfg = load_cfg()
    cam_cfg = cfg.get("camera", {})
    device = int(cam_cfg.get("device", 0))
    backend_name = cam_cfg.get("backend", "CAP_DSHOW")
    backend = getattr(cv2, backend_name, cv2.CAP_DSHOW)

    cap = cv2.VideoCapture(device, backend)
    if not cap.isOpened():
        raise SystemExit(
            f"打不开相机 device={device} backend={backend_name}。"
            " 请确认 WebCamera 未被占用，或把 config/camera.yaml 的 device 改成 1 再试。"
        )

    apply_camera(cap, cam_cfg)
    print("读取到的相机参数：")
    for k, v in readback(cap).items():
        print(f"  {k}: {v}")

    t0 = time.perf_counter()
    frames = 0
    while True:
        ok, frame = cap.read()
        if not ok:
            print("读帧失败")
            break

        frames += 1
        h, w = frame.shape[:2]
        cv2.drawMarker(frame, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 20, 1)
        cv2.putText(frame, "WebCamera  press q to quit, s to save",
                    (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0), 1)
        cv2.imshow("camera_test", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):
            out = ROOT / "out" / "snapshot.png"
            out.parent.mkdir(exist_ok=True)
            cv2.imwrite(str(out), frame)
            print("已保存:", out)

        elapsed = time.perf_counter() - t0
        if elapsed >= 2.0:
            print(f"实测帧率: {frames / elapsed:.1f} fps")
            frames = 0
            t0 = time.perf_counter()

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
