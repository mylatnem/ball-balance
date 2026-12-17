"""检查当前 VS Code / venv 的解释器和依赖是否可用。"""
import importlib
import sys


def main() -> None:
    print("python:", sys.executable)
    print("version:", sys.version.split()[0])

    modules = ["cv2", "numpy", "serial", "yaml", "matplotlib"]
    missing = []
    for name in modules:
        try:
            mod = importlib.import_module(name)
            version = getattr(mod, "__version__", "ok")
            print(f"  {name}: {version}")
        except Exception as exc:  # noqa: BLE001
            missing.append(name)
            print(f"  {name}: MISSING ({exc})")

    if missing:
        print("\n缺少依赖，请先运行：")
        print(r".venv\Scripts\python.exe -m pip install -r requirements.txt")
        raise SystemExit(1)

    print("\n环境检查通过。")


if __name__ == "__main__":
    main()
