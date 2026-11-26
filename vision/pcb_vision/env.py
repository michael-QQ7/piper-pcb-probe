"""訓練環境檢查：GPU / CUDA / PyTorch GPU 支援 / 記憶體 / 磁碟 / 網路，並自動選擇裝置。"""

from __future__ import annotations

import json
import os
import platform
import shutil
import socket
import subprocess
from pathlib import Path


def pick_device(pref: str = "auto") -> str:
    import torch

    if pref not in ("auto", "", None):
        return pref
    if torch.cuda.is_available():
        return "0"
    if getattr(torch.backends, "mps", None) and torch.backends.mps.is_available():
        return "mps"
    return "cpu"


def _host_reachable(host: str, port: int = 443, timeout: float = 5.0) -> bool:
    # 透過 HTTPS 代理的環境裡直接 TCP 會失敗，因此改用 urllib（會走 HTTPS_PROXY）
    import urllib.request

    try:
        urllib.request.urlopen(f"https://{host}", timeout=timeout)
        return True
    except Exception as e:  # noqa: BLE001
        code = getattr(e, "code", None)
        return code is not None and code < 500


def env_report(check_network: bool = True) -> dict:
    import torch

    rep = {
        "python": platform.python_version(), "platform": platform.platform(), "machine": platform.machine(),
        "cpu_count": os.cpu_count(), "torch": torch.__version__, "cuda_available": torch.cuda.is_available(),
        "cuda_version": torch.version.cuda, "gpus": [],
    }
    if torch.cuda.is_available():
        for i in range(torch.cuda.device_count()):
            p = torch.cuda.get_device_properties(i)
            rep["gpus"].append({"name": p.name, "mem_gb": round(p.total_memory / 2**30, 1)})
    rep["nvidia_smi"] = shutil.which("nvidia-smi") is not None
    try:
        with open("/proc/meminfo") as f:
            kv = dict(ln.split(":", 1) for ln in f)
        rep["mem_total_gb"] = round(int(kv["MemTotal"].split()[0]) / 2**20, 1)
        rep["mem_available_gb"] = round(int(kv["MemAvailable"].split()[0]) / 2**20, 1)
    except OSError:
        pass
    du = shutil.disk_usage(Path(__file__).resolve().parents[1])
    rep["disk_free_gb"] = round(du.free / 2**30, 1)
    try:
        import ultralytics

        rep["ultralytics"] = ultralytics.__version__
    except ImportError:
        rep["ultralytics"] = None
    if check_network:
        rep["network"] = {h: _host_reachable(h) for h in
                          ("pypi.org", "github.com", "huggingface.co", "universe.roboflow.com", "www.kaggle.com")}
    rep["device_selected"] = pick_device()
    return rep


def main():
    print(json.dumps(env_report(), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
