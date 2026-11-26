"""訓練入口（包裝 Ultralytics YOLO）：CPU / GPU 自動選擇、預訓練權重遷移學習、超參數設定檔、
checkpoint（last.pt / best.pt 每個 epoch 保存）、斷點續訓、Early Stopping（patience）、
TensorBoard + results.csv 日誌、訓練後自動評估（含微小目標分箱）、模型匯出（ONNX，供 RDK 工具鏈）。

用法：
  python -m pcb_vision.train configs/train/l1l3_rf100_yolo11n.yaml
  python -m pcb_vision.train configs/train/l1l3_rf100_yolo11n.yaml --resume     # 從 runs/<task>/<name>/weights/last.pt 續訓
  python -m pcb_vision.train <cfg> --set epochs=3 fraction=0.1                   # 臨時覆寫（煙霧測試）
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import time
from pathlib import Path

import yaml

from .data.records import file_sha256
from .env import env_report, pick_device

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "runs"


def _parse_set(items: list[str]) -> dict:
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k] = yaml.safe_load(v)
    return out


def load_cfg(path: Path, overrides: dict | None = None) -> dict:
    cfg = yaml.safe_load(Path(path).read_text())
    cfg.setdefault("hyp", {})
    for k, v in (overrides or {}).items():
        if k in ("model", "data", "task", "run_name", "device"):
            cfg[k] = v
        else:
            cfg["hyp"][k] = v
    return cfg


def train(cfg_path: Path, resume: bool = False, overrides: dict | None = None, skip_eval: bool = False,
          skip_export: bool = False) -> Path:
    from ultralytics import YOLO, settings

    cfg = load_cfg(cfg_path, overrides)
    settings.update({"tensorboard": bool(cfg.get("tensorboard", True))})
    task = cfg.get("task", "detect")
    name = cfg["run_name"]
    device = pick_device(cfg.get("device", "auto"))
    project = RUNS / task
    run_dir = project / name
    data = str((ROOT / cfg["data"]).resolve())
    env = env_report(check_network=False)
    t0 = time.time()
    if resume:
        last = run_dir / "weights" / "last.pt"
        if not last.exists():
            raise SystemExit(f"找不到 {last}，無法續訓")
        model = YOLO(str(last))
        model.train(resume=True, device=device)
    else:
        model_src = cfg["model"]
        mp = ROOT / model_src
        model = YOLO(str(mp) if mp.exists() else model_src)  # *.pt = 預訓練權重（遷移學習）；*.yaml = 從零
        hyp = dict(cfg["hyp"])
        model.train(data=data, project=str(project), name=name, exist_ok=True, device=device, task=task, **hyp)
    train_s = time.time() - t0
    best = run_dir / "weights" / "best.pt"
    summary = {
        "run_name": name, "task": task, "config": str(Path(cfg_path).resolve().relative_to(ROOT)), "cfg": cfg,
        "device": device, "env": env, "train_seconds": round(train_s, 1),
        "finished_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "best_pt": str(best.relative_to(ROOT)) if best.exists() else None,
        "best_sha256": file_sha256(best) if best.exists() else None,
    }
    man = Path(data).parent / "manifest.json"
    if man.exists():
        summary["dataset_manifest_sha256"] = file_sha256(man)
    if best.exists() and not skip_eval:
        from .evaluate import evaluate

        ev = cfg.get("eval", {})
        summary["eval"] = {}
        for sp in ev.get("splits", ["val", "test"]):
            summary["eval"][sp] = evaluate(best, data, split=sp, imgsz=cfg["hyp"].get("imgsz", 640),
                                           task=task, out_dir=run_dir / f"eval_{sp}", max_det=ev.get("max_det", 1000),
                                           conf=ev.get("conf", 0.001))
    if best.exists() and not skip_export:
        from .export import export_onnx

        summary["export"] = export_onnx(best, imgsz=cfg.get("export", {}).get("imgsz", cfg["hyp"].get("imgsz", 640)),
                                        opset=cfg.get("export", {}).get("opset", 11))
    (run_dir / "run_summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False, default=str))
    print(f"[train] 完成：{run_dir}")
    return run_dir


def main(argv=None):
    ap = argparse.ArgumentParser(description="pcb_vision 訓練")
    ap.add_argument("config")
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--set", nargs="*", default=[], help="覆寫超參數，例如 epochs=3 fraction=0.1 imgsz=320")
    ap.add_argument("--skip-eval", action="store_true")
    ap.add_argument("--skip-export", action="store_true")
    a = ap.parse_args(argv)
    train(Path(a.config), a.resume, _parse_set(a.set), a.skip_eval, a.skip_export)


if __name__ == "__main__":
    main()
