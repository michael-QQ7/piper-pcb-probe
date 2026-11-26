"""強健性評估：對真實測試集套用單一環境擾動（光照 / 反光 / 陰影 / 旋轉 / 傾斜 / 模糊 / 遮擋 / 阻焊色 / 雜訊），
逐一評估並與未擾動基準比較。結果標記為「真實影像 + 人為擾動」。

用法：python -m pcb_vision.robustness <best.pt> <data.yaml> [--split test] [--ops dark glare ...]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .data.augment import PERTURBATIONS, make_robustness_sets


def run(weights: Path, data_yaml: Path, split: str = "test", ops: list[str] | None = None, imgsz: int = 640,
        out: Path | None = None) -> dict:
    from ultralytics import YOLO

    from .env import pick_device

    ops = ops or list(PERTURBATIONS)
    dev = pick_device()
    m = YOLO(str(weights))
    res = {"weights": str(weights), "split": split, "imgsz": imgsz, "note": "real images + synthetic perturbations", "ops": {}}

    def ev(dy):
        r = m.val(data=str(dy), split=split, imgsz=imgsz, batch=4, max_det=1000, conf=0.001, device=dev, plots=False,
                  verbose=False, project=str((out or Path(weights).parent.parent) / "robust"), name="tmp", exist_ok=True)
        per = {m.names[int(c)]: float(r.box.ap50[i]) for i, c in enumerate(r.box.ap_class_index)}
        return {"mAP50": float(r.box.map50), "mAP50-95": float(r.box.map), "AP50_per_class": per}

    res["baseline"] = ev(data_yaml)
    for op, dy in zip(ops, make_robustness_sets(data_yaml, split, ops)):
        r = ev(dy)
        r["delta_mAP50"] = r["mAP50"] - res["baseline"]["mAP50"]
        r["relative"] = r["mAP50"] / max(res["baseline"]["mAP50"], 1e-9)
        res["ops"][op] = r
    if out:
        out.mkdir(parents=True, exist_ok=True)
        (out / "robustness.json").write_text(json.dumps(res, indent=2, ensure_ascii=False))
    return res


def main(argv=None):
    ap = argparse.ArgumentParser(description="環境擾動強健性評估")
    ap.add_argument("weights")
    ap.add_argument("data")
    ap.add_argument("--split", default="test")
    ap.add_argument("--ops", nargs="*", default=None)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    out = Path(a.out) if a.out else Path(a.weights).parent.parent / "robustness"
    r = run(Path(a.weights), Path(a.data), a.split, a.ops, a.imgsz, out)
    print(json.dumps({"baseline": r["baseline"]["mAP50"], **{k: round(v["relative"], 3) for k, v in r["ops"].items()}}, indent=1))


if __name__ == "__main__":
    main()
