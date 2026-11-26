"""由「資料集建置設定」（configs/datasets/*.yaml）產生可重現的 YOLO 訓練集。

流程：讀取來源（COCO / YOLO / VOC）→ 類別映射 → 品質檢查與修正 → 去重（完全相同刪除、近似重複併組）
     →（可選）切片 → 依 group 分組切分 70/15/15 → 寫 YOLO（symlink 影像 + labels）、COCO json、data.yaml、
     manifest.json（來源、授權、SHA-256、每切分的群組清單、各步驟報告）與 stats.md。

用法：python -m pcb_vision.data.build configs/datasets/l1l3_rf100.yaml
"""

from __future__ import annotations

import argparse
import datetime as dt
import glob
import json
import re
import shutil
from pathlib import Path

import yaml

from . import clean, dedup, split, stats
from .download import RAW_DIR, load_source
from .formats import read_coco, read_voc, read_yolo_dir, write_coco, write_data_yaml, write_yolo_label
from .records import Sample

ROOT = Path(__file__).resolve().parents[2]
BUILT_DIR = ROOT / "data" / "built"


def _glob_one(base: Path, pattern: str, want_dir: bool = False) -> Path:
    hits = sorted(Path(p) for p in glob.glob(str(base / pattern), recursive=True))
    hits = [h for h in hits if h.is_dir() == want_dir]
    if len(hits) != 1:
        raise SystemExit(f"{base}/{pattern} 應恰好匹配 1 個{'目錄' if want_dir else '檔案'}，實得 {len(hits)}：{hits[:3]}")
    return hits[0]


def load_source_samples(name: str) -> tuple[list[Sample], dict]:
    src = load_source(name)
    base = RAW_DIR / name / "extracted"
    if not base.exists():
        raise SystemExit(f"找不到 {base}；先執行 python -m pcb_vision.data.download {name}")
    out: list[Sample] = []
    for sp, pat in src["splits"].items():
        if src["format"] == "coco":
            out += read_coco(_glob_one(base, pat), source=name, split=sp)
        elif src["format"] == "yolo":
            out += read_yolo_dir(_glob_one(base, pat, want_dir=True), src["yolo_names"], source=name, split=sp)
        elif src["format"] == "voc":
            d = _glob_one(base, pat, want_dir=True)
            out += [read_voc(x, source=name) for x in sorted(d.glob("*.xml"))]
        else:
            raise SystemExit(f"不支援的格式 {src['format']}")
    rx = re.compile(src["group_regex"]) if src.get("group_regex") else None
    for s in out:
        m = rx.match(s.stem) if rx else None
        s.group = f"{name}:{m.group(1) if m else s.stem}"
        s.synthetic = not src.get("real", True)
    return out, src


def build(cfg_path: Path, out_root: Path = BUILT_DIR) -> Path:
    cfg = yaml.safe_load(Path(cfg_path).read_text())
    name = cfg["name"]
    classes: list[str] = cfg["classes"]
    out = out_root / name
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    manifest = {"name": name, "built_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
                "config": str(Path(cfg_path).resolve().relative_to(ROOT)), "classes": classes, "sources": {}, "steps": {}}

    samples: list[Sample] = []
    for sname in cfg["sources"]:
        ss, src = load_source_samples(sname)
        rep = clean.remap(ss, src["class_map"])
        # 只保留本資料集要的類別
        for s in ss:
            s.anns = [a for a in s.anns if a.cls in classes]
        meta_p = RAW_DIR / sname / "SOURCE.json"
        manifest["sources"][sname] = {
            "license": src.get("license"), "attribution": src.get("attribution"), "real": src.get("real", True),
            "download": json.loads(meta_p.read_text()) if meta_p.exists() else None,
            "images": len(ss), "remap": rep,
        }
        samples += ss

    qa = clean.qa_fix(samples, clean.QAConfig(**cfg.get("qa", {})))
    manifest["steps"]["qa"] = qa.as_dict()

    dcfg = cfg.get("dedup", {"hamming": 6})
    dup = dedup.find_duplicates(samples, hamming=dcfg.get("hamming", 6))
    # 近似重複併入同一 group（若原本 group 不同，合併成「a|b」）
    merged = 0
    for cluster in dup["near"]:
        gs = sorted({samples[i].group for i in cluster})
        if len(gs) > 1:
            merged += 1
            g = "|".join(gs)
            for s in samples:
                if s.group in gs:
                    s.group = g
    n0 = len(samples)
    samples = dedup.drop_exact_duplicates(samples, dup["exact"])
    manifest["steps"]["dedup"] = {"exact_groups": len(dup["exact"]), "removed_exact": n0 - len(samples),
                                  "near_clusters": len(dup["near"]), "near_pairs": dup["near_pairs"],
                                  "groups_merged_by_near_dup": merged, "hamming": dcfg.get("hamming", 6)}

    tcfg = cfg.get("tile")
    if tcfg:
        from .tiling import tile_sample

        tiled = []
        tdir = out / "_tiles"
        for s in samples:
            tiled += tile_sample(s, tdir, tcfg["size"], tcfg.get("overlap", 0.2), tcfg.get("min_visible", 0.5))
        manifest["steps"]["tile"] = {"cfg": tcfg, "images_before": len(samples), "images_after": len(tiled)}
        samples = tiled

    scfg = cfg.get("split", {})
    if scfg.get("mode", "regroup") == "keep_original":
        parts = {k: [s for s in samples if s.split == k] for k in ("train", "val", "test")}
    else:
        parts = split.grouped_split(samples, tuple(scfg.get("ratios", (0.7, 0.15, 0.15))), seed=scfg.get("seed", 0),
                                    weight=scfg.get("weight", "images"), stratify=scfg.get("stratify", "all"))
    leaks = split.check_no_leak(parts)
    removed_leak = {}
    if leaks and scfg.get("resolve_leaks") == "drop_from_eval":
        # 沿用原始切分時，近似重複可能把同一塊板併成跨切分的群組 → 從 val / test 剔除（保留在 train），並記錄
        bad = set(leaks)
        for k in ("val", "test"):
            before = len(parts.get(k, []))
            parts[k] = [s for s in parts.get(k, []) if s.group not in bad]
            removed_leak[k] = before - len(parts[k])
        leaks = split.check_no_leak(parts)
    if leaks:
        raise SystemExit(f"切分洩漏（同一 group 跨切分）：{leaks[:5]}；可設 split.resolve_leaks: drop_from_eval")
    manifest["steps"]["leak_resolution"] = {
        "removed_from_eval": removed_leak,
        "groups_merged_by_near_dup": sorted({s.group for s in samples if "|" in s.group}),
    }
    manifest["steps"]["split"] = {"mode": scfg.get("mode", "regroup"), "seed": scfg.get("seed", 0),
                                  "stratify": scfg.get("stratify", "all"),
                                  "ratios": scfg.get("ratios", [0.7, 0.15, 0.15]),
                                  "groups": {k: sorted({s.group for s in v}) for k, v in parts.items()},
                                  "images": {k: len(v) for k, v in parts.items()}}

    st_all = {}
    for k, lst in parts.items():
        img_dir = out / "images" / k
        img_dir.mkdir(parents=True, exist_ok=True)
        for s in lst:
            dst = img_dir / f"{s.source}__{Path(s.path).name}"
            if tcfg:
                shutil.move(str(s.path), dst)
            else:
                dst.symlink_to(Path(s.path).resolve())
            s.path = dst
            write_yolo_label(s, out / "labels" / k / (dst.stem + ".txt"), classes)
        write_coco(lst, out / "annotations" / f"{k}.json", classes, rel_to=out)
        st_all[k] = stats.dataset_stats(lst, cfg.get("stats_imgsz"))
    if tcfg:
        shutil.rmtree(out / "_tiles", ignore_errors=True)
    write_data_yaml(out / "data.yaml", out, classes,
                    extra={"pcb_vision": {"manifest": "manifest.json", "licenses": sorted({v["license"] for v in manifest["sources"].values()})}})
    manifest["stats"] = st_all
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False))
    md = [f"# 資料集 {name}\n", f"設定：`{manifest['config']}`；建置時間 {manifest['built_utc']}\n"]
    for k in ("train", "val", "test"):
        if k in st_all:
            md.append(stats.format_stats_md(k, st_all[k]))
    (out / "stats.md").write_text("\n".join(md))
    print(f"[build] {name}: " + ", ".join(f"{k}={len(v)}" for k, v in parts.items()) + f" → {out}")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="建置統一類別的 YOLO 資料集")
    ap.add_argument("config")
    a = ap.parse_args(argv)
    build(Path(a.config))


if __name__ == "__main__":
    main()
