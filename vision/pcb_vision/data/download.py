"""合法公開資料集的下載與解壓（只下載 configs/sources/*.yaml 登記過、授權已記錄的來源）。

* 下載後計算 SHA-256；若設定檔有 sha256 則必須一致，否則中止（防止來源被替換）。
* 解壓時拒絕絕對路徑與 `..`（路徑穿越），tar 用 Python 的 `filter="data"`。
* 下載的檔案視為不可信資料：放在 data/raw/<source>/ 的獨立目錄，本模組只讀取影像與標註，不執行其中任何程式。
* 每次下載寫 data/raw/<source>/SOURCE.json（網址、時間、SHA-256、授權），供 manifest 引用。
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import shutil
import tarfile
import urllib.request
import zipfile
from pathlib import Path

import yaml

from .records import file_sha256

ROOT = Path(__file__).resolve().parents[2]
SOURCES_DIR = ROOT / "configs" / "sources"
RAW_DIR = ROOT / "data" / "raw"


def load_source(name: str) -> dict:
    p = SOURCES_DIR / f"{name}.yaml"
    if not p.exists():
        raise SystemExit(f"未登記的資料來源：{name}（可用：{', '.join(x.stem for x in SOURCES_DIR.glob('*.yaml'))}）")
    return yaml.safe_load(p.read_text())


def _safe_extract_zip(zp: Path, dest: Path) -> None:
    with zipfile.ZipFile(zp) as z:
        for m in z.infolist():
            target = (dest / m.filename).resolve()
            if not str(target).startswith(str(dest.resolve())):
                raise RuntimeError(f"zip 成員路徑不安全：{m.filename}")
        z.extractall(dest)


def _safe_extract_tar(tp: Path, dest: Path) -> None:
    with tarfile.open(tp) as t:
        t.extractall(dest, filter="data")


def fetch(name: str, force: bool = False) -> Path:
    src = load_source(name)
    url = src["download"]["url"]
    out_dir = RAW_DIR / name
    out_dir.mkdir(parents=True, exist_ok=True)
    fn = out_dir / Path(url.split("?")[0]).name
    if force or not fn.exists():
        tmp = fn.with_suffix(fn.suffix + ".part")
        print(f"[download] {url}")
        with urllib.request.urlopen(url) as r, open(tmp, "wb") as f:
            shutil.copyfileobj(r, f, length=1 << 20)
        tmp.rename(fn)
    sha = file_sha256(fn)
    want = src["download"].get("sha256")
    if want and want != sha:
        raise SystemExit(f"SHA-256 不符：{fn}\n  期望 {want}\n  實得 {sha}")
    ex = out_dir / "extracted"
    if force or not ex.exists():
        if ex.exists():
            shutil.rmtree(ex)
        ex.mkdir()
        kind = src["download"].get("archive", "")
        if kind == "zip":
            _safe_extract_zip(fn, ex)
        elif kind in ("tar.gz", "tgz", "tar"):
            _safe_extract_tar(fn, ex)
        else:
            raise SystemExit(f"不支援的封裝格式：{kind}")
    meta = {"source": name, "url": url, "file": fn.name, "sha256": sha, "license": src.get("license"),
            "attribution": src.get("attribution"), "fetched_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
            "sha256_verified_against_config": bool(want)}
    (out_dir / "SOURCE.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(f"[download] {name}: sha256={sha} → {ex}")
    return ex


def main(argv=None):
    ap = argparse.ArgumentParser(description="下載並解壓登記過的公開資料集")
    ap.add_argument("sources", nargs="+")
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args(argv)
    for s in a.sources:
        fetch(s, a.force)


if __name__ == "__main__":
    main()
