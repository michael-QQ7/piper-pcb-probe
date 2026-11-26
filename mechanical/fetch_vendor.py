"""下載 AgileX 官方手冊到 mechanical/vendor/agilex/manuals/（git 忽略），並核對 SHA-256。

來源與頁碼說明見 mechanical/vendor/agilex/SOURCES.md。只用 Python 標準函式庫。
用法：python mechanical/fetch_vendor.py [--force]
"""

from __future__ import annotations

import argparse
import hashlib
import sys
import urllib.request
from pathlib import Path

DEST = Path(__file__).resolve().parent / "vendor" / "agilex" / "manuals"

FILES = [
    {
        "name": "piper_x_user_manual_cn.pdf",
        "url": "https://www.agilex.ai/raw/product-documents/1784541480096-696544415.pdf",
        "sha256": "aad4f329aae6cd7fdb4bae297fb3b48614c177825b53570e8378b06ad10a8cbf",
        "size": 9077586,
    },
    {
        "name": "piper_x_user_manual_en.pdf",
        "url": "https://cdn.shopify.com/s/files/1/0551/0630/6141/files/PIPER_X_USER_MANUAL.pdf?v=1791861496",
        "sha256": "2abd961fd391a89cb8f06269ff86912eca4ef71af1139c84016ab1564bee9886",
        "size": 5144753,
    },
    {
        "name": "piper_user_manual_cn.pdf",
        "url": "https://www.agilex.ai/raw/product-documents/1784301279535-192488761.pdf",
        "sha256": "d8658aa5b95f7021f60303ff3cf59af78e63dbdc39ce0c0998ecd0424ad4bdc8",
        "size": 6986724,
    },
]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--force", action="store_true", help="已存在也重新下載")
    a = ap.parse_args()
    DEST.mkdir(parents=True, exist_ok=True)
    bad = 0
    for f in FILES:
        path = DEST / f["name"]
        if path.exists() and not a.force:
            status = "已存在"
        else:
            req = urllib.request.Request(f["url"], headers={"User-Agent": "Mozilla/5.0 (piper_ws fetch_vendor)"})
            with urllib.request.urlopen(req, timeout=180) as r, path.open("wb") as out:
                out.write(r.read())
            status = "已下載"
        digest = sha256(path)
        ok = digest == f["sha256"]
        bad += not ok
        print(f"[{'OK' if ok else '不符'}] {status} {f['name']} {path.stat().st_size} bytes sha256={digest[:16]}…")
        if not ok:
            print(f"       官方檔案可能已更新：預期 {f['sha256'][:16]}…；請重新核對手冊頁碼與尺寸後再更新 SOURCES.md")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
