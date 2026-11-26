"""在合成 IC 引腳資料上評估 OpenCV 精定位（refine_pins）。

ROI 模擬偵測器誤差：真值本體框 + 隨機外擴 / 平移（jitter）。
指標（全部標記 synthetic）：
  * 引腳召回：真值引腳中，在 0.5·pitch 內有對應觀測的比例；
  * 誤檢：觀測引腳沒有對應真值的數量；
  * 橫向誤差（垂直引腳軸）與縱向誤差（沿引腳軸），px 與 mm；
  * ok 旗標的比例，以及 ok=True 時的誤差（任務層只會用到這些）。
"""

from __future__ import annotations

import argparse
import collections
import json
from pathlib import Path

import numpy as np

from ..refine.pins import refine_pins
from .ic_pins import render

LEAD_TYPE = {"soic": "gull_wing", "ssop": "gull_wing", "tssop": "gull_wing", "qfp": "gull_wing", "sot": "gull_wing",
             "dip": "gull_wing", "qfn": "no_lead", "bga": "unknown"}


def evaluate(n_per_pkg: int = 40, seed: int = 123, jitter: float = 0.1, use_prior: bool = False) -> dict:
    rng = np.random.default_rng(seed)
    per = collections.defaultdict(lambda: collections.defaultdict(list))
    for pkg in LEAD_TYPE:
        for _ in range(n_per_pkg):
            img, meta = render(pkg, rng, 384)
            bx0, by0, bx1, by1 = meta["body_bbox"]
            w, h = bx1 - bx0, by1 - by0
            j = rng.uniform(-jitter, jitter, 4) * np.array([w, h, w, h])
            roi = (bx0 + j[0] - 0.05 * w, by0 + j[1] - 0.05 * h, bx1 + j[2] + 0.05 * w, by1 + j[3] + 0.05 * h)
            pitch_px = meta["pitch_mm"] * meta["px_per_mm"]
            r = refine_pins(img, roi, LEAD_TYPE[pkg], pitch_px=pitch_px if use_prior else None,
                            n_per_side=None)
            gts = meta["leads"]
            st = per[pkg]
            st["images"].append(1)
            st["ok"].append(int(r.ok))
            if not gts:
                st["false_leads_on_bga"].append(len(r.leads))
                continue
            used = set()
            for g in gts:
                gc = np.array(g["contact"])
                ax = np.array(g["tip"]) - np.array(g["root"])
                ax /= np.linalg.norm(ax) + 1e-12
                best, bd = None, 1e9
                for k, l in enumerate(r.leads):
                    if k in used:
                        continue
                    e = np.array(l.contact_xy) - gc
                    lat_e, lon_e = abs(e[0] * -ax[1] + e[1] * ax[0]), abs(e @ ax)
                    # 閘門：橫向 < 0.4 pitch（不會配到鄰腳）、縱向 < 0.5 mm
                    if lat_e < 0.4 * pitch_px and lon_e < 0.5 * meta["px_per_mm"] and lat_e < bd:
                        best, bd = k, lat_e
                if best is not None:
                    used.add(best)
                    e = np.array(r.leads[best].contact_xy) - gc
                    lat = abs(e[0] * -ax[1] + e[1] * ax[0])
                    lon = abs(e @ ax)
                    st["recall"].append(1)
                    st["lat_px"].append(lat)
                    st["lon_px"].append(lon)
                    st["lat_mm"].append(lat / meta["px_per_mm"])
                    st["lon_mm"].append(lon / meta["px_per_mm"])
                    st["lat_pitch_frac"].append(lat / pitch_px)
                    if r.ok:
                        st["lat_mm_ok"].append(lat / meta["px_per_mm"])
                else:
                    st["recall"].append(0)
            st["false"].append(len(r.leads) - len(used))
    out = {"synthetic": True, "n_per_pkg": n_per_pkg, "seed": seed, "roi_jitter": jitter, "use_pitch_prior": use_prior,
           "packages": {}}
    for pkg, st in per.items():
        def q(k, p):
            v = st.get(k) or []
            return round(float(np.percentile(v, p)), 4) if v else None

        out["packages"][pkg] = {
            "images": len(st["images"]), "ok_rate": round(float(np.mean(st["ok"])), 3),
            "lead_recall": round(float(np.mean(st["recall"])), 3) if st["recall"] else None,
            "false_leads_per_img": round(float(np.mean(st["false"])), 2) if st["false"] else None,
            "false_leads_on_bga": round(float(np.mean(st["false_leads_on_bga"])), 2) if st["false_leads_on_bga"] else None,
            "lat_px_median": q("lat_px", 50), "lat_px_p95": q("lat_px", 95),
            "lat_mm_median": q("lat_mm", 50), "lat_mm_p95": q("lat_mm", 95),
            "lon_mm_median": q("lon_mm", 50), "lon_mm_p95": q("lon_mm", 95),
            "lat_pitch_frac_p95": q("lat_pitch_frac", 95),
            "lat_mm_p95_when_ok": q("lat_mm_ok", 95),
        }
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description="合成資料上評估 OpenCV 引腳精定位")
    ap.add_argument("--n", type=int, default=40)
    ap.add_argument("--jitter", type=float, default=0.1)
    ap.add_argument("--prior", action="store_true", help="提供 pitch 先驗（模擬 KiCad + 標定比例）")
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    r = evaluate(a.n, jitter=a.jitter, use_prior=a.prior)
    s = json.dumps(r, indent=2, ensure_ascii=False)
    if a.out:
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(s)
    print(s)


if __name__ == "__main__":
    main()
