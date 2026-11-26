"""COCO / Pascal VOC / YOLO（detect、pose）格式互轉。

YOLO detect：每行 `cls xc yc w h`（0–1 正規化）。
YOLO pose  ：每行 `cls xc yc w h  x1 y1 v1  x2 y2 v2 ...`（kpt_shape = [K, 3]）。
COCO       ：bbox = [x, y, w, h]（像素，左上角）；keypoints = [x1, y1, v1, ...]。
VOC        ：<object><name/><bndbox><xmin/>…</bndbox></object>，像素、xmin/ymin 1-based 慣例（讀寫時 ±1 不做修正，
             以浮點保存；多數工具直接當 0-based 使用，差異 < 1 px，在報告中說明即可）。
"""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

from .records import Ann, Sample, image_size

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


# ------------------------------------------------------------------ COCO
def read_coco(json_path: Path, image_dir: Path | None = None, source: str = "", split: str = "") -> list[Sample]:
    json_path = Path(json_path)
    image_dir = Path(image_dir) if image_dir else json_path.parent
    d = json.loads(json_path.read_text())
    cats = {c["id"]: c["name"] for c in d.get("categories", [])}
    kp_names = {c["id"]: c.get("keypoints") for c in d.get("categories", [])}
    by_img: dict[int, list[Ann]] = {im["id"]: [] for im in d["images"]}
    for a in d.get("annotations", []):
        x, y, w, h = a["bbox"]
        kps = None
        if a.get("keypoints"):
            k = a["keypoints"]
            kps = [(float(k[i]), float(k[i + 1]), int(k[i + 2])) for i in range(0, len(k), 3)]
        attrs = {}
        if a.get("iscrowd"):
            attrs["iscrowd"] = 1
        by_img.setdefault(a["image_id"], []).append(
            Ann(cats[a["category_id"]], (float(x), float(y), float(x + w), float(y + h)), kps, attrs)
        )
    out = []
    for im in d["images"]:
        out.append(
            Sample(image_dir / im["file_name"], int(im["width"]), int(im["height"]), by_img.get(im["id"], []),
                   source=source, split=split)
        )
    return out


def write_coco(samples: list[Sample], json_path: Path, class_names: list[str], rel_to: Path | None = None,
               keypoint_names: list[str] | None = None) -> None:
    json_path = Path(json_path)
    cats = [{"id": i, "name": n, "supercategory": "pcb"} for i, n in enumerate(class_names)]
    if keypoint_names:
        for c in cats:
            c["keypoints"] = keypoint_names
    cid = {n: i for i, n in enumerate(class_names)}
    images, anns = [], []
    aid = 1
    for iid, s in enumerate(samples, start=1):
        fn = str(Path(s.path).relative_to(rel_to)) if rel_to else Path(s.path).name
        images.append({"id": iid, "file_name": fn, "width": s.width, "height": s.height})
        for a in s.anns:
            if a.cls not in cid:
                continue
            x0, y0, x1, y1 = a.bbox
            rec = {"id": aid, "image_id": iid, "category_id": cid[a.cls], "bbox": [x0, y0, x1 - x0, y1 - y0],
                   "area": a.area, "iscrowd": int(a.attrs.get("iscrowd", 0))}
            if a.keypoints:
                rec["keypoints"] = [v for kp in a.keypoints for v in (kp[0], kp[1], int(kp[2]))]
                rec["num_keypoints"] = sum(1 for kp in a.keypoints if kp[2] > 0)
            anns.append(rec)
            aid += 1
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps({"images": images, "annotations": anns, "categories": cats}))


# ------------------------------------------------------------------ VOC
def read_voc(xml_path: Path, image_dir: Path | None = None, source: str = "") -> Sample:
    xml_path = Path(xml_path)
    root = ET.parse(xml_path).getroot()
    fn = root.findtext("filename") or (xml_path.stem + ".jpg")
    image_dir = Path(image_dir) if image_dir else xml_path.parent
    size = root.find("size")
    w = int(float(size.findtext("width"))) if size is not None else 0
    h = int(float(size.findtext("height"))) if size is not None else 0
    p = image_dir / fn
    if (w == 0 or h == 0) and p.exists():
        w, h = image_size(p)
    anns = []
    for o in root.iter("object"):
        bb = o.find("bndbox")
        box = tuple(float(bb.findtext(k)) for k in ("xmin", "ymin", "xmax", "ymax"))
        attrs = {}
        if o.findtext("difficult") in ("1", "true"):
            attrs["difficult"] = 1
        anns.append(Ann(o.findtext("name").strip(), box, None, attrs))
    return Sample(p, w, h, anns, source=source)


def write_voc(sample: Sample, xml_path: Path) -> None:
    root = ET.Element("annotation")
    ET.SubElement(root, "filename").text = Path(sample.path).name
    size = ET.SubElement(root, "size")
    for k, v in (("width", sample.width), ("height", sample.height), ("depth", 3)):
        ET.SubElement(size, k).text = str(v)
    for a in sample.anns:
        o = ET.SubElement(root, "object")
        ET.SubElement(o, "name").text = a.cls
        ET.SubElement(o, "difficult").text = str(int(a.attrs.get("difficult", 0)))
        bb = ET.SubElement(o, "bndbox")
        for k, v in zip(("xmin", "ymin", "xmax", "ymax"), a.bbox):
            ET.SubElement(bb, k).text = f"{v:.2f}"
    Path(xml_path).parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(xml_path, encoding="utf-8")


# ------------------------------------------------------------------ YOLO
def yolo_line(a: Ann, cls_id: int, w: int, h: int, kpt_count: int = 0) -> str:
    x0, y0, x1, y1 = a.bbox
    vals = [(x0 + x1) / 2 / w, (y0 + y1) / 2 / h, (x1 - x0) / w, (y1 - y0) / h]
    s = f"{cls_id} " + " ".join(f"{min(max(v, 0.0), 1.0):.6f}" for v in vals)
    if kpt_count:
        kps = list(a.keypoints or [])
        kps += [(0.0, 0.0, 0)] * (kpt_count - len(kps))
        for x, y, v in kps[:kpt_count]:
            if v == 0:
                s += " 0 0 0"
            else:
                s += f" {min(max(x / w, 0.0), 1.0):.6f} {min(max(y / h, 0.0), 1.0):.6f} {int(v)}"
    return s


def write_yolo_label(sample: Sample, label_path: Path, class_names: list[str], kpt_count: int = 0) -> int:
    cid = {n: i for i, n in enumerate(class_names)}
    lines = [yolo_line(a, cid[a.cls], sample.width, sample.height, kpt_count) for a in sample.anns if a.cls in cid]
    Path(label_path).parent.mkdir(parents=True, exist_ok=True)
    Path(label_path).write_text("\n".join(lines) + ("\n" if lines else ""))
    return len(lines)


def read_yolo_label(label_path: Path, class_names: list[str], w: int, h: int, kpt_count: int = 0) -> list[Ann]:
    anns = []
    p = Path(label_path)
    if not p.exists():
        return anns
    for ln in p.read_text().splitlines():
        t = ln.split()
        if not t:
            continue
        c = int(float(t[0]))
        xc, yc, bw, bh = (float(v) for v in t[1:5])
        box = ((xc - bw / 2) * w, (yc - bh / 2) * h, (xc + bw / 2) * w, (yc + bh / 2) * h)
        kps = None
        if kpt_count and len(t) >= 5 + 3 * kpt_count:
            kps = [(float(t[5 + 3 * i]) * w, float(t[6 + 3 * i]) * h, int(float(t[7 + 3 * i]))) for i in range(kpt_count)]
        name = class_names[c] if c < len(class_names) else f"cls{c}"
        anns.append(Ann(name, box, kps))
    return anns


def label_path_for(image_path: Path) -> Path:
    """Ultralytics 慣例：.../images/xxx.jpg → .../labels/xxx.txt。"""
    p = Path(image_path)
    parts = list(p.parts)
    for i in range(len(parts) - 1, -1, -1):
        if parts[i] == "images":
            parts[i] = "labels"
            break
    return Path(*parts).with_suffix(".txt")


def read_yolo_dir(images_dir: Path, class_names: list[str], kpt_count: int = 0, source: str = "",
                  split: str = "") -> list[Sample]:
    out = []
    for p in sorted(Path(images_dir).iterdir()):
        if p.suffix.lower() not in IMG_EXTS:
            continue
        w, h = image_size(p)
        out.append(Sample(p, w, h, read_yolo_label(label_path_for(p), class_names, w, h, kpt_count),
                          source=source, split=split))
    return out


def write_data_yaml(path: Path, root: Path, class_names: list[str], splits=("train", "val", "test"),
                    kpt_shape: list[int] | None = None, flip_idx: list[int] | None = None, extra: dict | None = None) -> None:
    import yaml

    d = {"path": str(Path(root).resolve())}
    for s in splits:
        d[s] = f"images/{s}"
    d["names"] = {i: n for i, n in enumerate(class_names)}
    if kpt_shape:
        d["kpt_shape"] = kpt_shape
        d["flip_idx"] = flip_idx if flip_idx is not None else list(range(kpt_shape[0]))
    if extra:
        d.update(extra)
    Path(path).write_text(yaml.safe_dump(d, allow_unicode=True, sort_keys=False))
