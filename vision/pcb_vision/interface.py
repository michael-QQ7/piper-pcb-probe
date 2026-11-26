"""視覺模組對外介面（JSON，schema `pcb_vision.observation/0.1`）——未來 ROS 2 包裝層與 pcb_probe 的唯一接點。

單位與座標系（對齊主工程 docs/PCB_PROBE.md）：
  * 影像：像素，原點左上、x 右、y 下，像素中心 = 整數座標。
  * pcb：原點 = 板子左下角、頂面；x 沿板長、y 沿板寬、z = 板面外法線；長度單位 **公尺**（REP 103）。
  * 本模組只輸出 pcb 平面內的 (x, y) 修正；z / 法線仍由 KiCad + 夾具 / 探針觸碰標定決定。

接觸規則（硬性，`apply_contact_rules`）：
  1. 普通 YOLO 框中心（source = bbox_center）永遠不是接觸點 → usable_for_probe = False。
  2. 必須經過 OpenCV 精定位或關鍵點模型，且該步驟自己的品質檢查通過（refine_ok）。
  3. 必須有已標定的影像 → pcb 映射（calibration.status = calibrated）。
  4. 封裝可接觸性：none / unknown 一律不可用；partial（QFN 側焊盤）預設不可用，需任務層明確允許。
  5. 位置不確定度（換算成公尺）必須小於門檻。
  usable_for_probe = True 只表示「可作為視覺修正候選」，是否採用、如何與 KiCad 名義值融合由任務層決定，
  且目前一切結果都只是虛擬 / 離線驗證，不等同真機驗證。
"""

from __future__ import annotations

import datetime as dt
import json
from dataclasses import asdict, dataclass, field

SCHEMA = "pcb_vision.observation/0.1"
SOURCES = ("opencv_refine", "keypoint", "bbox_center")
ACCESSIBLE = ("direct", "partial", "none", "unknown")


@dataclass
class Calibration:
    status: str = "uncalibrated"                    # uncalibrated | calibrated
    H_img_from_pcb: list | None = None              # 3x3，pcb 平面 (x_m, y_m, 1) → 影像 (u, v, 1)
    rmse_px: float | None = None
    m_per_px: float | None = None                   # 板面中心附近的平均比例
    method: str | None = None                       # fiducials | checkerboard | probe_touch | manual
    camera_frame: str = "camera_optical"
    note: str = ""


@dataclass
class Detection:
    id: str
    level: str                                      # L1 | L2 | L3
    cls: str
    score: float
    bbox_xyxy: list[float]
    package: str | None = None
    package_source: str | None = None               # heuristic | model | kicad
    accessible: str = "unknown"
    bbox_center_xy: list[float] | None = None       # 只供顯示 / ROI；**不是**接觸點


@dataclass
class ContactCandidate:
    id: str
    parent_id: str | None
    kind: str                                       # lead | pad | test_point | fiducial | probe_tip
    image_xy: list[float]
    image_std_px: float
    source: str                                     # opencv_refine | keypoint | bbox_center
    refine_ok: bool
    accessible: str = "unknown"
    pcb_xy_m: list[float] | None = None
    quality: dict = field(default_factory=dict)
    usable_for_probe: bool = False
    reasons: list[str] = field(default_factory=list)


@dataclass
class TargetCorrection:
    target_id: str                                  # 例如 TP1、U3.12（來自 KiCad / scenes/*.yaml）
    nominal_pcb_xy_m: list[float]
    observed_pcb_xy_m: list[float] | None
    delta_m: list[float] | None
    residual_after_global_m: float | None
    sigma_m: float | None
    matched_candidate_id: str | None
    status: str                                     # accepted | rejected | no_observation
    reasons: list[str] = field(default_factory=list)


@dataclass
class VisionObservation:
    image_id: str
    image_wh: list[int]
    calibration: Calibration
    detections: list[Detection] = field(default_factory=list)
    contacts: list[ContactCandidate] = field(default_factory=list)
    corrections: list[TargetCorrection] = field(default_factory=list)
    global_correction: dict | None = None           # {model, tx_m, ty_m, theta_rad, scale, inliers, rmse_m}
    models: dict = field(default_factory=dict)      # 權重檔名與 SHA-256
    schema: str = SCHEMA
    stamp_utc: str = field(default_factory=lambda: dt.datetime.now(dt.timezone.utc).isoformat(timespec="milliseconds"))
    disclaimer: str = ("experimental vision output; bbox centers are never probe contacts; "
                       "virtual/offline validation only, not real-robot verified")

    def to_json(self, **kw) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, default=float, **kw)

    @staticmethod
    def from_json(s: str) -> "VisionObservation":
        d = json.loads(s)
        if d.get("schema") != SCHEMA:
            raise ValueError(f"schema 不符：{d.get('schema')} != {SCHEMA}")
        d["calibration"] = Calibration(**d["calibration"])
        d["detections"] = [Detection(**x) for x in d["detections"]]
        d["contacts"] = [ContactCandidate(**x) for x in d["contacts"]]
        d["corrections"] = [TargetCorrection(**x) for x in d["corrections"]]
        return VisionObservation(**d)


@dataclass
class ContactRules:
    max_sigma_m: float = 0.05e-3          # 位置 1σ 上限 50 µm（細間距 0.5 mm 的 1/10）
    allow_partial: bool = False


def apply_contact_rules(c: ContactCandidate, calib: Calibration, rules: ContactRules | None = None) -> ContactCandidate:
    rules = rules or ContactRules()
    reasons = []
    if c.source not in SOURCES:
        reasons.append(f"unknown_source:{c.source}")
    if c.source == "bbox_center":
        reasons.append("bbox_center_is_not_a_contact")
    if not c.refine_ok:
        reasons.append("refine_quality_failed")
    if calib.status != "calibrated" or not calib.H_img_from_pcb:
        reasons.append("uncalibrated")
    if c.accessible in ("none", "unknown"):
        reasons.append(f"not_accessible:{c.accessible}")
    elif c.accessible == "partial" and not rules.allow_partial:
        reasons.append("partial_access_needs_confirmation")
    if calib.m_per_px and c.image_std_px * calib.m_per_px > rules.max_sigma_m:
        reasons.append(f"sigma {c.image_std_px * calib.m_per_px * 1e6:.0f}um > {rules.max_sigma_m * 1e6:.0f}um")
    c.reasons = sorted(set(c.reasons) | set(reasons))
    c.usable_for_probe = not reasons
    return c


def json_schema() -> dict:
    """精簡的 JSON Schema（供 ROS 2 包裝層 / 其他語言驗證）。"""
    num = {"type": "number"}
    xy = {"type": "array", "items": num, "minItems": 2, "maxItems": 2}
    return {
        "$schema": "https://json-schema.org/draft/2020-12/schema", "title": SCHEMA, "type": "object",
        "required": ["schema", "image_id", "image_wh", "calibration", "detections", "contacts", "corrections"],
        "properties": {
            "schema": {"const": SCHEMA},
            "image_id": {"type": "string"}, "image_wh": {"type": "array", "items": {"type": "integer"}},
            "calibration": {"type": "object", "required": ["status"],
                            "properties": {"status": {"enum": ["uncalibrated", "calibrated"]}}},
            "detections": {"type": "array", "items": {"type": "object", "required": ["id", "level", "cls", "score", "bbox_xyxy"],
                                                       "properties": {"level": {"enum": ["L1", "L2", "L3"]},
                                                                      "accessible": {"enum": list(ACCESSIBLE)}}}},
            "contacts": {"type": "array", "items": {"type": "object",
                                                     "required": ["id", "kind", "image_xy", "source", "refine_ok", "usable_for_probe"],
                                                     "properties": {"image_xy": xy, "source": {"enum": list(SOURCES)},
                                                                    "usable_for_probe": {"type": "boolean"}}}},
            "corrections": {"type": "array", "items": {"type": "object", "required": ["target_id", "nominal_pcb_xy_m", "status"],
                                                        "properties": {"status": {"enum": ["accepted", "rejected", "no_observation"]}}}},
        },
    }
