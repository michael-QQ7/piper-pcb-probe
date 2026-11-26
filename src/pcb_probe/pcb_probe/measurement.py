"""電氣量測介面（Measurement Interface）：與運動控制分離，為萬用表、ADC、電阻 / 短路檢測提供統一介面。

  MeasurementInterface        抽象介面：open / close / capabilities / measure(request) → result
  MockMeasurement             模擬量測（本階段唯一可用的後端）：依網路模型產生數值，可注入開路 / 短路故障。
                              **每筆結果都帶 simulated=True、instrument="mock"，不可當成真實硬體量測結果。**
  ScpiDmmMeasurement          預留：SCPI 萬用表（pyvisa），未實作
  AdcMeasurement              預留：ADC 擷取卡，未實作
  make_measurement(cfg)       依設定建立後端
  judge(result, expect)       依期望值 / 容差判定 pass / fail

單臂限制：電壓 / 電阻需要第二個接點。單臂時第二接點是固定參考（request.reference，例如夾具接地彈片接 GND）；
雙臂時第二接點是另一支探針（request.probe_b，預留欄位）。短路檢測 = 兩網路間電阻 < 門檻。
"""

import time
from dataclasses import asdict, dataclass, field

import numpy as np

KINDS = ("voltage", "resistance", "continuity", "short", "adc")
UNITS = {"voltage": "V", "resistance": "ohm", "continuity": "ohm", "short": "ohm", "adc": "count"}


@dataclass
class MeasurementRequest:
    point: str                    # 探測點名稱（KiCad 焊盤 REF.PAD）
    net: str                      # 該點網路
    kind: str = "voltage"         # voltage | resistance | continuity | short | adc
    reference: str = "GND"        # 第二接點（單臂：固定參考網路）
    probe_b: str = ""             # 雙臂預留：第二支探針所在點
    arm: str = "arm0"             # 執行此點的機械臂（雙臂預留）
    contact: dict = field(default_factory=dict)   # 接觸狀態（壓縮量、接觸監測結果）
    meta: dict = field(default_factory=dict)


@dataclass
class MeasurementResult:
    point: str
    net: str
    kind: str
    value: float = None
    unit: str = ""
    status: str = "ok"            # ok | error | skipped
    verdict: str = "n/a"          # pass | fail | n/a（沒有期望值）
    expected: dict = None
    simulated: bool = True        # True = 模擬資料；真實儀器後端必須設 False
    instrument: str = ""
    reference: str = ""
    message: str = ""
    timestamp: str = ""

    def as_dict(self):
        return asdict(self)


class MeasurementInterface:
    """量測後端抽象介面。實作者需設定 simulated / name，並實作 measure()。"""
    name = "abstract"
    simulated = True

    def open(self):
        return True

    def close(self):
        return None

    def capabilities(self):
        return []

    def measure(self, request):
        raise NotImplementedError


def judge(value, expect, kind):
    """期望值判定。expect：{voltage|resistance: 標稱, tolerance: 絕對容差} 或 {max_ohm|min_ohm}。"""
    if expect is None or value is None:
        return "n/a"
    if kind in ("voltage", "adc", "resistance") and kind in expect:
        return "pass" if abs(value - float(expect[kind])) <= float(expect.get("tolerance", 0.0)) else "fail"
    if "max_ohm" in expect and value > float(expect["max_ohm"]):
        return "fail"
    if "min_ohm" in expect and value < float(expect["min_ohm"]):
        return "fail"
    if "max_ohm" in expect or "min_ohm" in expect:
        return "pass"
    return "n/a"


class MockMeasurement(MeasurementInterface):
    """模擬量測：網路模型 nets: {網路: {voltage: V, tolerance: V, resistance: Ω}}。

    faults：{網路: open | short}（open：讀值為浮接雜訊 / 無限大電阻；short：被短到參考網路）。
    雜訊為固定種子的常態分布（可重現）。未定義的網路：電壓 NaN → status=error。
    """
    name = "mock"
    simulated = True

    def __init__(self, nets=None, noise_std=0.001, seed=0, faults=None, short_threshold_ohm=1.0,
                 open_resistance_ohm=1e9, require_contact=True):
        self.nets = dict(nets or {})
        self.noise = float(noise_std)
        self.rng = np.random.default_rng(seed)
        self.faults = dict(faults or {})
        self.short_threshold = float(short_threshold_ohm)
        self.open_r = float(open_resistance_ohm)
        self.require_contact = bool(require_contact)
        self.count = 0
        self.opened = False

    def open(self):
        self.opened = True
        return True

    def close(self):
        self.opened = False

    def capabilities(self):
        return list(KINDS)

    def _expected(self, net, kind):
        m = self.nets.get(net)
        if m is None:
            return None
        if kind in ("voltage", "adc"):
            return {"voltage": m["voltage"], "tolerance": m.get("tolerance", 0.05)} if "voltage" in m else None
        if kind == "resistance" and "resistance" in m:
            return {"resistance": m["resistance"], "tolerance": m.get("resistance_tolerance", m["resistance"] * 0.05)}
        if kind == "continuity":
            return {"max_ohm": m.get("continuity_max_ohm", 5.0)}
        if kind == "short":
            return {"min_ohm": self.short_threshold}
        return None

    def measure(self, request):
        ts = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        base = dict(point=request.point, net=request.net, kind=request.kind, unit=UNITS.get(request.kind, ""),
                    simulated=True, instrument="mock", reference=request.reference, timestamp=ts)
        if not self.opened:
            return MeasurementResult(**base, status="error", message="量測介面未開啟（open() 未呼叫）")
        if request.kind not in KINDS:
            return MeasurementResult(**base, status="error", message=f"不支援的量測類型 {request.kind}")
        if self.require_contact and not request.contact.get("in_contact", False):
            return MeasurementResult(**base, status="skipped", message="接觸未確認，不量測")
        self.count += 1
        fault = self.faults.get(request.net)
        model = self.nets.get(request.net)
        ref_v = float(self.nets.get(request.reference, {}).get("voltage", 0.0))
        value, msg = None, "模擬值（非實測）"
        if request.kind in ("voltage", "adc"):
            if fault == "open":
                value, msg = float(self.rng.normal(0.0, 0.2)), "模擬故障：開路（浮接）"
            elif fault == "short":
                value, msg = ref_v + float(self.rng.normal(0.0, self.noise)), "模擬故障：短路到參考網路"
            elif model is None or "voltage" not in model:
                return MeasurementResult(**base, status="error", message=f"網路模型沒有 {request.net} 的電壓")
            else:
                value = float(model["voltage"]) - ref_v + float(self.rng.normal(0.0, self.noise))
            if request.kind == "adc":
                value = round(value / 3.3 * 4095)
        else:
            if fault == "open":
                value, msg = self.open_r, "模擬故障：開路"
            elif fault == "short" or request.net == request.reference:
                value = abs(float(self.rng.normal(0.05, 0.01)))
                msg = "模擬故障：短路" if fault == "short" else "同網路"
            elif model is not None and "resistance" in model:
                value = float(model["resistance"]) * (1 + float(self.rng.normal(0.0, 0.002)))
            else:
                value = self.open_r
        expect = self._expected(request.net, request.kind)
        verdict = judge(value, expect, request.kind)
        return MeasurementResult(**base, value=value, status="ok", verdict=verdict, expected=expect, message=msg)


class ScpiDmmMeasurement(MeasurementInterface):
    """預留：SCPI 萬用表（例如經 pyvisa 連接 USB-TMC / LAN）。本階段未實作，也不安裝 pyvisa。"""
    name = "scpi_dmm"
    simulated = False

    def __init__(self, resource="", **kwargs):
        self.resource = resource
        self.kwargs = kwargs

    def open(self):
        raise NotImplementedError("SCPI 萬用表後端尚未實作（預留：resource 位址、量程、NPLC、觸發設定）")

    def measure(self, request):
        raise NotImplementedError("SCPI 萬用表後端尚未實作")


class AdcMeasurement(MeasurementInterface):
    """預留：ADC 擷取（例如 RDK 板上 ADC 或 USB DAQ）。本階段未實作。"""
    name = "adc"
    simulated = False

    def __init__(self, device="", **kwargs):
        self.device = device

    def open(self):
        raise NotImplementedError("ADC 後端尚未實作（預留：裝置、通道、參考電壓、取樣數）")

    def measure(self, request):
        raise NotImplementedError("ADC 後端尚未實作")


BACKENDS = {"mock": MockMeasurement, "scpi_dmm": ScpiDmmMeasurement, "adc": AdcMeasurement}


def make_measurement(cfg):
    """cfg：{backend: mock, nets: {...}, noise_std, seed, faults, ...}。"""
    cfg = dict(cfg or {})
    backend = cfg.pop("backend", "mock")
    for k in ("kind_default", "reference_net", "name", "description"):
        cfg.pop(k, None)
    if backend not in BACKENDS:
        raise ValueError(f"未知的量測後端 {backend}；可用 {sorted(BACKENDS)}")
    return BACKENDS[backend](**cfg)
