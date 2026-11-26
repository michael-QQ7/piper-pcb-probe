"""執行模式與安全聯鎖、接觸監測介面。純 Python，不依賴 ROS（ROS 端由 moveit_io 提供硬體元件清單）。

執行模式：
  dry_run   只規劃與驗證，不送出任何軌跡（預設）
  sim       送出軌跡，但**只有在 ros2_control 全部硬體元件都是允許的模擬外掛**（mock_components/GenericSystem）時才放行
  hardware  真機。本階段一律拒絕：未經驗證的程式不得驅動真實機械臂接觸 PCB。
            日後放行至少需要：設定 allow_hardware、環境變數確認字串、非模擬的接觸監測（力 / 電流 / 柔順開關）
            與力上限，並先完成標定與無 PCB 的空跑驗證（見 docs/PCB_PROBE.md）。

接觸監測（ContactMonitor）：
  SimulatedContactMonitor  依針尖 FK 判定接觸（針尖到達板面以下 = 接觸），只用於虛擬環境
  ForceContactMonitor      預留：力 / 力矩感測器門檻（未實作）
  CurrentContactMonitor    預留：關節電流門檻（未實作）
  SwitchContactMonitor     預留：柔順機構行程開關 / 彈簧探針到位訊號（未實作）
"""

import os

MODES = ("dry_run", "sim", "hardware")
DEFAULT_SIM_PLUGINS = ("mock_components/GenericSystem", "fake_components/GenericSystem")
HARDWARE_ENV = "PCB_PROBE_ALLOW_HARDWARE"
HARDWARE_ENV_VALUE = "I_ACCEPT_REAL_CONTACT_RISK"


class SafetyDecision:
    def __init__(self, allowed, code, message, details=None):
        self.allowed = allowed
        self.code = code
        self.message = message
        self.details = details or {}

    def as_dict(self):
        return {"allowed": self.allowed, "code": self.code, "message": self.message, "details": self.details}


def authorize(mode, components, safety_cfg=None, contact_monitor=None):
    """決定是否允許送出軌跡。components：[{name, type, plugin, state}]；None = 無法查詢。

    回傳 SafetyDecision。code：OK | HARDWARE_NOT_ALLOWED | SAFETY_CHECK_FAILED | CONFIG_INVALID。
    """
    cfg = dict(safety_cfg or {})
    allowed_plugins = tuple(cfg.get("allowed_sim_plugins", DEFAULT_SIM_PLUGINS))
    if mode not in MODES:
        return SafetyDecision(False, "CONFIG_INVALID", f"未知的執行模式 {mode}；可用 {MODES}")
    if mode == "dry_run":
        return SafetyDecision(True, "OK", "dry_run：只規劃與驗證，不送出軌跡", {"mode": mode})
    if mode == "hardware":
        reasons = ["第三階段只允許模擬與 dry-run，真機接觸流程尚未驗證"]
        if not cfg.get("allow_hardware", False):
            reasons.append("設定 safety.allow_hardware 未開啟")
        if os.environ.get(HARDWARE_ENV) != HARDWARE_ENV_VALUE:
            reasons.append(f"環境變數 {HARDWARE_ENV} 未設定確認字串")
        if contact_monitor is None or getattr(contact_monitor, "simulated", True):
            reasons.append("沒有真實接觸監測（力 / 電流 / 柔順開關）")
        return SafetyDecision(False, "HARDWARE_NOT_ALLOWED", "；".join(reasons), {"mode": mode})
    # sim：必須確認硬體全為模擬外掛
    if components is None:
        return SafetyDecision(False, "SAFETY_CHECK_FAILED",
                              "無法取得 ros2_control 硬體元件清單，不能確認是模擬硬體", {"mode": mode})
    if not components:
        return SafetyDecision(False, "SAFETY_CHECK_FAILED", "ros2_control 沒有任何硬體元件", {"mode": mode})
    bad = [c for c in components if c.get("plugin") not in allowed_plugins]
    if bad:
        return SafetyDecision(False, "HARDWARE_NOT_ALLOWED",
                              f"偵測到非模擬硬體外掛 {[(c['name'], c.get('plugin')) for c in bad]}；sim 模式只允許 "
                              f"{list(allowed_plugins)}", {"mode": mode, "components": components})
    return SafetyDecision(True, "OK", "全部硬體元件為模擬外掛", {"mode": mode, "components": components})


class ContactMonitor:
    """接觸監測介面。check(state) → {in_contact, source, simulated, ...}。"""
    simulated = True
    kind = "abstract"

    def check(self, state):
        raise NotImplementedError


class SimulatedContactMonitor(ContactMonitor):
    """虛擬接觸：state["tip_gap_m"] ≤ threshold（預設 0 = 針尖到達或低於板面）視為接觸。"""
    simulated = True
    kind = "simulated_geometry"

    def __init__(self, threshold_m=0.0, max_compression_m=None):
        self.threshold = float(threshold_m)
        self.max_compression = max_compression_m

    def check(self, state):
        gap = float(state["tip_gap_m"])
        ok = gap <= self.threshold + 1e-6
        out = {"in_contact": ok, "source": self.kind, "simulated": True, "tip_gap_m": gap,
               "compression_m": max(0.0, -gap)}
        if self.max_compression is not None and -gap > self.max_compression + 1e-6:
            out.update(in_contact=False, over_compression=True)
        return out


class ForceContactMonitor(ContactMonitor):
    """預留：力感測器（例如腕部六軸力感測或探針座荷重元）。"""
    simulated = False
    kind = "force"

    def __init__(self, threshold_n=1.0, limit_n=3.0, topic=""):
        self.threshold_n, self.limit_n, self.topic = threshold_n, limit_n, topic

    def check(self, state):
        raise NotImplementedError("力感測接觸監測尚未實作（預留：WrenchStamped topic、接觸門檻、力上限停止）")


class CurrentContactMonitor(ContactMonitor):
    """預留：關節電流 / 力矩估測（需真機驅動回授）。"""
    simulated = False
    kind = "joint_current"

    def check(self, state):
        raise NotImplementedError("關節電流接觸監測尚未實作")


class SwitchContactMonitor(ContactMonitor):
    """預留：柔順機構行程開關 / 彈簧探針到位訊號（數位輸入）。"""
    simulated = False
    kind = "switch"

    def check(self, state):
        raise NotImplementedError("柔順機構開關接觸監測尚未實作")
