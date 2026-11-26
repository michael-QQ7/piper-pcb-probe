#!/usr/bin/env python3
"""用 KiCad 官方 pcbnew Python API 產生演示 PCB 與「KiCad 自己算出的」焊盤參考座標。

需要安裝 KiCad（實測 KiCad 7.0.11，Ubuntu 24.04 `apt install kicad`）；**不是**執行期依賴，
只在更新演示板時執行。產物：

  src/pcb_probe/config/boards/pcb_demo.kicad_pcb        演示板（KiCad 7 格式 20221018，KiCad 7/8/9 皆可開啟）
  src/pcb_probe/test/data/pcb_demo_pcbnew_pads.json     pcbnew 重新載入後讀出的每個焊盤全域座標 / 角度 / 網路 / 層
  src/pcb_probe/test/data/legacy_v5.kicad_pcb           （若存在）KiCad 5 格式小板 → 同樣輸出 legacy_v5_pcbnew_pads.json

pcb_probe 的 KiCad 解析器（pcb_probe/kicad_pcb.py）不依賴 KiCad，測試以這份 JSON 作為獨立參考。

板子與第二階段場景 config/scenes/pcb_demo.yaml 一致：100 × 80 × 1.6 mm，PCB 座標原點 = 板左下角；
KiCad 座標（y 向下）原點放在 (100, 130) mm，所以 x_k = 100 + x_pcb、y_k = 130 − y_pcb。
C1（Ø8 電解電容）與 J1（1×4 排針）的位置對應場景中的高元件碰撞模型 wc_c1 / wc_j1。

  /usr/bin/python3 tools/kicad/make_demo_board.py
"""

import json
import os
import sys

import pcbnew

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
BOARD_OUT = os.path.join(ROOT, "src/pcb_probe/config/boards/pcb_demo.kicad_pcb")
DATA_DIR = os.path.join(ROOT, "src/pcb_probe/test/data")
X0, Y0 = 100.0, 130.0          # 板左下角的 KiCad 座標（mm）
W, H = 100.0, 80.0


def mm(v):
    return pcbnew.FromMM(float(v))


def vec(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def kxy(x_pcb, y_pcb):
    """PCB 座標（mm，y 向上，原點板左下角）→ KiCad 座標（mm，y 向下）。"""
    return X0 + x_pcb, Y0 - y_pcb


def layerset(*layers):
    ls = pcbnew.LSET()
    for layer in layers:
        ls.AddLayer(layer)
    return ls


class Builder:
    def __init__(self):
        self.b = pcbnew.BOARD()
        self.b.GetDesignSettings().SetBoardThickness(mm(1.6))
        # 鑽孔 / 貼片原點（aux axis origin）放在板左下角，供解析器的 origin: aux_axis 選項測試
        self.b.GetDesignSettings().SetAuxOrigin(vec(X0, Y0))
        self.nets = {}

    def net(self, name):
        if not name:
            return None
        if name not in self.nets:
            n = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(n)
            self.nets[name] = n
        return self.nets[name]

    def outline(self):
        r = pcbnew.PCB_SHAPE(self.b)
        r.SetShape(pcbnew.SHAPE_T_RECT)
        r.SetStart(vec(X0, Y0 - H))
        r.SetEnd(vec(X0 + W, Y0))
        r.SetLayer(pcbnew.Edge_Cuts)
        r.SetWidth(mm(0.1))
        self.b.Add(r)

    def footprint(self, lib, name, ref, value, pcb_xy, angle, pads, attrs=pcbnew.FP_SMD, bottom=False, paste=True):
        """pads: [(number, kind, shape, (x, y) 封裝局部 mm, (w, h), drill, net, pad_angle_rel)]

        封裝先放在原點、0° 建立焊盤，再由 KiCad 自己移動 / 旋轉 / 翻面（FOOTPRINT::Flip），
        確保座標轉換完全是 KiCad 的行為。
        """
        fp = pcbnew.FOOTPRINT(self.b)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(value)
        fp.SetAttributes(attrs)
        for number, kind, shape, (px, py), (sw, sh), drill, net, prot in pads:
            p = pcbnew.PAD(fp)
            p.SetNumber(number)
            p.SetAttribute(kind)
            p.SetShape(shape)
            p.SetSize(vec(sw, sh))
            if shape == pcbnew.PAD_SHAPE_ROUNDRECT:
                p.SetRoundRectRadiusRatio(0.25)
            if kind == pcbnew.PAD_ATTRIB_SMD:
                p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Paste, pcbnew.F_Mask) if paste
                              else layerset(pcbnew.F_Cu, pcbnew.F_Mask))   # 測試點 / 基準點不上錫膏
            elif kind == pcbnew.PAD_ATTRIB_PTH:
                p.SetLayerSet(pcbnew.PAD.PTHMask())
                p.SetDrillSize(vec(drill, drill))
            else:
                p.SetLayerSet(pcbnew.PAD.UnplatedHoleMask())
                p.SetDrillSize(vec(drill, drill))
            if prot:
                p.SetOrientationDegrees(prot)
            n = self.net(net)
            if n is not None:
                p.SetNet(n)
            fp.Add(p)
            # 封裝仍在原點、0°：局部座標 pos0 = 絕對座標。KiCad 7 的 SetPosition 不會更新 pos0，兩者都設，
            # 之後的 SetPosition / SetOrientation / Flip 由 KiCad 依 pos0 重新計算焊盤絕對位置
            p.SetPos0(vec(px, py))
            p.SetPosition(vec(px, py))
        kx, ky = kxy(*pcb_xy)
        fp.SetPosition(vec(kx, ky))
        if angle:
            fp.SetOrientationDegrees(angle)
        if bottom:
            # KiCad 自己的翻面：焊盤層、局部座標鏡射、角度都由 KiCad 處理
            fp.Flip(fp.GetPosition(), False)
        self.b.Add(fp)
        return fp


def build(path):
    k = Builder()
    k.outline()
    SMD, PTH, NPTH = pcbnew.PAD_ATTRIB_SMD, pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH
    CIRC, RECT, OVAL, RR = (pcbnew.PAD_SHAPE_CIRCLE, pcbnew.PAD_SHAPE_RECT, pcbnew.PAD_SHAPE_OVAL,
                            pcbnew.PAD_SHAPE_ROUNDRECT)

    # 視覺 / 探針觸碰標定用基準點（Ø1 mm 銅、無網路）
    for ref, xy in (("FID1", (5, 5)), ("FID2", (95, 5)), ("FID3", (5, 75))):
        k.footprint("Fiducial", "Fiducial_1mm_Mask2mm", ref, "Fiducial", xy, 0,
                    [("", SMD, CIRC, (0, 0), (1.0, 1.0), 0, None, 0)],
                    attrs=pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_BOM, paste=False)
    # 測試點（與 scenes/pcb_demo.yaml 的 TP1–TP4 同位置）+ 一個背面測試點
    for ref, xy, net, bottom in (("TP1", (50, 40), "+3V3", False), ("TP2", (20, 15), "GND", False),
                                 ("TP3", (75, 60), "SIG_A", False), ("TP4", (88, 45), "VIN", False),
                                 ("TP5", (30, 50), "SIG_B", True)):
        k.footprint("TestPoint", "TestPoint_Pad_D1.5mm", ref, "TestPoint", xy, 0,
                    [("1", SMD, CIRC, (0, 0), (1.5, 1.5), 0, net, 0)], bottom=bottom, paste=False)
    r0603 = lambda n1, n2: [("1", SMD, RR, (-0.825, 0), (0.8, 0.95), 0, n1, 0),   # noqa: E731
                            ("2", SMD, RR, (0.825, 0), (0.8, 0.95), 0, n2, 0)]
    k.footprint("Resistor_SMD", "R_0603_1608Metric", "R1", "10k", (30, 30), 0, r0603("+3V3", "SIG_A"))
    k.footprint("Resistor_SMD", "R_0603_1608Metric", "R2", "4k7", (62, 20), 90, r0603("SIG_A", "GND"))
    k.footprint("Resistor_SMD", "R_0603_1608Metric", "R3", "1k", (70, 30), 0, r0603("SIG_B", "GND"), bottom=True)
    # SOIC-8 旋轉 45°（任意角度）
    soic_nets = ["/MCU/RESET", "SIG_A", "SIG_B", "GND", "unconnected-(U1-NC-Pad5)", "SIG_B", "+3V3", "+3V3"]
    soic = []
    for i in range(8):
        x = -2.475 if i < 4 else 2.475
        y = (-1.905 + 1.27 * i) if i < 4 else (1.905 - 1.27 * (i - 4))
        soic.append((str(i + 1), SMD, RR, (x, y), (1.95, 0.6), 0, soic_nets[i], 0))
    k.footprint("Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", "U1", "MCU", (55, 62), 45, soic)
    # SOT-23 在背面、旋轉 30°（非對稱封裝，用來驗證翻面鏡射）
    k.footprint("Package_TO_SOT_SMD", "SOT-23", "Q1", "2N7002", (40, 45), 30,
                [("1", SMD, RR, (-1.1375, 0.95), (1.325, 0.6), 0, "SIG_B", 0),
                 ("2", SMD, RR, (-1.1375, -0.95), (1.325, 0.6), 0, "GND", 0),
                 ("3", SMD, RR, (1.1375, 0), (1.325, 0.6), 0, "/MCU/RESET", 0)], bottom=True)
    # 高元件：C1（Ø8 電解，封裝原點在 1 腳，本體中心 = 場景 wc_c1 (35, 60)）、J1（1×4 排針，中心 = wc_j1 (85, 25)）
    k.footprint("Capacitor_THT", "CP_Radial_D8.0mm_P3.50mm", "C1", "100u", (33.25, 60), 0,
                [("1", PTH, RECT, (0, 0), (1.6, 1.6), 0.8, "VIN", 0),
                 ("2", PTH, CIRC, (3.5, 0), (1.6, 1.6), 0.8, "GND", 0)], attrs=pcbnew.FP_THROUGH_HOLE)
    j1 = [("1", PTH, RECT, (0, 0), (1.7, 1.7), 1.0, "VIN", 0)]
    for i, net in enumerate(("GND", "SIG_A", "SIG_B"), start=2):
        j1.append((str(i), PTH, OVAL, (0, 2.54 * (i - 1)), (1.7, 1.7), 1.0, net, 0))
    k.footprint("Connector_PinHeader_2.54mm", "PinHeader_1x04_P2.54mm_Vertical", "J1", "PWR",
                (85, 28.81), 0, j1, attrs=pcbnew.FP_THROUGH_HOLE)
    # 安裝孔（NPTH，不可探測）
    k.footprint("MountingHole", "MountingHole_3.2mm_M3", "H1", "MountingHole", (92, 72), 0,
                [("", NPTH, CIRC, (0, 0), (3.2, 3.2), 3.2, None, 0)],
                attrs=pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    pcbnew.SaveBoard(path, k.b)


def dump_pads(path):
    """重新載入檔案，由 pcbnew 讀出每個焊盤的全域座標（KiCad 座標，mm）。"""
    b = pcbnew.LoadBoard(path)
    out = {"kicad_version": pcbnew.Version(), "file": os.path.basename(path),
           "board_thickness_mm": pcbnew.ToMM(b.GetDesignSettings().GetBoardThickness()),
           "edge_bbox_mm": None, "footprints": []}
    bb = b.GetBoardEdgesBoundingBox()
    out["edge_bbox_mm"] = [pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()),
                           pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom())]
    for fp in b.GetFootprints():
        pos = fp.GetPosition()
        f = {"ref": fp.GetReference(), "layer": fp.GetLayerName(),
             "x": pcbnew.ToMM(pos.x), "y": pcbnew.ToMM(pos.y), "angle_deg": fp.GetOrientationDegrees(),
             "pads": []}
        for p in fp.Pads():
            pp = p.GetPosition()
            cu = [n for n in ("F.Cu", "B.Cu") if p.IsOnLayer(b.GetLayerID(n))]
            f["pads"].append({"number": p.GetNumber(), "x": pcbnew.ToMM(pp.x), "y": pcbnew.ToMM(pp.y),
                              "angle_deg": p.GetOrientationDegrees(), "net": p.GetNetname(),
                              "copper": cu, "size": [pcbnew.ToMM(p.GetSize().x), pcbnew.ToMM(p.GetSize().y)]})
        out["footprints"].append(f)
    out["footprints"].sort(key=lambda f: f["ref"])
    return out


def main():
    build(BOARD_OUT)
    os.makedirs(DATA_DIR, exist_ok=True)
    jobs = [(BOARD_OUT, os.path.join(DATA_DIR, "pcb_demo_pcbnew_pads.json"))]
    legacy = os.path.join(DATA_DIR, "legacy_v5.kicad_pcb")
    if os.path.isfile(legacy):
        jobs.append((legacy, os.path.join(DATA_DIR, "legacy_v5_pcbnew_pads.json")))
    for src, dst in jobs:
        with open(dst, "w", encoding="utf-8") as f:
            json.dump(dump_pads(src), f, ensure_ascii=False, indent=1)
            f.write("\n")
        print(f"{os.path.relpath(src, ROOT)} → {os.path.relpath(dst, ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
