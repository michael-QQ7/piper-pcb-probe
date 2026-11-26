"""KiCad 解析結果的 SVG 視覺化（不依賴 matplotlib；瀏覽器、VS Code 都能直接開）。

畫面與 KiCad 頂視圖同向（直接用 KiCad 座標繪製，y 向下），另外畫出本專案 pcb 座標系
（原點、+x 紅、+y 綠，y 向上），讓人眼比對「KiCad 畫面 ↔ 解析出的 pcb 座標」。

  正面 SMD 紅、反面 SMD 藍（虛線框）、THT 金、NPTH 灰；選中的焊盤加黑框並標名稱 / 網路 / 座標，
  可選疊加探測順序（序號 + 路徑）。
"""

import html
import math

COLORS = {"top": "#c8372d", "bottom": "#2f62c9", "both": "#c9a227", "none": "#9a9a9a"}


def _pad_shape(p, stroke="none", sw=0.0, dash=False, fill=None, opacity=0.85):
    x, y = p.kicad_xy
    w, h = p.size
    col = fill or COLORS.get(p.side, "#888")
    if p.pad_type == "np_thru_hole":
        col = "none"
        stroke, sw = "#777", 0.12
    tr = f' transform="rotate({-p.angle:.6f} {x:.6f} {y:.6f})"' if abs(p.angle) > 1e-9 else ""
    extra = f' stroke="{stroke}" stroke-width="{sw}"' + (' stroke-dasharray="0.3 0.2"' if dash else "")
    if p.shape == "circle":
        return f'<circle cx="{x:.6f}" cy="{y:.6f}" r="{w / 2:.6f}" fill="{col}" fill-opacity="{opacity}"{extra}/>'
    rx = min(w, h) / 2 if p.shape == "oval" else (min(w, h) * 0.25 if p.shape == "roundrect" else 0.0)
    return (f'<rect x="{x - w / 2:.6f}" y="{y - h / 2:.6f}" width="{w:.6f}" height="{h:.6f}" rx="{rx:.6f}" '
            f'fill="{col}" fill-opacity="{opacity}"{extra}{tr}/>')


STATE_COLORS = {"reachable": "#1a9e3a", "unreachable": "#d11", "pass": "#1a9e3a", "fail": "#d11",
                "refused": "#b010b0", "planned": "#1f6fd1", "error": "#ff7a00", "measured": "#1a9e3a"}


def board_svg(board, selected=None, order=None, title="", px_per_mm=8.0, margin_mm=8.0, labels=True, states=None):
    """回傳 SVG 字串。selected：要標示的焊盤（Pad list）；order：探測順序（焊盤名稱 list）；
    states：{焊盤名: reachable|unreachable|pass|fail|refused|planned|error} → 標示框顏色。"""
    states = states or {}
    x0, y0, x1, y1 = board.outline_bbox_kicad()
    x0 -= margin_mm
    y0 -= margin_mm + 6
    x1 += margin_mm
    y1 += margin_mm
    w, h = x1 - x0, y1 - y0
    sel = {p.name for p in (selected or [])}
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{x0:.3f} {y0:.3f} {w:.3f} {h:.3f}" '
           f'width="{w * px_per_mm:.0f}" height="{h * px_per_mm:.0f}" font-family="DejaVu Sans, Arial, sans-serif">',
           f'<rect x="{x0}" y="{y0}" width="{w}" height="{h}" fill="#ffffff"/>']
    # 板框
    for pl in board.edge_polylines:
        pts = " ".join(f"{a:.4f},{b:.4f}" for a, b in pl)
        out.append(f'<polyline points="{pts}" fill="none" stroke="#d6b600" stroke-width="0.25"/>')
    bx0, by0, bx1, by1 = board.outline_bbox_kicad()
    out.append(f'<rect x="{bx0}" y="{by0}" width="{bx1 - bx0}" height="{by1 - by0}" fill="#0b5d1e" fill-opacity="0.12"/>')
    # 封裝中心與方向
    for fp in board.footprints:
        fx, fy = fp.kicad_xy
        a = math.radians(fp.angle)
        dx, dy = 1.5 * math.cos(a), -1.5 * math.sin(a)
        col = "#555" if fp.side == "top" else "#2f62c9"
        out.append(f'<line x1="{fx:.4f}" y1="{fy:.4f}" x2="{fx + dx:.4f}" y2="{fy + dy:.4f}" stroke="{col}" '
                   f'stroke-width="0.12"/><circle cx="{fx:.4f}" cy="{fy:.4f}" r="0.25" fill="none" stroke="{col}" '
                   f'stroke-width="0.1"/>')
        if labels:
            side = "" if fp.side == "top" else " (B)"
            out.append(f'<text x="{fx + 0.6:.3f}" y="{fy - 1.2:.3f}" font-size="1.4" fill="{col}">'
                       f'{html.escape(fp.ref + side)}</text>')
    # 焊盤：反面先畫（被正面蓋住時仍看得到輪廓）
    pads = sorted(board.pads(), key=lambda p: 0 if p.side == "bottom" else 1)
    for p in pads:
        out.append(_pad_shape(p, dash=p.side == "bottom", stroke="#1d3f8a" if p.side == "bottom" else "none",
                              sw=0.1 if p.side == "bottom" else 0.0))
    for p in pads:
        if p.name in sel:
            out.append(_pad_shape(p, stroke=STATE_COLORS.get(states.get(p.name), "#000"),
                                  sw=0.35 if p.name in states else 0.18, fill="none", opacity=1.0))
            if labels:
                x, y = p.kicad_xy
                out.append(f'<text x="{x + 1.0:.3f}" y="{y + 2.2:.3f}" font-size="0.9" fill="#000">'
                           f'{html.escape(p.name)} {html.escape(p.net)} ({p.pcb_xy[0]:.2f}, {p.pcb_xy[1]:.2f})</text>')
    # 探測順序
    if order:
        pmap = {p.name: p for p in board.pads()}
        pts = [pmap[n].kicad_xy for n in order if n in pmap]
        if len(pts) > 1:
            s = " ".join(f"{a:.4f},{b:.4f}" for a, b in pts)
            out.append(f'<polyline points="{s}" fill="none" stroke="#ff7a00" stroke-width="0.25" '
                       f'stroke-dasharray="0.8 0.4"/>')
        for i, (a, b) in enumerate(pts, start=1):
            out.append(f'<circle cx="{a:.4f}" cy="{b - 2.2:.4f}" r="1.0" fill="#ff7a00"/>'
                       f'<text x="{a:.4f}" y="{b - 1.85:.4f}" font-size="1.1" fill="#fff" text-anchor="middle">{i}</text>')
    # pcb 座標系
    ox, oy = board.origin_kicad
    out.append(f'<line x1="{ox}" y1="{oy}" x2="{ox + 8}" y2="{oy}" stroke="#e00" stroke-width="0.35"/>'
               f'<line x1="{ox}" y1="{oy}" x2="{ox}" y2="{oy - 8}" stroke="#0a0" stroke-width="0.35"/>'
               f'<text x="{ox + 8.5}" y="{oy + 0.5}" font-size="1.6" fill="#e00">+x</text>'
               f'<text x="{ox - 1}" y="{oy - 8.6}" font-size="1.6" fill="#0a0">+y</text>'
               f'<text x="{ox + 0.5}" y="{oy + 2.4}" font-size="1.3" fill="#333">pcb origin ({board.origin_mode})</text>')
    head = title or board.path
    bw, bh = board.board_size_mm()
    out.append(f'<text x="{x0 + 1}" y="{y0 + 2.5}" font-size="2.0" fill="#111">{html.escape(head)}</text>')
    out.append(f'<text x="{x0 + 1}" y="{y0 + 5}" font-size="1.3" fill="#444">board {bw:.2f} x {bh:.2f} mm, '
               f't={board.thickness_mm} mm, {len(board.footprints)} footprints, {len(board.pads())} pads; '
               f'red=top SMD, blue dashed=bottom SMD, gold=THT, grey=NPTH; KiCad top view</text>')
    out.append("</svg>")
    return "\n".join(out)
