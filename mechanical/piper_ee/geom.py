"""共用幾何工具（單位 mm、deg；角度 phi 自 +x 逆時針）。"""

from __future__ import annotations

import math

import cadquery as cq

V = cq.Vector


def polar(r: float, phi_deg: float, z: float = 0.0) -> cq.Vector:
    a = math.radians(phi_deg)
    return V(r * math.cos(a), r * math.sin(a), z)


def pattern(phi0: float, step: float, count: int) -> list[float]:
    return [phi0 + i * step for i in range(count)]


def cyl(d: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> cq.Solid:
    """沿 z 的圓柱（z0 < z1）。"""
    return cq.Solid.makeCylinder(d / 2.0, z1 - z0, V(x, y, z0), V(0, 0, 1))


def cone(d0: float, d1: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> cq.Solid:
    return cq.Solid.makeCone(d0 / 2.0, d1 / 2.0, z1 - z0, V(x, y, z0), V(0, 0, 1))


def axial_holes(d: float, pcd: float, phis: list[float], z0: float, z1: float) -> list[cq.Solid]:
    return [cyl(d, z0, z1, *polar(pcd / 2.0, p).toTuple()[:2]) for p in phis]


def radial_hole(d: float, phi: float, z: float, r0: float, r1: float) -> cq.Solid:
    """徑向孔：在高度 z、方位 phi，從半徑 r0 到 r1。"""
    direction = polar(1.0, phi)
    return cq.Solid.makeCylinder(d / 2.0, r1 - r0, polar(r0, phi, z), direction)


def radial_csk(d: float, csk_d: float, phi: float, z: float, r_surface: float) -> cq.Solid:
    """徑向孔外表面的 90° 沉頭錐（由外表面往內）。"""
    depth = (csk_d - d) / 2.0
    inward = polar(-1.0, phi)
    # 錐體從外表面再往外延伸 0.5 mm，確保布林切除乾淨
    start = polar(r_surface + 0.5, phi, z)
    return cq.Solid.makeCone(csk_d / 2.0 + 0.5, d / 2.0, depth + 0.5, start, inward)


def axial_csk(d: float, csk_d: float, x: float, y: float, z_surface: float, downward: bool = True) -> cq.Solid:
    """軸向孔在 z_surface 的 90° 沉頭錐；downward=True 表示由 +z 側沉入。"""
    depth = (csk_d - d) / 2.0
    if downward:
        return cq.Solid.makeCone(csk_d / 2.0 + 0.5, d / 2.0, depth + 0.5, V(x, y, z_surface + 0.5), V(0, 0, -1))
    return cq.Solid.makeCone(csk_d / 2.0 + 0.5, d / 2.0, depth + 0.5, V(x, y, z_surface - 0.5), V(0, 0, 1))


def ring_sector(r_in: float, r_out: float, z0: float, z1: float, phi_start: float, span: float) -> cq.Solid:
    """環形扇區（z0–z1，自 phi_start 逆時針 span 度）。"""
    pts = [V(r_in, 0, z0), V(r_out, 0, z0), V(r_out, 0, z1), V(r_in, 0, z1)]
    wire = cq.Wire.makePolygon(pts, close=True)
    solid = cq.Solid.revolve(wire, [], span, V(0, 0, 0), V(0, 0, 1))
    return solid.rotate(V(0, 0, 0), V(0, 0, 1), phi_start)


def round_slot_arc(r_in: float, r_out: float, z0: float, z1: float, phi_start: float, span: float) -> cq.Solid:
    """圓頭弧槽（端部為半圓，端圓心角度 = phi_start 與 phi_start+span）。"""
    rc = (r_in + r_out) / 2.0
    w = r_out - r_in
    body = ring_sector(r_in, r_out, z0, z1, phi_start, span)
    for p in (phi_start, phi_start + span):
        c = polar(rc, p)
        body = body.fuse(cyl(w, z0, z1, c.x, c.y))
    return body.clean()


def d_profile_solid(d: float, flat_dist: float, flat_phi: float, corner_r: float, z0: float, z1: float) -> cq.Solid:
    """D 形柱：直徑 d 的圓被法向為 flat_phi、距中心 flat_dist 的平面切掉一側，交角倒圓 corner_r。"""
    h = z1 - z0
    sk = (
        cq.Sketch()
        .circle(d / 2.0)
        .push([(-(flat_dist + d), 0)])
        .rect(2 * d, 4 * d, mode="s")
        .reset()
        .vertices("<X")  # 只取平面與圓弧的兩個交角
        .fillet(corner_r)
    )
    wp = cq.Workplane("XY").workplane(offset=z0).placeSketch(sk).extrude(h)
    solid = wp.val()
    # 草圖預設平面在 -x 側，轉到 flat_phi
    return solid.rotate(V(0, 0, 0), V(0, 0, 1), flat_phi - 180.0)


def volume(shape: cq.Shape, eps: float = 1e-7) -> float:
    """精確體積（mm³）。cq 的 Shape.Volume() 預設積分精度只有 ~1e-5 相對誤差，不適合做重讀比對。"""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape.wrapped, p, eps)
    return p.Mass()


def rotate_z(shape: cq.Shape, deg: float) -> cq.Shape:
    return shape.rotate(V(0, 0, 0), V(0, 0, 1), deg)


def cut_all(base: cq.Shape, tools: list[cq.Shape]) -> cq.Shape:
    if not tools:
        return base
    return base.cut(*tools).clean()
