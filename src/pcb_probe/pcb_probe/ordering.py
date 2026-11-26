"""探測順序與（預留）雙臂分配。純 Python，不依賴 ROS。

順序在 pcb 座標平面上最佳化（同一面、同一高度的焊盤之間移動距離近似 TCP 移動距離）：
  as_listed     依輸入順序
  nearest       最近鄰（從起點開始）
  nearest_2opt  最近鄰 + 2-opt 改善（預設）

雙臂預留：assign_arms() 依各臂的「負責區域」（pcb 座標 x 範圍）或距離把焊盤分給手臂。
本階段只執行單臂；兩臂協同（避碰、時間同步、雙探針量測）尚未實作。
"""

import math


def path_length(points, order, start=None):
    pts = [points[i] for i in order]
    if start is not None:
        pts = [start] + pts
    return sum(math.dist(a, b) for a, b in zip(pts[:-1], pts[1:]))


def nearest_neighbor(points, start=None):
    n = len(points)
    if n == 0:
        return []
    left = set(range(n))
    if start is None:
        cur = min(left, key=lambda i: (points[i][0], points[i][1]))
    else:
        cur = min(left, key=lambda i: math.dist(points[i], start))
    order = [cur]
    left.remove(cur)
    while left:
        cur = min(left, key=lambda i: math.dist(points[i], points[order[-1]]))
        order.append(cur)
        left.remove(cur)
    return order


def two_opt(points, order, start=None, max_iter=200):
    """開放路徑的 2-opt（起點固定為 start，若有）。"""
    best = list(order)
    best_len = path_length(points, best, start)
    for _ in range(max_iter):
        improved = False
        for i in range(0, len(best) - 1):
            for k in range(i + 1, len(best)):
                cand = best[:i] + best[i:k + 1][::-1] + best[k + 1:]
                cl = path_length(points, cand, start)
                if cl < best_len - 1e-12:
                    best, best_len, improved = cand, cl, True
        if not improved:
            break
    return best


def order_points(names, xy, method="nearest_2opt", start=None):
    """names：名稱；xy：對應 (x, y)。回傳 (排序後名稱, 路徑長度, 原始順序路徑長度)。"""
    pts = [tuple(map(float, p[:2])) for p in xy]
    idx = list(range(len(names)))
    if method == "as_listed" or len(names) < 3:
        order = idx
    elif method == "nearest":
        order = nearest_neighbor(pts, start)
    elif method == "nearest_2opt":
        order = two_opt(pts, nearest_neighbor(pts, start), start)
    else:
        raise ValueError(f"未知的排序方法 {method}")
    return [names[i] for i in order], path_length(pts, order, start), path_length(pts, idx, start)


def assign_arms(names, xy, arms):
    """雙臂預留：arms = [{id, zone_x: [xmin, xmax]（pcb m，可省略）}, …] → {arm_id: [names]}。

    有 zone_x 的手臂只拿區域內的點；沒有區域的點分給 zone 中心最近的手臂。單臂 → 全部給該臂。
    """
    if not arms:
        raise ValueError("至少需要一支手臂")
    out = {a["id"]: [] for a in arms}
    if len(arms) == 1:
        out[arms[0]["id"]] = list(names)
        return out
    for n, p in zip(names, xy):
        owner = None
        for a in arms:
            z = a.get("zone_x")
            if z and z[0] <= p[0] <= z[1]:
                owner = a["id"]
                break
        if owner is None:
            def center(a):
                z = a.get("zone_x") or [0.0, 0.0]
                return (z[0] + z[1]) / 2
            owner = min(arms, key=lambda a: abs(center(a) - p[0]))["id"]
        out[owner].append(n)
    return out
