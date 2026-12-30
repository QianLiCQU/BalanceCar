"""
track.py — 赛道中心线几何：Track / LocateResult / build_track。

坐标与符号约定（见 CONTRACT.md）：
  - 世界系 x 前、y 右；航向 psi 顺时针（右转）为正，从 +x 起算（弧度）。
  - 右法向 n_right = (-sin(psi), cos(psi))。
  - lateral_mm 正值 = 点在中心线右侧。
  - 曲率 kappa：右转为正（1/mm）。

仅依赖 numpy + Python 标准库。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np


@dataclass
class LocateResult:
    """最近中心线采样点的定位结果。"""

    idx: int                  # 最近中心线采样点索引
    s_mm: float               # 沿赛道里程
    lateral_mm: float         # 有符号横向距离：点在中线右侧为正
    heading_rad: float        # 该处赛道切线航向（顺时针为正，与 psi 同系）
    curvature_1_per_mm: float  # 曲率，右转为正（1/mm）


class Track:
    """由若干直线 / 圆弧段拼接的中心线，预采样为 numpy 数组供快速定位。

    segments:
      ('S', length_mm)                 直线
      ('A', radius_mm, angle_deg)      圆弧；angle_deg>0 = 右转（顺时针），<0 = 左转
    closed=True 时首尾相接，nearest 跨首尾窗口搜索（索引按模 N 回绕）。
    """

    def __init__(self, segments: list[tuple], ds_mm: float = 1.0, closed: bool = False):
        self.closed: bool = closed
        self.ds_mm: float = float(ds_mm)

        xs: List[float] = [0.0]
        ys: List[float] = [0.0]
        hs: List[float] = [0.0]
        ks: List[float] = [0.0]

        x, y, h = 0.0, 0.0, 0.0
        total = 0.0

        for seg in segments:
            kind = seg[0]
            if kind == 'S':
                length = float(seg[1])
                total += length
                n = max(1, int(round(length / self.ds_mm)))
                ch, sh = math.cos(h), math.sin(h)
                for k in range(1, n + 1):
                    d = length * k / n
                    xs.append(x + d * ch)
                    ys.append(y + d * sh)
                    hs.append(h)
                    ks.append(0.0)
                x += length * ch
                y += length * sh
            elif kind == 'A':
                radius = float(seg[1])
                angle_deg = float(seg[2])
                alpha = math.radians(angle_deg)  # 正=右转（顺时针）
                arc = radius * abs(alpha)
                total += arc
                n = max(1, int(round(arc / self.ds_mm)))
                kappa = math.copysign(1.0 / radius, alpha)
                right = alpha > 0.0
                nr = (-math.sin(h), math.cos(h))
                if right:
                    cx = x + radius * nr[0]
                    cy = y + radius * nr[1]
                else:
                    cx = x - radius * nr[0]
                    cy = y - radius * nr[1]
                for k in range(1, n + 1):
                    hk = h + alpha * k / n
                    nk = (-math.sin(hk), math.cos(hk))
                    if right:
                        px = cx - radius * nk[0]
                        py = cy - radius * nk[1]
                    else:
                        px = cx + radius * nk[0]
                        py = cy + radius * nk[1]
                    xs.append(px)
                    ys.append(py)
                    hs.append(hk)
                    ks.append(kappa)
                h = h + alpha
                x, y = xs[-1], ys[-1]
            else:
                raise ValueError(f"未知赛道段类型: {kind!r}")

        # 首段为圆弧时，起始点继承该段曲率（航向按契约仍为 0）
        if segments and segments[0][0] == 'A':
            r0 = float(segments[0][1])
            a0 = math.radians(float(segments[0][2]))
            ks[0] = math.copysign(1.0 / r0, a0)

        # 闭合赛道：去掉与首点重合的末点（拓扑上首尾是同一点）
        if closed and len(xs) > 1:
            d0 = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
            if d0 < max(self.ds_mm, 1e-6):
                xs.pop(); ys.pop(); hs.pop(); ks.pop()

        self.xs: np.ndarray = np.asarray(xs, dtype=np.float64)
        self.ys: np.ndarray = np.asarray(ys, dtype=np.float64)
        self.hs: np.ndarray = np.asarray(hs, dtype=np.float64)
        self.kappas: np.ndarray = np.asarray(ks, dtype=np.float64)

        # 里程累计（闭合赛道末点到首点的弧长计入 total）
        n_pts = len(self.xs)
        ss = np.zeros(n_pts, dtype=np.float64)
        for i in range(1, n_pts):
            ss[i] = ss[i - 1] + math.hypot(
                self.xs[i] - self.xs[i - 1], self.ys[i] - self.ys[i - 1])
        if closed:
            total = ss[-1] + math.hypot(self.xs[-1] - self.xs[0],
                                        self.ys[-1] - self.ys[0])
        else:
            total = ss[-1]
        self.ss: np.ndarray = ss
        self.total_length_mm: float = float(total)

        self._n = n_pts
        # hint 窗口半宽（采样点个数）；距离超过该阈值则回退全局搜索
        self._win = 48
        self._fallback_mm = 100.0

    # ------------------------------------------------------------------
    # 内部：最近点搜索
    # ------------------------------------------------------------------
    def _global(self, x: float, y: float) -> int:
        dx = self.xs - x
        dy = self.ys - y
        return int(np.argmin(dx * dx + dy * dy))

    def _window(self, x: float, y: float, hint: int) -> int:
        n = self._n
        if self.closed:
            offsets = np.arange(-self._win, self._win + 1)
            idx = (hint + offsets) % n
        else:
            lo = max(0, hint - self._win)
            hi = min(n - 1, hint + self._win)
            idx = np.arange(lo, hi + 1)
        dx = self.xs[idx] - x
        dy = self.ys[idx] - y
        best = int(np.argmin(dx * dx + dy * dy))
        return int(idx[best])

    def locate(self, x_mm: float, y_mm: float,
               hint_idx: int | None = None) -> LocateResult:
        """找最近中心线点。hint_idx 为上次索引时只在其附近窗口搜索；
        首次或距离明显异常时全局搜索。"""
        n = self._n
        if hint_idx is None or not isinstance(hint_idx, (int, np.integer)) \
                or hint_idx < 0 or hint_idx >= n:
            i = self._global(x_mm, y_mm)
        else:
            i = self._window(x_mm, y_mm, int(hint_idx))
            dx = self.xs[i] - x_mm
            dy = self.ys[i] - y_mm
            if dx * dx + dy * dy > self._fallback_mm * self._fallback_mm:
                i = self._global(x_mm, y_mm)

        px = float(self.xs[i])
        py = float(self.ys[i])
        h = float(self.hs[i])
        vx = x_mm - px
        vy = y_mm - py

        fx, fy = math.cos(h), math.sin(h)       # 切向（前进方向）
        nx, ny = -math.sin(h), math.cos(h)      # 右法向
        t = vx * fx + vy * fy                   # 沿切向投影（端头之外判定）
        lat = vx * nx + vy * ny                 # 法向有符号距离（右正）

        # 非闭合赛道：线端头以外的点，lateral 取到端点的欧氏距离，
        # 正负按端头切线法向判定，保证 |lateral| 单调增大。
        if not self.closed:
            off_head = (i == 0 and t < 0.0) or (i == n - 1 and t > 0.0)
            if off_head:
                dist = math.hypot(vx, vy)
                if abs(lat) > 1e-9:
                    lat = math.copysign(dist, lat)
                else:
                    lat = dist

        return LocateResult(
            idx=i,
            s_mm=float(self.ss[i]),
            lateral_mm=float(lat),
            heading_rad=h,
            curvature_1_per_mm=float(self.kappas[i]),
        )


def build_track(segments, ds_mm: float = 1.0, closed: bool = False) -> Track:
    """便捷构造函数。"""
    return Track(segments, ds_mm=ds_mm, closed=closed)


# ---------------------------------------------------------------------------
# 自检
# ---------------------------------------------------------------------------
if __name__ == "__main__":
    # 1) 直线右偏 → lat_err 为正；左偏为负
    straight = Track([('S', 1000.0)], ds_mm=1.0)
    r_right = straight.locate(500.0, 20.0)
    r_left = straight.locate(500.0, -20.0)
    assert 19.0 < r_right.lateral_mm < 21.0, r_right.lateral_mm
    assert -21.0 < r_left.lateral_mm < -19.0, r_left.lateral_mm
    print(f"[OK] 直线右偏 lateral={r_right.lateral_mm:.2f} (>0)；"
          f"左偏 lateral={r_left.lateral_mm:.2f} (<0)")

    # 2) 右转圆弧曲率为正；左转圆弧曲率为负；航向沿圆弧增大
    right_arc = Track([('A', 200.0, 90.0)], ds_mm=1.0)
    r_arc0 = right_arc.locate(0.0, 0.0)
    assert r_arc0.curvature_1_per_mm > 0.0, r_arc0.curvature_1_per_mm
    mid = right_arc.locate(100.0, 100.0)
    assert mid.heading_rad > 0.0, mid.heading_rad
    left_arc = Track([('A', 200.0, -90.0)], ds_mm=1.0)
    r_larc = left_arc.locate(0.0, 0.0)
    assert r_larc.curvature_1_per_mm < 0.0, r_larc.curvature_1_per_mm
    print(f"[OK] 右转弧曲率={r_arc0.curvature_1_per_mm:.5f} (>0)；"
          f"左转弧曲率={r_larc.curvature_1_per_mm:.5f} (<0)；"
          f"弧中航向={math.degrees(mid.heading_rad):.1f}°")

    # 3) 丢线端头之外：沿切线向外走，|lateral| 单调增大
    lats = []
    for x in (1100.0, 1200.0, 1300.0):
        lats.append(abs(straight.locate(x, 5.0).lateral_mm))
    assert lats[0] < lats[1] < lats[2], lats
    print(f"[OK] 端头外 |lateral| 单调增大: "
          f"{[round(v, 2) for v in lats]}")

    # 4) 闭合赛道：首尾跨接，hint 索引可回绕搜索
    loop = Track([
        ('S', 300.0), ('A', 100.0, 90.0),
        ('S', 300.0), ('A', 100.0, 90.0),
        ('S', 300.0), ('A', 100.0, 90.0),
        ('S', 300.0), ('A', 100.0, 90.0),
    ], ds_mm=2.0, closed=True)
    r_loop = loop.locate(5.0, 0.0, hint_idx=loop._n - 2)
    assert 0 <= r_loop.idx < loop._n
    print(f"[OK] 闭环 N={loop._n}，总长={loop.total_length_mm:.1f}mm，"
          f"跨首尾定位 idx={r_loop.idx}，lat={r_loop.lateral_mm:.2f}")

    print("track.py 自检全部通过。")
