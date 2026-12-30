"""
viz.py — 循迹仿真结果可视化 / 报告表格（零第三方依赖，仅标准库自绘 SVG）。

约束（CONTRACT.md）：
  - 只读输入 CSV，不依赖 sim.py / plant.py / controller.py 内部；
  - 环境无 matplotlib 且 pip 装不上，默认走纯文本 SVG（XML）；若将来环境有 matplotlib
    可在各函数内 try/except 降级，但本模块默认不把 matplotlib 作为硬依赖；
  - 中文字体：font-family="Microsoft YaHei, SimHei, sans-serif"。

接口：
  plot_timeseries(csv_path, out_svg, title="", shade_lost=True)
  plot_track(csv_path, out_svg, track_xy=None, title="")
  plot_sweep_heatmap(sweep_csv, x_col, y_col, metric_col, out_svg, scenario=None, agg="max", title="")
  plot_robust_bars(sweep_csv, group_col, metric_col, out_svg, title="")
  sweep_markdown_table(sweep_csv, out_md_path=None, top_n=15) -> str
"""
from __future__ import annotations

import csv
import html
import math
import statistics
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

# ---------------------------------------------------------------------------
# 常量 / 调色板
# ---------------------------------------------------------------------------

FONT = "Microsoft YaHei, SimHei, sans-serif"
COLOR_BLUE = "#1f77b4"
COLOR_ORANGE = "#ff7f0e"
COLOR_GREEN = "#2ca02c"
COLOR_RED = "#d62728"
COLOR_GRAY = "#9e9e9e"
COLOR_GRID = "#e6e6e6"
COLOR_LOST = "#d9d9d9"
COLOR_NA = "#eeeeee"

Number = Union[int, float]


# ---------------------------------------------------------------------------
# CSV 读取 / 数值解析
# ---------------------------------------------------------------------------

def _read_csv(path: Union[str, Path]) -> Tuple[List[str], List[Dict[str, str]]]:
    p = Path(path)
    with p.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        headers = reader.fieldnames or []
        rows = list(reader)
    return headers, rows


def _f(v: Any) -> Optional[float]:
    if v is None:
        return None
    s = str(v).strip()
    if s == "" or s.lower() in ("nan", "none", "null"):
        return None
    try:
        x = float(s)
        return x if math.isfinite(x) else None
    except ValueError:
        return None


def _col(rows: List[Dict[str, str]], name: str) -> List[Optional[float]]:
    return [_f(r.get(name)) for r in rows]


# ---------------------------------------------------------------------------
# SVG 基础工具
# ---------------------------------------------------------------------------

def _esc(x: Any) -> str:
    return html.escape(str(x), quote=True)


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _lerp(a: float, b: float, u: float) -> float:
    return a + (b - a) * u


def _nice_ticks(vmin: float, vmax: float, k: int = 5) -> List[float]:
    """生成 k 个左右的「好看」刻度。"""
    if not math.isfinite(vmin) or not math.isfinite(vmax) or vmax <= vmin:
        vmin, vmax = 0.0, 1.0
    span = vmax - vmin
    raw = span / k
    mag = 10 ** math.floor(math.log10(raw))
    norm = raw / mag
    if norm < 1.5:
        step = 1.0
    elif norm < 3.0:
        step = 2.0
    elif norm < 7.0:
        step = 5.0
    else:
        step = 10.0
    step *= mag
    lo = math.ceil(vmin / step) * step
    ticks: List[float] = []
    v = lo
    while v <= vmax + 1e-9:
        ticks.append(round(v, 6))
        v += step
    return ticks


def _make_scale(vmin: float, vmax: float, out0: float, out1: float):
    if not math.isfinite(vmin) or not math.isfinite(vmax) or vmax <= vmin:
        vmin, vmax = 0.0, 1.0

    def scale(v: float) -> float:
        if not math.isfinite(v):
            v = vmin
        return out0 + (v - vmin) / (vmax - vmin) * (out1 - out0)

    return scale


def _fmt_num(v: float, decimals: Optional[int] = None) -> str:
    if not math.isfinite(v):
        return "—"
    if decimals is None:
        decimals = 2 if abs(v) < 100 else 1
    return f"{v:.{decimals}f}"


def _svg_open(width: int, height: int, title: str) -> List[str]:
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" font-family="{FONT}">',
        f'<rect width="100%" height="100%" fill="white"/>',
    ]
    if title:
        parts.append(
            f'<text x="{width / 2:.1f}" y="26" text-anchor="middle" font-size="17" '
            f'font-weight="bold">{_esc(title)}</text>'
        )
    return parts


def _svg_close(parts: List[str]) -> str:
    parts.append("</svg>")
    return "\n".join(parts)


def _write_svg(parts: List[str], out_svg: Union[str, Path]) -> Path:
    p = Path(out_svg)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(_svg_close(parts), encoding="utf-8")
    return p


def _draw_frame(parts: List[str], rect: Tuple[float, float, float, float],
                xmin: float, xmax: float, ymin: float, ymax: float,
                xlabel: str = "", ylabel: str = "", title: str = "",
                x_ticks: Optional[List[float]] = None,
                y_ticks: Optional[List[float]] = None) -> Tuple[Any, Any]:
    """画坐标框、网格、刻度；返回 (sx, sy) 映射函数。"""
    x0, y0, w, h = rect
    sx = _make_scale(xmin, xmax, x0, x0 + w)
    sy = _make_scale(ymin, ymax, y0 + h, y0)  # SVG y 向下

    # 网格 + y 刻度
    if y_ticks is None:
        y_ticks = _nice_ticks(ymin, ymax)
    for yt in y_ticks:
        py = sy(yt)
        parts.append(f'<line x1="{x0:.1f}" y1="{py:.1f}" x2="{x0 + w:.1f}" y2="{py:.1f}" '
                     f'stroke="{COLOR_GRID}" stroke-width="1"/>')
        parts.append(f'<text x="{x0 - 6:.1f}" y="{py + 3.5:.1f}" text-anchor="end" '
                     f'font-size="10" fill="#444">{_fmt_num(yt)}</text>')
    if x_ticks is None:
        x_ticks = _nice_ticks(xmin, xmax)
    for xt in x_ticks:
        px = sx(xt)
        parts.append(f'<line x1="{px:.1f}" y1="{y0:.1f}" x2="{px:.1f}" y2="{y0 + h:.1f}" '
                     f'stroke="{COLOR_GRID}" stroke-width="1"/>')
        parts.append(f'<text x="{px:.1f}" y="{y0 + h + 16:.1f}" text-anchor="middle" '
                     f'font-size="10" fill="#444">{_fmt_num(xt)}</text>')

    # 边框
    parts.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{w:.1f}" height="{h:.1f}" '
                 f'fill="none" stroke="#888" stroke-width="1"/>')

    if title:
        parts.append(f'<text x="{x0:.1f}" y="{y0 - 8:.1f}" font-size="13" '
                     f'font-weight="bold">{_esc(title)}</text>')
    if xlabel:
        parts.append(f'<text x="{x0 + w / 2:.1f}" y="{y0 + h + 34:.1f}" text-anchor="middle" '
                     f'font-size="11" fill="#333">{_esc(xlabel)}</text>')
    if ylabel:
        parts.append(f'<text x="{x0 - 44:.1f}" y="{y0 + h / 2:.1f}" text-anchor="middle" '
                     f'font-size="11" fill="#333" transform="rotate(-90 {x0 - 44:.1f} {y0 + h / 2:.1f})">'
                     f'{_esc(ylabel)}</text>')
    return sx, sy


def _polyline(xs: Sequence[float], ys: Sequence[float], sx, sy,
              color: str, width: float = 1.6, dash: Optional[str] = None,
              max_points: int = 1500) -> str:
    if not xs or not ys:
        return ""
    step = max(1, len(xs) // max_points)
    pts: List[str] = []
    for i in range(0, len(xs), step):
        pts.append(f"{sx(xs[i]):.1f},{sy(ys[i]):.1f}")
    dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
    return (f'<polyline points="{" ".join(pts)}" fill="none" stroke="{color}" '
            f'stroke-width="{width}"{dash_attr} stroke-linejoin="round"/>')


def _legend(parts: List[str], x: float, y: float, items: List[Tuple[str, str]],
            line: bool = True) -> None:
    cx = x
    for label, color in items:
        if line:
            parts.append(f'<line x1="{cx:.1f}" y1="{y:.1f}" x2="{cx + 22:.1f}" y2="{y:.1f}" '
                         f'stroke="{color}" stroke-width="2.5"/>')
        else:
            parts.append(f'<rect x="{cx:.1f}" y="{y - 7:.1f}" width="16" height="12" fill="{color}"/>')
        parts.append(f'<text x="{cx + 28:.1f}" y="{y + 3.5:.1f}" font-size="11" fill="#333">'
                     f'{_esc(label)}</text>')
        cx += 28 + 8 * len(label) + 24


# ---------------------------------------------------------------------------
# 1) 时间序列 2×2 子图
# ---------------------------------------------------------------------------

def plot_timeseries(csv_path: Union[str, Path], out_svg: Union[str, Path],
                    title: str = "", shade_lost: bool = True) -> Path:
    """
    2×2 子图：lat_err_mm / head_err_deg / speed & target / dif_pwm & track_out。
    shade_lost=True 时把 lost=1（或 sensor_mask==0）区间涂浅灰竖条。
    """
    headers, rows = _read_csv(csv_path)
    n = len(rows)
    t = [v if v is not None else 0.0 for v in _col(rows, "t_s")]
    lat = [v if v is not None else 0.0 for v in _col(rows, "lat_err_mm")]
    head = [v if v is not None else 0.0 for v in _col(rows, "head_err_deg")]
    spd = [v if v is not None else 0.0 for v in _col(rows, "speed_rev_s")]
    tgt = [v if v is not None else 0.0 for v in _col(rows, "speed_target_rev_s")]
    dif = [v if v is not None else 0.0 for v in _col(rows, "dif_pwm")]
    out = [v if v is not None else 0.0 for v in _col(rows, "track_out")]
    mask = [v if v is not None else 1.0 for v in _col(rows, "sensor_mask")]
    lost = [v if v is not None else 0.0 for v in _col(rows, "lost")]

    def is_lost(i: int) -> bool:
        return mask[i] == 0 or lost[i] != 0

    width, height = 1100, 720
    parts = _svg_open(width, height, title or "循迹时间序列")

    # 面板布局：两列两行
    pw, ph = 460, 270
    x_left, x_right = 70, 590
    y_top, y_bot = 80, 410
    panels: List[Tuple[float, float, float, float]] = [
        (x_left, y_top, pw, ph), (x_right, y_top, pw, ph),
        (x_left, y_bot, pw, ph), (x_right, y_bot, pw, ph),
    ]

    tmin, tmax = (min(t), max(t)) if n else (0.0, 1.0)

    def lost_ranges() -> List[Tuple[int, int]]:
        """返回连续丢线段 [(i0, i1)]，含端点。"""
        ranges: List[Tuple[int, int]] = []
        i = 0
        while i < n:
            if is_lost(i):
                j = i
                while j + 1 < n and is_lost(j + 1):
                    j += 1
                ranges.append((i, j))
                i = j + 1
            else:
                i += 1
        return ranges

    lost_rng = lost_ranges() if shade_lost else []

    def shade(rect: Tuple[float, float, float, float], sx) -> None:
        x0, y0, w, h = rect
        for i0, i1 in lost_rng:
            xa = sx(t[i0])
            xb = sx(t[min(i1, n - 1)])
            parts.append(f'<rect x="{min(xa, xb):.1f}" y="{y0:.1f}" width="{abs(xb - xa) + 1:.1f}" '
                         f'height="{h:.1f}" fill="{COLOR_LOST}" opacity="0.6"/>')

    def yb(vals: Sequence[float], pad: float = 1.1) -> Tuple[float, float]:
        finite = [v for v in vals if math.isfinite(v)]
        if not finite:
            return -1.0, 1.0
        lo, hi = min(finite), max(finite)
        if hi == lo:
            hi = lo + 1.0
        return lo - (hi - lo) * 0.08, hi * pad

    # 面板 1：横向偏差
    rect = panels[0]
    ylo, yhi = yb(lat)
    sx, sy = _draw_frame(parts, rect, tmin, tmax, ylo, yhi, xlabel="t (s)",
                         ylabel="横向偏差 mm", title="横向偏差 lat_err_mm")
    shade(rect, sx)
    parts.append(_polyline(t, lat, sx, sy, COLOR_BLUE))

    # 面板 2：航向误差
    rect = panels[1]
    ylo, yhi = yb(head)
    sx, sy = _draw_frame(parts, rect, tmin, tmax, ylo, yhi, xlabel="t (s)",
                         ylabel="航向误差 deg", title="航向误差 head_err_deg")
    shade(rect, sx)
    parts.append(_polyline(t, head, sx, sy, COLOR_RED))

    # 面板 3：速度与目标
    rect = panels[2]
    ylo, yhi = yb(list(spd) + list(tgt))
    sx, sy = _draw_frame(parts, rect, tmin, tmax, ylo, yhi, xlabel="t (s)",
                         ylabel="速度 rev/s", title="速度 speed / target")
    shade(rect, sx)
    parts.append(_polyline(t, tgt, sx, sy, COLOR_GRAY, dash="5,4"))
    parts.append(_polyline(t, spd, sx, sy, COLOR_BLUE))
    _legend(parts, rect[0] + 10, rect[1] + 18,
            [("实际速度", COLOR_BLUE), ("速度目标", COLOR_GRAY)])

    # 面板 4：差速 PWM 与 track_out
    rect = panels[3]
    ylo, yhi = yb(list(dif) + list(out))
    sx, sy = _draw_frame(parts, rect, tmin, tmax, ylo, yhi, xlabel="t (s)",
                         ylabel="PWM", title="dif_pwm / track_out")
    shade(rect, sx)
    parts.append(_polyline(t, out, sx, sy, COLOR_GREEN, width=1.2))
    parts.append(_polyline(t, dif, sx, sy, COLOR_ORANGE))
    _legend(parts, rect[0] + 10, rect[1] + 18,
            [("dif_pwm", COLOR_ORANGE), ("track_out", COLOR_GREEN)])

    if shade_lost and lost_rng:
        _legend(parts, x_left, height - 24, [("丢线区间", COLOR_LOST)], line=False)

    return _write_svg(parts, out_svg)


# ---------------------------------------------------------------------------
# 2) 轨迹 xy 图
# ---------------------------------------------------------------------------

def plot_track(csv_path: Union[str, Path], out_svg: Union[str, Path],
               track_xy: Optional[Tuple[Sequence[float], Sequence[float]]] = None,
               title: str = "") -> Path:
    """xy 轨迹图；track_xy=(xs, ys) 时叠加赛道中心线（灰色虚线）。"""
    _, rows = _read_csv(csv_path)
    xs = [v if v is not None else 0.0 for v in _col(rows, "x_mm")]
    ys = [v if v is not None else 0.0 for v in _col(rows, "y_mm")]

    width, height = 960, 540
    parts = _svg_open(width, height, title or "车体轨迹 xy")

    mx0, my0, mw, mh = 80, 60, width - 130, height - 120
    all_x = list(xs)
    all_y = list(ys)
    if track_xy is not None:
        all_x += list(track_xy[0])
        all_y += list(track_xy[1])
    finite_x = [v for v in all_x if math.isfinite(v)] or [0.0]
    finite_y = [v for v in all_y if math.isfinite(v)] or [0.0]
    xmin, xmax = min(finite_x), max(finite_x)
    ymin, ymax = min(finite_y), max(finite_y)
    if xmax == xmin:
        xmax = xmin + 1.0
    if ymax == ymin:
        ymax = ymin + 1.0

    # 等比缩放，居中
    scale = min(mw / (xmax - xmin), mh / (ymax - ymin))
    avail_w = (xmax - xmin) * scale
    avail_h = (ymax - ymin) * scale
    ox = mx0 + (mw - avail_w) / 2
    oy = my0 + (mh - avail_h) / 2

    def sx(v: float) -> float:
        return ox + (v - xmin) * scale

    def sy(v: float) -> float:
        return oy + (ymax - v) * scale  # y 向右，SVG 向下翻转

    # 背景框
    parts.append(f'<rect x="{mx0}" y="{my0}" width="{mw}" height="{mh}" fill="none" stroke="#888"/>')

    if track_xy is not None:
        tx, ty = track_xy
        parts.append(_polyline(list(tx), list(ty), sx, sy, COLOR_GRAY,
                               dash="6,5", width=1.4))
    parts.append(_polyline(xs, ys, sx, sy, COLOR_BLUE, width=1.8))
    if xs:
        parts.append(f'<circle cx="{sx(xs[-1]):.1f}" cy="{sy(ys[-1]):.1f}" r="4" fill="{COLOR_RED}"/>')

    parts.append(f'<text x="{mx0 + mw / 2:.1f}" y="{my0 + mh + 34:.1f}" text-anchor="middle" '
                 f'font-size="11" fill="#333">x_mm（前）</text>')
    parts.append(f'<text x="{mx0 - 40:.1f}" y="{my0 + mh / 2:.1f}" text-anchor="middle" '
                 f'font-size="11" fill="#333" transform="rotate(-90 {mx0 - 40:.1f} {my0 + mh / 2:.1f})">'
                 f'y_mm（右）</text>')
    _legend(parts, mx0 + 10, my0 + 18,
            [("车体轨迹", COLOR_BLUE), ("赛道中心线", COLOR_GRAY)])
    return _write_svg(parts, out_svg)


# ---------------------------------------------------------------------------
# 3) 扫描结果热力图（透视表）
# ---------------------------------------------------------------------------

_AGG_FUNCS = {
    "max": max,
    "min": min,
    "mean": statistics.fmean,
    "median": statistics.median,
}


def _aggregate(values: List[float], agg: str) -> Optional[float]:
    if not values:
        return None
    fn = _AGG_FUNCS.get(agg)
    if fn is None:
        raise ValueError(f"未知 agg={agg!r}，可选 max/median/mean/min")
    return float(fn(values))


def _heat_color(v: float, vmin: float, vmax: float) -> str:
    """绿(好,低) → 黄 → 红(差,高)。"""
    if vmax <= vmin:
        t = 0.5
    else:
        t = _clamp((v - vmin) / (vmax - vmin), 0.0, 1.0)
    if t < 0.5:
        u = t / 0.5
        r = _lerp(46, 255, u)
        g = _lerp(175, 235, u)
        b = _lerp(80, 59, u)
    else:
        u = (t - 0.5) / 0.5
        r = _lerp(255, 244, u)
        g = _lerp(235, 67, u)
        b = _lerp(59, 54, u)
    return f"rgb({int(r)},{int(g)},{int(b)})"


def plot_sweep_heatmap(sweep_csv: Union[str, Path], x_col: str, y_col: str,
                       metric_col: str, out_svg: Union[str, Path],
                       scenario: Optional[str] = None, agg: str = "max",
                       title: str = "") -> Path:
    """
    透视热力图：x_col / y_col 为分组维度，metric_col 为指标；同格多行按 agg 聚合。
    无数据 / NaN 格画浅灰并标「—」。色阶绿(好)→黄→红(差)（越小越好口径）。
    """
    _, rows = _read_csv(sweep_csv)
    if scenario is not None:
        rows = [r for r in rows if str(r.get("scenario", "")).strip() == str(scenario)]

    cells: Dict[Tuple[str, str], List[float]] = {}
    x_vals: List[str] = []
    y_vals: List[str] = []
    for r in rows:
        xv = str(r.get(x_col, "")).strip()
        yv = str(r.get(y_col, "")).strip()
        mv = _f(r.get(metric_col))
        if xv == "" or yv == "" or mv is None:
            continue
        key = (xv, yv)
        cells.setdefault(key, []).append(mv)
        if xv not in x_vals:
            x_vals.append(xv)
        if yv not in y_vals:
            y_vals.append(yv)

    # 维度排序：可转数值则按数值排，否则字典序
    def sort_key(s: str):
        f = _f(s)
        return (0, f) if f is not None else (1, s)

    x_vals = sorted(x_vals, key=sort_key)
    y_vals = sorted(y_vals, key=sort_key)  # 第一行在顶部，自上而下

    agg_cells: Dict[Tuple[str, str], Optional[float]] = {
        key: _aggregate(vals, agg) for key, vals in cells.items()
    }
    finite = [v for v in agg_cells.values() if v is not None]
    vmin = min(finite) if finite else 0.0
    vmax = max(finite) if finite else 1.0

    width, height = 960, 540
    parts = _svg_open(width, height, title or f"扫描热力图 · {metric_col}（agg={agg}）")

    left, top, right, bottom = 130, 70, 40, 90
    grid_w = width - left - right
    grid_h = height - top - bottom
    nx, ny = len(x_vals) or 1, len(y_vals) or 1
    cw = grid_w / nx
    ch = grid_h / ny

    for j, yv in enumerate(y_vals):
        cy = top + j * ch
        for i, xv in enumerate(x_vals):
            cx = left + i * cw
            val = agg_cells.get((xv, yv))
            if val is None:
                parts.append(f'<rect x="{cx + 1:.1f}" y="{cy + 1:.1f}" width="{cw - 2:.1f}" '
                             f'height="{ch - 2:.1f}" fill="{COLOR_NA}" stroke="white"/>')
                parts.append(f'<text x="{cx + cw / 2:.1f}" y="{cy + ch / 2 + 4:.1f}" '
                             f'text-anchor="middle" font-size="11" fill="#999">—</text>')
            else:
                fill = _heat_color(val, vmin, vmax)
                parts.append(f'<rect x="{cx + 1:.1f}" y="{cy + 1:.1f}" width="{cw - 2:.1f}" '
                             f'height="{ch - 2:.1f}" fill="{fill}" stroke="white"/>')
                parts.append(f'<text x="{cx + cw / 2:.1f}" y="{cy + ch / 2 + 4:.1f}" '
                             f'text-anchor="middle" font-size="11" fill="#222">{_fmt_num(val)}</text>')

    # 轴标签
    for i, xv in enumerate(x_vals):
        cx = left + i * cw + cw / 2
        parts.append(f'<text x="{cx:.1f}" y="{top + grid_h + 22:.1f}" text-anchor="middle" '
                     f'font-size="10" fill="#333">{_esc(xv)}</text>')
    for j, yv in enumerate(y_vals):
        cy = top + j * ch + ch / 2
        parts.append(f'<text x="{left - 8:.1f}" y="{cy + 3.5:.1f}" text-anchor="end" '
                     f'font-size="10" fill="#333">{_esc(yv)}</text>')

    parts.append(f'<text x="{left + grid_w / 2:.1f}" y="{height - 20:.1f}" text-anchor="middle" '
                 f'font-size="12" fill="#333">{_esc(x_col)}</text>')
    parts.append(f'<text x="24" y="{top + grid_h / 2:.1f}" text-anchor="middle" font-size="12" '
                 f'fill="#333" transform="rotate(-90 24 {top + grid_h / 2:.1f})">{_esc(y_col)}</text>')

    # 色标
    legend_x = left + grid_w - 160
    legend_y = height - 26
    for k in range(10):
        t = k / 9
        vv = vmin + t * (vmax - vmin)
        parts.append(f'<rect x="{legend_x + k * 16:.1f}" y="{legend_y}" width="16" height="12" '
                     f'fill="{_heat_color(vv, vmin, vmax)}"/>')
    parts.append(f'<text x="{legend_x - 6:.1f}" y="{legend_y + 10:.1f}" text-anchor="end" '
                 f'font-size="10" fill="#333">好</text>')
    parts.append(f'<text x="{legend_x + 160 + 6:.1f}" y="{legend_y + 10:.1f}" text-anchor="start" '
                 f'font-size="10" fill="#333">差</text>')
    return _write_svg(parts, out_svg)


# ---------------------------------------------------------------------------
# 4) 分组稳健性柱状图
# ---------------------------------------------------------------------------

def plot_robust_bars(sweep_csv: Union[str, Path], group_col: str, metric_col: str,
                     out_svg: Union[str, Path], title: str = "") -> Path:
    """
    按 group_col 分组：
      - metric_col == "pass"：画各组通过率（0~1）；
      - 否则画每组 min / median / max 三根柱。
    """
    _, rows = _read_csv(sweep_csv)
    groups: Dict[str, List[float]] = {}
    for r in rows:
        g = str(r.get(group_col, "")).strip()
        v = _f(r.get(metric_col))
        if g == "" or v is None:
            continue
        groups.setdefault(g, []).append(v)

    def gsort(s: str):
        f = _f(s)
        return (0, f) if f is not None else (1, s)

    labels = sorted(groups.keys(), key=gsort)
    vals = [groups[g] for g in labels]

    is_pass = metric_col.lower() == "pass"
    summary: List[Tuple[float, float, float]] = []
    if is_pass:
        for vv in vals:
            rate = sum(1.0 for x in vv if x >= 0.5) / len(vv)
            summary.append((rate, rate, rate))
    else:
        for vv in vals:
            summary.append((min(vv), statistics.median(vv), max(vv)))

    width, height = 960, 540
    parts = _svg_open(width, height, title or f"分组对比 · {metric_col}")

    left, top, right, bottom = 80, 70, 40, 100
    grid_w = width - left - right
    grid_h = height - top - bottom

    all_v = [x for trip in summary for x in trip]
    ymax = max(all_v) if all_v else 1.0
    if is_pass:
        ymax = 1.0
    elif ymax == 0:
        ymax = 1.0
    ymin = 0.0

    sx = _make_scale(0, len(labels), left, left + grid_w)
    sy = _make_scale(ymin, ymax, top + grid_h, top)

    for yt in _nice_ticks(ymin, ymax, 5):
        py = sy(yt)
        parts.append(f'<line x1="{left}" y1="{py:.1f}" x2="{left + grid_w}" y2="{py:.1f}" '
                     f'stroke="{COLOR_GRID}"/>')
        parts.append(f'<text x="{left - 6:.1f}" y="{py + 3.5:.1f}" text-anchor="end" '
                     f'font-size="10" fill="#444">{_fmt_num(yt)}</text>')
    parts.append(f'<rect x="{left}" y="{top}" width="{grid_w}" height="{grid_h}" fill="none" stroke="#888"/>')

    n_groups = len(labels) or 1
    slot = grid_w / n_groups
    bar_w = min(28, slot / 4)
    colors = [COLOR_GREEN, COLOR_ORANGE, COLOR_RED]
    names = ["min", "median", "max"]

    for i, (lab, trip) in enumerate(zip(labels, summary)):
        gx = left + i * slot + slot / 2
        if is_pass:
            h = top + grid_h - sy(trip[1])
            parts.append(f'<rect x="{gx - bar_w:.1f}" y="{sy(trip[1]):.1f}" width="{bar_w * 2:.1f}" '
                         f'height="{h:.1f}" fill="{COLOR_BLUE}"/>')
            parts.append(f'<text x="{gx:.1f}" y="{sy(trip[1]) - 6:.1f}" text-anchor="middle" '
                         f'font-size="10" fill="#333">{_fmt_num(trip[1], 2)}</text>')
        else:
            for k, val in enumerate(trip):
                bx = gx + (k - 1) * (bar_w + 3) - bar_w / 2
                h = top + grid_h - sy(val)
                parts.append(f'<rect x="{bx:.1f}" y="{sy(val):.1f}" width="{bar_w:.1f}" '
                             f'height="{h:.1f}" fill="{colors[k]}"/>')
        parts.append(f'<text x="{gx:.1f}" y="{top + grid_h + 20:.1f}" text-anchor="middle" '
                     f'font-size="10" fill="#333">{_esc(lab)}</text>')

    parts.append(f'<text x="{left + grid_w / 2:.1f}" y="{height - 24:.1f}" text-anchor="middle" '
                 f'font-size="12" fill="#333">{_esc(group_col)}</text>')
    if is_pass:
        _legend(parts, left + 10, top + 18, [("通过率", COLOR_BLUE)])
    else:
        _legend(parts, left + 10, top + 18,
                list(zip(names, colors)))
    return _write_svg(parts, out_svg)


# ---------------------------------------------------------------------------
# 5) Markdown 报告表格
# ---------------------------------------------------------------------------

_TABLE_COLUMNS: List[Tuple[str, str, Optional[int]]] = [
    ("config_id", "config_id", None),
    ("scenario", "scenario", None),
    ("track_kp", "track_kp", 2),
    ("track_ki", "track_ki", 2),
    ("track_kd", "track_kd", 2),
    ("track_out_max", "track_out_max", 1),
    ("speed_cap_rev_s", "speed_cap", 2),
    ("max_abs_lat_mm", "max|lat|mm", 2),
    ("rmse_lat_mm", "rmse mm", 2),
    ("lost_ratio", "lost%", 3),
    ("score", "score", 3),
    ("pass", "pass", None),
]


def sweep_markdown_table(sweep_csv: Union[str, Path],
                         out_md_path: Optional[Union[str, Path]] = None,
                         top_n: int = 15) -> str:
    """按 score 升序排序，返回 markdown 表格字符串；可选写入文件。"""
    _, rows = _read_csv(sweep_csv)

    def score_of(r: Dict[str, str]) -> float:
        v = _f(r.get("score"))
        return v if v is not None else 1e9

    rows_sorted = sorted(rows, key=score_of)[:top_n]

    def cell(r: Dict[str, str], col: str, dec: Optional[int]) -> str:
        if col == "pass":
            v = str(r.get("pass", "")).strip().lower()
            return "✅" if v in ("1", "true", "yes", "y") else "❌"
        raw = str(r.get(col, "")).strip()
        f = _f(raw)
        if f is None:
            return raw or "—"
        if col == "lost_ratio":
            return f"{f * 100:.2f}%"
        return _fmt_num(f, dec) if dec is not None else raw

    header = "| " + " | ".join(h for _, h, _ in _TABLE_COLUMNS) + " |"
    sep = "| " + " | ".join("---" for _ in _TABLE_COLUMNS) + " |"
    lines = [header, sep]
    for r in rows_sorted:
        lines.append("| " + " | ".join(cell(r, c, d) for c, _, d in _TABLE_COLUMNS) + " |")

    md = "\n".join(lines)
    if out_md_path is not None:
        p = Path(out_md_path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(md, encoding="utf-8")
    return md


# ---------------------------------------------------------------------------
# 自检
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    import xml.etree.ElementTree as ET
    import tempfile

    tmp = Path(tempfile.mkdtemp(prefix="balancecar_viz_"))
    print("自检临时目录:", tmp)

    # ---- 自造时间序列 CSV ----
    n = 300
    t_arr = [i * 0.02 for i in range(n)]
    series_csv = tmp / "series_demo.csv"
    with series_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "x_mm", "y_mm", "psi_deg", "lat_err_mm", "head_err_deg",
                    "speed_rev_s", "speed_target_rev_s", "omega_dps", "dif_pwm",
                    "track_out", "track_error", "sensor_mask", "lost"])
        for i, t in enumerate(t_arr):
            spd = 0.0 if i < 15 else 1.0
            lat = 6.0 * math.sin(t * 2.0)
            head = 3.0 * math.cos(t)
            mask = 0 if 120 <= i < 130 else 31
            dif = round(12.0 * math.sin(t * 3.0))
            outv = max(-50, min(50, 25.0 * math.sin(t * 3.0)))
            w.writerow([f"{t:.3f}", f"{i * 0.5:.1f}", f"{3 * math.sin(t):.1f}",
                        f"{head:.2f}", f"{lat:.2f}", f"{head:.2f}",
                        f"{spd:.2f}", f"{spd:.2f}", f"{head:.1f}",
                        f"{dif}", f"{outv:.1f}", f"{lat:.2f}", f"{mask}",
                        "1" if mask == 0 else "0"])

    # ---- 自造扫描汇总 CSV ----
    sweep_csv = tmp / "sweep_demo.csv"
    with sweep_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["config_id", "scenario", "track_kp", "track_ki", "track_kd",
                     "track_out_max", "track_div_ms", "speed_cap_rev_s",
                     "yaw_gain_dps_per_pwm", "yaw_tau_s", "yaw_deadband_pwm",
                     "sensor_ahead_mm", "sensor_spacing_mm", "detect_halfwidth_mm",
                     "sample_period_ms", "t_max_s", "max_abs_lat_mm", "rmse_lat_mm",
                     "mean_abs_lat_mm", "max_head_err_deg", "lost_ratio", "lost_events",
                     "pwm_sat_ratio", "steer_flips", "stop_triggered", "completed",
                     "settled", "score", "pass"])
        rng = __import__("random").Random(1)
        for kp in [2.0, 4.0, 6.0]:
            for sp in [1.0, 1.5]:
                score = 8.0 - kp + sp * 2 + rng.uniform(-1, 1)
                ok = score < 6.0
                w.writerow([f"c_{kp}_{sp}", "straight", kp, 0.0, 0.0, 50.0, 100, sp,
                            3.0, 0.15, 0.0, 80.0, 15.0, 9.0, 28.0, 5.0,
                            f"{abs(score) + 2:.2f}", f"{abs(score) * 0.5:.2f}",
                            f"{abs(score) * 0.3:.2f}", f"{abs(score):.2f}",
                            "0.01" if ok else "0.08", "1" if not ok else "0",
                            "0.2" if ok else "0.6", "3", "0" if ok else "1",
                            "1" if ok else "0", "1" if ok else "0",
                            f"{score:.3f}", "1" if ok else "0"])

    # ---- 跑全部绘图接口 ----
    svg1 = plot_timeseries(series_csv, tmp / "timeseries.svg", title="自检 时间序列")
    svg2 = plot_track(series_csv, tmp / "track.svg",
                      track_xy=([0, 100, 200], [0, 0, 0]), title="自检 轨迹")
    svg3 = plot_sweep_heatmap(sweep_csv, "track_kp", "speed_cap_rev_s", "score",
                               tmp / "heatmap.svg", agg="median", title="自检 热力图")
    svg4 = plot_robust_bars(sweep_csv, "track_kp", "score", tmp / "bars.svg",
                            title="自检 柱状图")
    md = sweep_markdown_table(sweep_csv, tmp / "report.md", top_n=10)

    # ---- 校验：SVG 非空且可被 XML 解析；markdown 非空 ----
    for svg in (svg1, svg2, svg3, svg4):
        text = svg.read_text(encoding="utf-8")
        assert len(text) > 200, f"SVG 过小: {svg}"
        ET.fromstring(text)  # 解析失败会抛异常
        print(f"[OK] {svg.name}  ({len(text)} bytes)")

    assert len(md) > 50 and "score" in md, "markdown 表为空"
    print("[OK] markdown 表:\n" + md)
    print("[OK] viz.py 自检通过")
