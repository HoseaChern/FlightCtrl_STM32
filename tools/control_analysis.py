#!/usr/bin/env python3
"""在复平面上分析飞控串级回路的稳定性与动静态特性.

模型为连续时间线性化模型, 拉普拉斯域. 各回路由固件控制律与刚体动力学串联得到:

    角速度环    C_w(s) = K_p + K_i/s + K_d s,        P_w(s) = 1/(J s)
    姿态角环    C_theta(s) = K_theta,                 P_theta(s) = G_w(s)/s
    高度环      C_z(s) = K_z + K_vz s + K_i/z,        P_z(s) = 1/s^2
    水平速度环  C_v(s) = K_v + K_i,v/s,               P_v(s) = G_theta(s)/s

其中 G_w = C_w P_w/(1 + C_w P_w) 为角速度闭环, G_theta 为姿态角闭环.

假设: 小角度, 推力在悬停点线性化, 忽略电机与桨叶动态, 忽略 5 ms 采样与计算延迟.
连续近似在闭环带宽远低于采样频率时成立; 当前设计带宽约 20 rad/s, 为 1257 rad/s 采样频率的 1/63.

用法示例:

    python3 tools/control_analysis.py --loop attitude
    python3 tools/control_analysis.py --loop altitude --set kz=3.0 --save /tmp/alt.png
    python3 tools/control_analysis.py --loop velocity --gui
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import matplotlib
import matplotlib.style as mplstyle
import numpy as np
from matplotlib.lines import Line2D

COLOR_OPEN = "#0072B2"
COLOR_CLOSED = "#D55E00"
COLOR_LOCUS = "#7F7F7F"
COLOR_LINE = "#0072B2"
COLOR_PHASE = "#009E73"
COLOR_CURSOR = "#CC79A7"


def _cjk_font_family() -> str | None:
    """从常见系统中文字体中选第一个可用项, 不依赖用户自定义字体目录."""
    from matplotlib import font_manager

    preferred = (
        "Noto Sans CJK SC",
        "Noto Sans CJK JP",
        "Noto Sans CJK TC",
        "Source Han Sans SC",
        "WenQuanYi Zen Hei",
        "WenQuanYi Micro Hei",
        "SimHei",
        "Microsoft YaHei",
        "PingFang SC",
        "Heiti SC",
        "AR PL UMing CN",
    )
    available = {entry.name for entry in font_manager.fontManager.ttflist}
    return next((name for name in preferred if name in available), None)


def _setup_style() -> None:
    """统一出版风格. 有 seaborn 时用其接口, 否则退回 matplotlib 内置同名样式."""
    try:
        import seaborn as sns
    except ModuleNotFoundError:
        sns = None
    if sns is not None:
        sns.set_theme(context="paper", style="ticks", palette="colorblind")
    else:
        mplstyle.use("seaborn-v0_8-ticks")
    family = _cjk_font_family()
    fonts = ([family] if family is not None else []) + ["DejaVu Sans"]
    matplotlib.rcParams.update(
        {
            "font.sans-serif": fonts,
            "axes.unicode_minus": False,
            "mathtext.fontset": "stix",
            "axes.grid": True,
            "grid.color": "0.90",
            "grid.linewidth": 0.6,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "legend.frameon": True,
            "legend.framealpha": 0.92,
            "legend.edgecolor": "0.85",
        }
    )


_setup_style()


class TransferFunction:
    """有理传递函数, 系数按降幂排列."""

    __slots__ = ("num", "den")

    def __init__(self, num, den) -> None:
        self.num = _trim(np.asarray(num, dtype=float))
        self.den = _trim(np.asarray(den, dtype=float))
        if self.den.size == 0 or np.allclose(self.den, 0.0):
            raise ValueError("分母不能为零")

    def __mul__(self, other: TransferFunction) -> TransferFunction:
        return TransferFunction(np.polymul(self.num, other.num), np.polymul(self.den, other.den))

    def poles(self) -> np.ndarray:
        return np.roots(self.den) if self.den.size > 1 else np.zeros(0)

    def zeros(self) -> np.ndarray:
        return np.roots(self.num) if self.num.size > 1 else np.zeros(0)

    def dcgain(self) -> float:
        if abs(self.den[-1]) < 1e-15:
            return float("inf")
        return float(self.num[-1] / self.den[-1])

    def response(self, s: np.ndarray) -> np.ndarray:
        return np.polyval(self.num, s) / np.polyval(self.den, s)


def _trim(coeffs: np.ndarray) -> np.ndarray:
    index = np.nonzero(np.abs(coeffs) > 1e-12)[0]
    if index.size == 0:
        return np.zeros(1)
    return coeffs[index[0] :]


def tf(num, den) -> TransferFunction:
    return TransferFunction(num, den)


def feedback(forward: TransferFunction, back: TransferFunction) -> TransferFunction:
    """单位负反馈闭环 T = forward/(1 + forward*back)."""
    num = np.polymul(forward.num, back.den)
    den = np.polyadd(np.polymul(forward.den, back.den), np.polymul(forward.num, back.num))
    return TransferFunction(num, den)


def _pid(kp: float, ki: float, kd: float) -> TransferFunction:
    """$C(s) = K_p + K_i/s + K_d s$."""
    return tf([kd, kp, ki], [1.0, 0.0])


def _rate_open(p: dict[str, float]) -> TransferFunction:
    return _pid(p["kp"], p["ki"], p.get("kd", 0.0)) * tf([1.0], [p["j"], 0.0])


def _rate_closed(p: dict[str, float]) -> TransferFunction:
    return feedback(_rate_open(p), tf([1.0], [1.0]))


def _angle_open(p: dict[str, float]) -> TransferFunction:
    return tf([p["k_theta"]], [1.0]) * _rate_closed(p) * tf([1.0], [1.0, 0.0])


def _angle_closed(p: dict[str, float]) -> TransferFunction:
    return feedback(_angle_open(p), tf([1.0], [1.0]))


def _altitude_open(p: dict[str, float]) -> TransferFunction:
    return _pid(p["kz"], p["kiz"], p["kvz"]) * tf([1.0], [1.0, 0.0, 0.0])


def _velocity_open(p: dict[str, float]) -> TransferFunction:
    return _pid(p["kv"], p["kiv"], 0.0) * _angle_closed(p) * tf([1.0], [1.0, 0.0])


@dataclass(frozen=True)
class LoopSpec:
    key: str
    title: str
    description: str
    params: dict[str, float]
    limits: dict[str, tuple[float, float]]
    tunable: tuple[str, ...]
    open_loop: Callable[[dict[str, float]], TransferFunction]


LOOPS = {
    "rate": LoopSpec(
        key="rate",
        title="滚转/俯仰角速度环",
        description="$L(s) = (K_p + K_i/s + K_d s)\\cdot\\frac{1}{J s}$",
        params={"kp": 0.4, "ki": 2.0, "kd": 0.0, "j": 0.02},
        limits={
            "kp": (0.0, 2.0),
            "ki": (0.0, 10.0),
            "kd": (0.0, 1.0),
            "j": (0.005, 0.1),
        },
        tunable=("kp", "ki", "kd"),
        open_loop=_rate_open,
    ),
    "attitude": LoopSpec(
        key="attitude",
        title="姿态角环",
        description="$L(s) = K_\\theta G_w(s)/s$, $G_w = C_w P_w/(1 + C_w P_w)$",
        params={"k_theta": 4.0, "kp": 0.4, "ki": 2.0, "kd": 0.0, "j": 0.02},
        limits={
            "k_theta": (0.0, 12.0),
            "kp": (0.0, 2.0),
            "ki": (0.0, 10.0),
            "kd": (0.0, 1.0),
            "j": (0.005, 0.1),
        },
        tunable=("k_theta", "kp", "ki", "kd"),
        open_loop=_angle_open,
    ),
    "yaw": LoopSpec(
        key="yaw",
        title="偏航角速度/角度环",
        description="$L(s) = K_\\theta G_w(s)/s$, $J_z = 0.04\\ \\mathrm{kg\\,m^2}$",
        params={"k_theta": 4.0, "kp": 0.8, "ki": 4.0, "kd": 0.0, "j": 0.04},
        limits={
            "k_theta": (0.0, 12.0),
            "kp": (0.0, 4.0),
            "ki": (0.0, 20.0),
            "kd": (0.0, 1.0),
            "j": (0.01, 0.2),
        },
        tunable=("k_theta", "kp", "ki", "kd"),
        open_loop=_angle_open,
    ),
    "altitude": LoopSpec(
        key="altitude",
        title="高度环",
        description="$L(s) = (K_z + K_{vz} s + K_{iz}/s)\\cdot\\frac{1}{s^2}$",
        params={"kz": 2.0, "kvz": 3.0, "kiz": 1.0},
        limits={
            "kz": (0.0, 8.0),
            "kvz": (0.0, 12.0),
            "kiz": (0.0, 5.0),
        },
        tunable=("kz", "kvz", "kiz"),
        open_loop=_altitude_open,
    ),
    "velocity": LoopSpec(
        key="velocity",
        title="水平速度环",
        description="$L(s) = (K_v + K_{iv}/s)\\cdot G_\\theta(s)\\cdot\\frac{1}{s}$",
        params={"kv": 0.8, "kiv": 0.5, "k_theta": 4.0, "kp": 0.4, "ki": 2.0, "j": 0.02},
        limits={
            "kv": (0.0, 4.0),
            "kiv": (0.0, 3.0),
            "k_theta": (0.0, 12.0),
            "kp": (0.0, 2.0),
            "ki": (0.0, 10.0),
            "j": (0.005, 0.1),
        },
        tunable=("kv", "kiv", "k_theta", "kp", "ki"),
        open_loop=_velocity_open,
    ),
}


def char_poly(loop: TransferFunction) -> np.ndarray:
    """闭环特征多项式 $1 + L(s) = 0$ 的系数, 降幂."""
    return np.polyadd(loop.den, loop.num)


def _interp_cross(w: np.ndarray, values: np.ndarray, level: float) -> list[float]:
    diff = values - level
    index = np.nonzero(np.sign(diff[:-1]) * np.sign(diff[1:]) < 0)[0]
    crossings = []
    for i in index:
        x0, x1 = np.log10(w[i]), np.log10(w[i + 1])
        y0, y1 = diff[i], diff[i + 1]
        crossings.append(float(10.0 ** (x0 - y0 * (x1 - x0) / (y1 - y0))))
    return crossings


def _phase_deg(h: np.ndarray) -> np.ndarray:
    """连续相位, 选择使低频相位落在 (-360, 0] 的分支, 避免型别系统显示为超前."""
    phase = np.unwrap(np.angle(h)) * 180.0 / np.pi
    return phase - 360.0 * np.ceil(phase[0] / 360.0)


def stability_margins(loop: TransferFunction) -> dict[str, float | None]:
    """由开环频率响应求增益裕度与相角裕度."""
    w = np.logspace(-1.0, 4.0, 8000)
    h = loop.response(1j * w)
    mag = np.abs(h)
    phase = _phase_deg(h)
    gain_cross = _interp_cross(w, mag, 1.0)
    phase_cross = _interp_cross(w, phase, -180.0)
    wc = gain_cross[0] if gain_cross else None
    wg = phase_cross[0] if phase_cross else None
    pm = None
    if wc is not None:
        ph = float(np.interp(np.log10(wc), np.log10(w), phase))
        pm = (180.0 + ph + 180.0) % 360.0 - 180.0
    gm_db = None
    if wg is not None:
        mg = float(np.interp(np.log10(wg), np.log10(w), mag))
        gm_db = -20.0 * np.log10(max(mg, 1e-12))
    gm_linear = None if gm_db is None else float(10.0 ** (gm_db / 20.0))
    r_prime = None if gm_linear is None else float(1.0 - 1.0 / gm_linear)
    r_db = gm_db
    return {
        "wc": wc,
        "pm": pm,
        "wg": wg,
        "gm_db": gm_db,
        "gm_linear": gm_linear,
        "r_prime": r_prime,
        "r_db": r_db,
    }


def state_space(loop: TransferFunction) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """可控标准型实现, 用于数值阶跃响应."""
    den = loop.den / loop.den[0]
    num = loop.num / loop.den[0]
    order = den.size - 1
    num = np.pad(num, (max(0, order + 1 - num.size), 0))
    if num.size > order + 1:
        num = num[-(order + 1) :]
    direct = float(num[0])
    c = np.array([num[order - i] - direct * den[order - i] for i in range(order)])
    a = np.zeros((order, order))
    if order > 1:
        a[:-1, 1:] = np.eye(order - 1)
    a[-1, :] = -den[1:][::-1]
    b = np.zeros(order)
    b[-1] = 1.0
    return a, b, c, direct


def step_response(loop: TransferFunction, t_end: float, dt: float) -> tuple[np.ndarray, np.ndarray]:
    a, b, c, direct = state_space(loop)
    steps = int(np.ceil(t_end / dt)) + 1
    t = np.arange(steps) * dt
    x = np.zeros(a.shape[0])
    y = np.empty(steps)
    for k in range(steps):
        y[k] = c @ x + direct
        k1 = a @ x + b
        k2 = a @ (x + 0.5 * dt * k1) + b
        k3 = a @ (x + 0.5 * dt * k2) + b
        k4 = a @ (x + dt * k3) + b
        x = x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    return t, y


def step_metrics(t: np.ndarray, y: np.ndarray, final: float) -> dict[str, float | None]:
    """由阶跃响应按定义计算上升时间, 峰值时间, 超调与调节时间."""
    scale = abs(final) if abs(final) > 1e-9 else 1.0
    band = 0.02 * scale
    outside = np.nonzero(np.abs(y - final) > band)[0]
    settle = float(t[outside[-1] + 1]) if outside.size and outside[-1] + 1 < t.size else 0.0

    def first_at(level: float) -> float | None:
        index = np.nonzero(y >= level)[0]
        return float(t[index[0]]) if index.size else None

    t10 = first_at(0.1 * final) if final > 0 else None
    t90 = first_at(0.9 * final) if final > 0 else None
    rise = (t90 - t10) if t10 is not None and t90 is not None else None
    peak = int(np.argmax(y)) if final >= 0 else int(np.argmin(y))
    peak_value = float(y[peak])
    overshoot = max(0.0, (peak_value - final) / scale * 100.0) if final > 0 else 0.0
    return {
        "tr": rise,
        "tp": float(t[peak]) if overshoot > 1e-3 else None,
        "mp": overshoot,
        "ts": settle,
        "peak": peak_value,
        "ess": 1.0 - final,
    }


def dominant_pole(poles: np.ndarray) -> tuple[complex, float, float] | None:
    stable = [complex(p) for p in poles if p.real < -1e-9]
    if not stable:
        return None
    pole = max(stable, key=lambda z: z.real)
    if abs(pole.imag) > 1e-9:
        wn = abs(pole)
        zeta = -pole.real / wn
    else:
        wn = abs(pole.real)
        zeta = 1.0
    return pole, float(zeta), float(wn)


def static_error(loop: TransferFunction) -> dict[str, float | int]:
    """系统型别与静态误差系数."""
    poles = loop.poles()
    system_type = int(np.sum(np.abs(poles) < 1e-8))
    eps = 1e-7
    h = loop.response(np.array([eps]))[0]
    kp = float((h).real) if system_type == 0 else float("inf")
    kv = float((eps * h).real) if system_type == 1 else (0.0 if system_type > 1 else 0.0)
    ka = float((eps * eps * h).real) if system_type == 2 else 0.0
    return {"type": system_type, "kp": kp, "kv": kv, "ka": ka}


def root_locus(
    loop: TransferFunction, k_max: float, points: int = 600
) -> tuple[np.ndarray, list[np.ndarray]]:
    """标准根轨迹: 环路增益 K 乘在开环传函上, $1 + K L(s) = 0$."""
    low = max(k_max * 1e-4, 1e-6)
    gains = np.concatenate(([0.0], np.logspace(np.log10(low), np.log10(k_max), points), [1.0]))
    gains = np.unique(gains)
    roots = [np.roots(np.polyadd(loop.den, gain * loop.num)) for gain in gains]
    return gains, roots


def evaluate(spec: LoopSpec, params: dict[str, float], t_end: float | None, dt: float) -> dict:
    loop = spec.open_loop(params)
    closed = feedback(loop, tf([1.0], [1.0]))
    closed_poles = closed.poles()
    final = closed.dcgain()
    if t_end is None:
        dom = dominant_pole(closed_poles)
        scale = abs(dom[0].real) if dom is not None else 0.0
        t_end = float(np.clip(8.0 / max(scale, 0.05), 2.0, 60.0))
    _, y = step_response(closed, t_end, dt)
    t = np.arange(y.size) * dt
    return {
        "loop": loop,
        "closed": closed,
        "open_poles": loop.poles(),
        "open_zeros": loop.zeros(),
        "closed_poles": closed_poles,
        "dominant": dominant_pole(closed_poles),
        "margins": stability_margins(loop),
        "metrics": step_metrics(t, y, final),
        "static": static_error(loop),
        "t": t,
        "y": y,
        "final": final,
        "t_end": t_end,
    }


def poly_text(coeffs: np.ndarray, var: str = "s") -> str:
    terms = []
    order = coeffs.size - 1
    for i, value in enumerate(coeffs):
        power = order - i
        if abs(value) < 1e-12:
            continue
        sign = "-" if value < 0 else "+"
        magnitude = f"{abs(value):.4g}"
        if power == 0:
            body = magnitude
        elif power == 1:
            body = f"{magnitude} {var}"
        else:
            body = f"{magnitude} {var}^{power}"
        terms.append((sign, body))
    if not terms:
        return "0"
    first_sign, first_body = terms[0]
    text = ("-" if first_sign == "-" else "") + first_body
    for sign, body in terms[1:]:
        text += f" {sign} {body}"
    return text


def complex_text(value: complex) -> str:
    if abs(value.imag) < 1e-9:
        return f"{value.real:.4f}"
    return f"{value.real:.4f} {'+' if value.imag >= 0 else '-'} j{abs(value.imag):.4f}"


def print_report(spec: LoopSpec, result: dict, k_max: float) -> None:
    loop = result["loop"]
    print(f"\n== {spec.title} ({spec.key}) ==")
    print(f"模型: {spec.description}")
    print(f"开环传递函数: L(s) = ({poly_text(loop.num)}) / ({poly_text(loop.den)})")
    print("闭环特征方程: 1 + L(s) = 0")
    print(f"开环极点: {', '.join(complex_text(complex(p)) for p in result['open_poles'])}")
    if result["open_zeros"].size:
        print(f"开环零点: {', '.join(complex_text(complex(z)) for z in result['open_zeros'])}")
    poles = result["closed_poles"]
    print(f"闭环极点: {', '.join(complex_text(complex(p)) for p in poles)}")
    stable = bool(np.all(poles.real < 0.0))
    print(f"稳定性: {'稳定' if stable else '不稳定'} (max Re = {np.max(poles.real):.4f})")

    dom = result["dominant"]
    if dom is not None:
        pole, zeta, wn = dom
        print(f"主导极点: {complex_text(pole)}, zeta = {zeta:.3f}, omega_n = {wn:.3f} rad/s")
        if 0.0 < zeta < 1.0:
            predicted_mp = float(np.exp(-np.pi * zeta / np.sqrt(1.0 - zeta**2)) * 100.0)
            predicted_ts = 4.0 / (zeta * wn)
            print(
                f"二阶近似: Mp = {predicted_mp:.1f} %, ts = {predicted_ts:.3f} s "
                f"(zeta*omega_n = {zeta * wn:.3f})"
            )
        else:
            print("主导极点位于实轴, 二阶超调公式不适用")
    if result["closed"].zeros().size:
        print("注意: 闭环存在零点, 超调与调节时间以仿真值为准, 二阶公式仅作初值")

    metrics = result["metrics"]
    print(
        "闭环单位阶跃: "
        f"tr = {_num(metrics['tr'])} s, tp = {_num(metrics['tp'])} s, "
        f"Mp = {_num(metrics['mp'])} %, ts = {_num(metrics['ts'])} s, "
        f"ess = {_num(metrics['ess'])}"
    )
    margins = result["margins"]
    wg_text = "∞" if margins["wg"] is None else f"{margins['wg']:.3f}"
    gm_text = "∞" if margins["gm_linear"] is None else f"{margins['gm_linear']:.3f}"
    r_prime_text = "1.000" if margins["r_prime"] is None else f"{margins['r_prime']:.3f}"
    r_text = "∞" if margins["r_db"] is None else f"{margins['r_db']:.3f}"
    print(
        "频率裕度: "
        f"wc = {_num(margins['wc'])} rad/s, PM = {_num(margins['pm'])} deg, "
        f"wg = {wg_text} rad/s, GM = {gm_text}, R' = {r_prime_text}, R = {r_text} dB"
    )
    static = result["static"]
    print(
        f"系统型别: {static['type']}, Kp = {_num(static['kp'])}, "
        f"Kv = {_num(static['kv'])}, Ka = {_num(static['ka'])}"
    )
    if static["type"] == 0:
        print(
            f"单位阶跃稳态误差: {_num(1.0 / (1.0 + static['kp']))}, 单位斜坡与抛物线稳态误差: inf"
        )
    elif static["type"] == 1:
        print(
            f"单位阶跃稳态误差: 0, 单位斜坡稳态误差: {_num(1.0 / static['kv'])}, "
            "单位抛物线稳态误差: ∞"
        )
    elif static["type"] == 2:
        print(f"单位阶跃与斜坡稳态误差: 0, 单位抛物线稳态误差: {_num(1.0 / static['ka'])}")
    else:
        print("单位阶跃, 斜坡与抛物线稳态误差: 0")
    if static["type"] >= 2:
        print(
            "注意: 含多个积分环节时相角不单调, 幅值裕度按首个 -180 度穿越读取, 判稳以闭环极点为准"
        )
    print(f"根轨迹: 环路增益 K 从 0 到 {k_max:g}, 当前 K = 1")

    print("\n公式:")
    print("  主导极点 s = sigma +/- j*omega_d")
    print("  omega_n = sqrt(sigma^2 + omega_d^2), zeta = -sigma/omega_n")
    print("  超调 Mp = exp(-pi*zeta/sqrt(1 - zeta^2))")
    print("  调节时间 ts ~= 4/(zeta*omega_n), 2 % 误差带")
    print("  相角裕度 PM = 180 deg + angle(L(j*wc)), |L(j*wc)| = 1")
    print("  幅值裕度 GM = -20*log10|L(j*wg)|, angle(L(j*wg)) = -180 deg")
    print("  静态误差: 0 型 ess = 1/(1+Kp), 1 型 ess_ramp = 1/Kv")
    print("  连续时间近似, 未含 5 ms 采样与执行器动态")


def _num(value: float | None, digits: int = 3) -> str:
    if value is None:
        return "NA"
    return f"{value:.{digits}f}"


def build_layout(fig, slider_rows: int):
    """Create the four analysis axes and optional GUI slider row."""
    from matplotlib.gridspec import GridSpec

    bottom = 0.06 + 0.05 * slider_rows
    outer = GridSpec(
        2,
        2,
        figure=fig,
        left=0.07,
        right=0.97,
        top=0.90,
        bottom=bottom,
        hspace=0.40,
        wspace=0.24,
    )
    inner = outer[1, 1].subgridspec(2, 1, hspace=0.10)
    ax_mag = fig.add_subplot(inner[0])
    ax_phase = fig.add_subplot(inner[1], sharex=ax_mag)
    axes = {
        "pz": fig.add_subplot(outer[0, 0]),
        "rl": fig.add_subplot(outer[0, 1]),
        "step": fig.add_subplot(outer[1, 0]),
        "mag": ax_mag,
        "phase": ax_phase,
    }
    slider_axes = [fig.add_axes([0.18, 0.03 + 0.045 * i, 0.64, 0.022]) for i in range(slider_rows)]
    return axes, slider_axes


def draw_axes(axes, result: dict, k_max: float):
    radius = _complex_radius(result)
    _draw_pz(axes["pz"], result, radius)
    _draw_root_locus(axes["rl"], result, k_max, radius)
    _draw_step(axes["step"], result)
    _draw_bode(axes["mag"], axes["phase"], result)
    panels = (("pz", "(a)"), ("rl", "(b)"), ("step", "(c)"), ("mag", "(d)"))
    for key, label in panels:
        axes[key].text(
            -0.14,
            1.02,
            label,
            transform=axes[key].transAxes,
            fontsize=11,
            fontweight="bold",
            va="bottom",
            ha="left",
        )


def _complex_radius(result: dict) -> float:
    """Return a shared radius so the pole-zero and root-locus panels align."""
    """两幅复平面图共用同一坐标半径, 保证极点, 零点与根轨迹可直接对照."""
    values = np.concatenate([result["open_poles"], result["open_zeros"], result["closed_poles"]])
    return max(1.0, 1.3 * float(np.max(np.abs(values))))


def _pz_handles(has_open_zeros: bool) -> list[Line2D]:
    handles = [
        Line2D(
            [],
            [],
            ls="None",
            marker="x",
            color=COLOR_OPEN,
            markersize=7,
            markeredgewidth=1.4,
            label="开环极点",
        )
    ]
    if has_open_zeros:
        handles.append(
            Line2D(
                [],
                [],
                ls="None",
                marker="o",
                markerfacecolor="none",
                markeredgecolor=COLOR_OPEN,
                markersize=7,
                markeredgewidth=1.4,
                label="开环零点",
            )
        )
    handles.append(
        Line2D(
            [],
            [],
            ls="None",
            marker="x",
            color=COLOR_CLOSED,
            markersize=7,
            markeredgewidth=1.4,
            label="闭环极点",
        )
    )
    return handles


def _draw_pz(ax, result: dict, radius: float) -> None:
    """Draw open/closed poles, open zeros and constant-damping rays."""
    ax.clear()
    open_poles = result["open_poles"]
    open_zeros = result["open_zeros"]
    closed_poles = result["closed_poles"]
    for zeta in (0.3, 0.5, 0.7):
        slope = np.tan(np.arccos(zeta))
        ax.plot(
            [-radius, 0.0], [0.0, radius * slope], color="0.82", lw=0.7, ls=(0, (5, 4)), zorder=0
        )
        ax.plot(
            [-radius, 0.0], [0.0, -radius * slope], color="0.82", lw=0.7, ls=(0, (5, 4)), zorder=0
        )
    ax.scatter(
        open_poles.real, open_poles.imag, marker="x", s=64, c=COLOR_OPEN, linewidths=1.4, zorder=3
    )
    if open_zeros.size:
        ax.scatter(
            open_zeros.real,
            open_zeros.imag,
            marker="o",
            s=64,
            facecolors="none",
            edgecolors=COLOR_OPEN,
            linewidths=1.4,
            zorder=3,
        )
    ax.scatter(
        closed_poles.real,
        closed_poles.imag,
        marker="x",
        s=72,
        c=COLOR_CLOSED,
        linewidths=1.5,
        zorder=4,
    )
    ax.axhline(0.0, color="0.75", lw=0.8, ls=":")
    ax.axvline(0.0, color="0.75", lw=0.8, ls=":")
    ax.set_xlim(-radius, 0.45 * radius)
    ax.set_ylim(-radius, radius)
    ax.set_title("零极点分布")
    ax.set_xlabel(r"实部 $\mathrm{Re}(s)$ / (rad/s)")
    ax.set_ylabel(r"虚部 $\mathrm{Im}(s)$ / (rad/s)")
    handles = _pz_handles(open_zeros.size > 0)
    handles.append(
        Line2D(
            [],
            [],
            color="0.82",
            lw=0.8,
            ls=(0, (5, 4)),
            label="等阻尼比线 (0.3, 0.5, 0.7)",
        )
    )
    ax.legend(handles=handles, loc="upper right", fontsize=8)


def _draw_root_locus(ax, result: dict, k_max: float, radius: float) -> None:
    """Draw the standard loop-gain root locus and current K=1 poles."""
    ax.clear()
    _gains, roots = root_locus(result["loop"], k_max)
    for values in roots:
        ax.scatter(values.real, values.imag, s=6, c=COLOR_LOCUS, alpha=0.50, linewidths=0, zorder=2)
    open_poles = result["open_poles"]
    open_zeros = result["open_zeros"]
    closed_poles = result["closed_poles"]
    ax.scatter(
        open_poles.real, open_poles.imag, marker="x", s=64, c=COLOR_OPEN, linewidths=1.4, zorder=3
    )
    if open_zeros.size:
        ax.scatter(
            open_zeros.real,
            open_zeros.imag,
            marker="o",
            s=64,
            facecolors="none",
            edgecolors=COLOR_OPEN,
            linewidths=1.4,
            zorder=3,
        )
    ax.scatter(
        closed_poles.real,
        closed_poles.imag,
        marker="x",
        s=90,
        c=COLOR_CLOSED,
        linewidths=1.5,
        zorder=4,
    )
    ax.axhline(0.0, color="0.75", lw=0.8, ls=":")
    ax.axvline(0.0, color="0.75", lw=0.8, ls=":")
    ax.set_xlim(-radius, 0.45 * radius)
    ax.set_ylim(-radius, radius)
    ax.set_title(f"根轨迹 (环路增益 K: 0 至 {k_max:g}, 当前 K = 1)")
    ax.set_xlabel(r"实部 $\mathrm{Re}(s)$ / (rad/s)")
    ax.set_ylabel(r"虚部 $\mathrm{Im}(s)$ / (rad/s)")
    handles = _pz_handles(open_zeros.size > 0)
    handles.append(
        Line2D(
            [],
            [],
            ls="None",
            marker=".",
            color=COLOR_LOCUS,
            markersize=5,
            alpha=0.6,
            label="根轨迹",
        )
    )
    ax.legend(handles=handles, loc="upper left", fontsize=8)


def _draw_step(ax, result: dict) -> None:
    """Draw the closed-loop unit step response with time-domain metrics."""
    ax.clear()
    t = result["t"]
    y = result["y"]
    final = result["final"]
    metrics = result["metrics"]
    ax.plot(t, y, color=COLOR_LINE, lw=1.5, label="闭环响应")
    if abs(final) < 1e9:
        ax.axhline(final, color="0.45", lw=0.8, ls="--", label="稳态值")
        band = 0.02 * abs(final)
        ax.fill_between(
            t,
            final - band,
            final + band,
            color="0.75",
            alpha=0.30,
            linewidth=0,
            label=r"$\pm2\%$ 带",
        )
        if metrics["tp"] is not None:
            ax.scatter(
                [metrics["tp"]], [metrics["peak"]], color=COLOR_CLOSED, s=28, zorder=4, label="峰值"
            )
    ax.set_title("闭环单位阶跃响应")
    ax.set_xlabel(r"时间 $t$ / s")
    ax.set_ylabel(r"输出 $y(t)$")
    dom = result["dominant"]
    if dom is None:
        zeta = wn = wd = None
    else:
        zeta = dom[1]
        wn = dom[2]
        wd = wn * np.sqrt(max(0.0, 1.0 - zeta**2)) if zeta < 1.0 else 0.0
    text = (
        rf"$t_r$ = {_num(metrics['tr'])} s"
        "\n"
        rf"$t_p$ = {_num(metrics['tp'])} s"
        "\n"
        rf"$\sigma\%$ = {_num(metrics['mp'])} %"
        "\n"
        rf"$t_s$ = {_num(metrics['ts'])} s"
        "\n"
        rf"$e_{{ss}}$ = {_num(metrics['ess'])}"
        "\n"
        rf"$\zeta$ = {_num(zeta)}"
        "\n"
        rf"$\omega_n$ = {_num(wn)} rad/s"
        "\n"
        rf"$\omega_d$ = {_num(wd)} rad/s"
    )
    ax.text(
        0.97,
        0.55,
        text,
        transform=ax.transAxes,
        ha="right",
        va="center",
        fontsize=7.5,
        linespacing=1.3,
        bbox={
            "boxstyle": "round,pad=0.32",
            "facecolor": "white",
            "edgecolor": "0.8",
            "alpha": 0.92,
        },
    )
    ax.legend(loc="lower right", fontsize=8)


def _draw_bode(ax_mag, ax_phase, result: dict) -> None:
    """Draw magnitude/phase and annotate wc, wg, gamma, GM, R' and R."""
    loop = result["loop"]
    w = np.logspace(-1.0, 4.0, 2000)
    h = loop.response(1j * w)
    mag_db = 20.0 * np.log10(np.maximum(np.abs(h), 1e-12))
    phase = _phase_deg(h)
    margins = result["margins"]
    for ax in (ax_mag, ax_phase):
        ax.clear()
        ax.set_xscale("log")
        ax.grid(True, which="major", alpha=0.35)
        ax.grid(False, which="minor")
        if margins["wc"] is not None:
            ax.axvline(margins["wc"], color=COLOR_PHASE, lw=1.0, ls="--", zorder=1)
        if margins["wg"] is not None:
            ax.axvline(margins["wg"], color=COLOR_CURSOR, lw=1.0, ls=":", zorder=1)
    ax_mag.plot(w, mag_db, color=COLOR_LINE, lw=1.5)
    ax_mag.axhline(0.0, color="0.45", lw=0.8)
    ax_mag.set_ylabel(r"$|L(j\omega)|$ / dB")
    ax_mag.set_title("Bode 图")
    ax_mag.set_xlabel("")
    ax_mag.tick_params(labelbottom=False)
    gm_linear = margins["gm_linear"]
    wg_text = r"$\infty$" if margins["wg"] is None else f"{margins['wg']:.3f}"
    gm_text = r"$\infty$" if gm_linear is None else f"{gm_linear:.3f}"
    r_prime_text = r"1.000" if margins["r_prime"] is None else f"{margins['r_prime']:.3f}"
    r_text = r"$+\infty$" if margins["r_db"] is None else f"{margins['r_db']:.1f}"
    ax_mag.text(
        0.03,
        0.06,
        rf"$\omega_c$ = {_num(margins['wc'])} rad/s"
        "\n"
        rf"$\omega_g$ = {wg_text} rad/s"
        "\n"
        rf"$\gamma$ = {_num(margins['pm'], 1)} deg"
        "\n"
        rf"$GM$ = {gm_text}"
        "\n"
        rf"$R'$ = {r_prime_text}"
        "\n"
        rf"$R$ = {r_text} dB",
        transform=ax_mag.transAxes,
        fontsize=8,
        va="bottom",
        linespacing=1.35,
        bbox={
            "boxstyle": "round,pad=0.35",
            "facecolor": "white",
            "edgecolor": "0.8",
            "alpha": 0.92,
        },
    )
    ax_phase.plot(w, phase, color=COLOR_PHASE, lw=1.5)
    ax_phase.axhline(-180.0, color="0.45", lw=0.8, ls="--")
    ax_phase.set_ylabel(r"$\angle L(j\omega)$ / deg")
    ax_phase.set_xlabel(r"$\omega$ / (rad/s)")


def run_gui(spec: LoopSpec, params: dict[str, float], opts: argparse.Namespace) -> None:
    """Open the interactive slider window and redraw on every change."""
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Slider

    fig = plt.figure(figsize=(15.0, 10.0))
    axes, slider_axes = build_layout(fig, len(spec.tunable))
    sliders = []
    for ax, key in zip(slider_axes, spec.tunable, strict=False):
        low, high = spec.limits[key]
        slider = Slider(ax, key, low, high, valinit=params[key])
        sliders.append((key, slider))

    def refresh(_value=None) -> None:
        for key, slider in sliders:
            params[key] = float(slider.val)
        result = evaluate(spec, params, opts.t_end, opts.dt)
        draw_axes(axes, result, _k_max(opts))
        fig.canvas.draw_idle()

    for _key, slider in sliders:
        slider.on_changed(refresh)
    refresh()
    fig.suptitle(f"{spec.title}: 调整参数观察极点, 根轨迹, 阶跃与 Bode")
    plt.show()


def _k_max(opts: argparse.Namespace) -> float:
    return float(opts.rl_max) if opts.rl_max is not None else 100.0


def parse_args() -> argparse.Namespace:
    """Parse loop, parameter overrides, plotting and export options."""
    parser = argparse.ArgumentParser(description="复平面上的飞控回路稳定性与动态性能分析")
    parser.add_argument("--loop", choices=sorted(LOOPS), default="attitude", help="待分析回路")
    parser.add_argument(
        "--set",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="覆盖控制器或对象参数, 可重复",
    )
    parser.add_argument("--rl-max", type=float, default=None, help="根轨迹环路增益上限, 缺省 100")
    parser.add_argument("--t-end", type=float, default=None, help="阶跃响应仿真时长")
    parser.add_argument("--dt", type=float, default=5e-4, help="阶跃响应积分步长")
    parser.add_argument("--save", type=Path, default=None, help="保存 PNG 路径")
    parser.add_argument("--show", action="store_true", help="显示绘图窗口")
    parser.add_argument("--gui", action="store_true", help="打开可调参数的交互窗口")
    parser.add_argument("--show-params", action="store_true", help="打印回路缺省参数后退出")
    return parser.parse_args()


def main() -> None:
    """Run one analysis, print the report and save/show the figure."""
    opts = parse_args()
    spec = LOOPS[opts.loop]
    params = dict(spec.params)
    for item in opts.set:
        if "=" not in item:
            raise SystemExit(f"参数格式应为 KEY=VALUE: {item}")
        key, raw = item.split("=", 1)
        key = key.strip()
        if key not in params:
            raise SystemExit(f"未知参数 {key}, 可选: {', '.join(params)}")
        params[key] = float(raw)

    if opts.show_params:
        print(f"{spec.title} 缺省参数:")
        for key, value in spec.params.items():
            print(f"  {key} = {value:g}")
        print("根轨迹缺省扫描: 环路增益 K 从 0 到 100")
        return

    if opts.gui:
        run_gui(spec, params, opts)
        return

    result = evaluate(spec, params, opts.t_end, opts.dt)
    print_report(spec, result, _k_max(opts))

    import matplotlib.pyplot as plt

    fig = plt.figure(figsize=(15.0, 10.0))
    axes, _ = build_layout(fig, 0)
    draw_axes(axes, result, _k_max(opts))
    fig.suptitle(f"{spec.title}: 复平面分析")
    target = opts.save
    if target is None:
        target = Path("experiments/run") / f"control_{spec.key}.png"
    target.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(target, dpi=150)
    print(f"图像已保存: {target}")
    if opts.show:
        plt.show()


if __name__ == "__main__":
    main()
