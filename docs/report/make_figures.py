#!/usr/bin/env python3
"""生成报告用的控制回路分析图与参数辨识对比图.

回路图复用 ``tools/control_analysis.py`` 的传递函数模型、裕度与阶跃指标, 只调整
画布尺寸与字号, 使四联图在 A4 正文宽度下可读; 辨识图使用实验文档中的系数.

用法:

    python3 docs/report/make_figures.py
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.style as mplstyle  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent / "figures"
LOOPS = ("rate", "attitude", "altitude", "velocity")


def _load_analysis():
    """按文件路径加载仓库内的控制分析模块."""
    path = ROOT / "tools" / "control_analysis.py"
    spec = importlib.util.spec_from_file_location("control_analysis", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"无法加载 {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules["control_analysis"] = module
    spec.loader.exec_module(module)
    return module


def make_identify_figure(family: str | None) -> None:
    """绘制推力与反扭矩系数辨识结果."""
    matplotlib.rcParams["font.sans-serif"] = ([family] if family else []) + ["DejaVu Sans"]
    fig, axes = plt.subplots(1, 2, figsize=(7.8, 3.1))
    kt_x = [0, 1]
    kt_meas = [8.292, 8.289]
    kt_nom = 8.30
    axes[0].bar(kt_x, kt_meas, width=0.45, color="#0072B2", label="实测")
    axes[0].axhline(kt_nom, color="#D55E00", ls="--", lw=1.0, label="标定值")
    axes[0].set_xticks(kt_x, ["$\\omega=765$", "$\\omega=865$"])
    axes[0].set_ylim(8.0, 8.5)
    axes[0].set_ylabel(r"$k_T$ / ($10^{-6}$ N/(rad/s)$^2$)")
    axes[0].set_title("推力系数")
    for x, value in zip(kt_x, kt_meas, strict=True):
        axes[0].text(x, value + 0.025, f"{value:.3f}", ha="center", fontsize=8)

    q_x = [0, 1]
    q_meas = [5.42, 7.05]
    q_nom = 8.30
    axes[1].bar(q_x, q_meas, width=0.45, color="#009E73", label="实测")
    axes[1].axhline(q_nom, color="#D55E00", ls="--", lw=1.0, label="标定值")
    axes[1].set_xticks(q_x, ["逆时针加力", "顺时针加力"])
    axes[1].set_ylim(0.0, 9.5)
    axes[1].set_ylabel(r"$q$ / ($10^{-8}$ N$\cdot$m/(rad/s)$^2$)")
    axes[1].set_title("反扭矩等效系数")
    for x, value in zip(q_x, q_meas, strict=True):
        axes[1].text(x, value + 0.25, f"{value:.2f}", ha="center", fontsize=8)
    fig.tight_layout()
    target = OUT / "identify.pdf"
    fig.savefig(target, dpi=200)
    plt.close(fig)
    print(f"已生成 {target}")


def main() -> None:
    """生成三个回路的零极点、根轨迹、阶跃与 Bode 图."""
    analysis = _load_analysis()
    mplstyle.use("seaborn-v0_8-ticks")
    family = analysis._cjk_font_family()
    matplotlib.rcParams.update(
        {
            "font.sans-serif": ([family] if family else []) + ["DejaVu Sans"],
            "axes.unicode_minus": False,
            "font.size": 11,
            "axes.titlesize": 11,
            "axes.labelsize": 10,
            "xtick.labelsize": 9,
            "ytick.labelsize": 9,
            "legend.fontsize": 8,
            "figure.titlesize": 13,
        }
    )

    OUT.mkdir(parents=True, exist_ok=True)
    for key in LOOPS:
        loop = analysis.LOOPS[key]
        result = analysis.evaluate(loop, dict(loop.params), None, 5e-4)
        fig = plt.figure(figsize=(9.0, 6.4))
        axes, _ = analysis.build_layout(fig, 0)
        analysis.draw_axes(axes, result, 100.0)
        fig.suptitle(f"{loop.title}: 复平面分析")
        target = OUT / f"loop_{key}.pdf"
        fig.savefig(target, dpi=200)
        plt.close(fig)
        print(f"已生成 {target}")
    make_identify_figure(family)


if __name__ == "__main__":
    main()
