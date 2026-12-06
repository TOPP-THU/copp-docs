"""Generate the figures of the example page ``docs/examples/polyline-fitting.zh.md``.

The script builds the same rounded cam contour and limits as the page, plans
the interpolating spline and tolerance-fitted paths with TOPP2-RA and two
TOPP3-SOCP linearizations, and writes SVG figures to
``docs/assets/images/examples/polyline-fitting/``, each in English
(``name.svg``) and Chinese (``name.zh.svg``). It also prints the numbers quoted
on the page: the same contour without rounding, a wider tolerance sweep, and
how far each fitted path is from the exact contour.

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/polyline_fitting_figures.py [--png]
"""

from __future__ import annotations

import sys
import time

import numpy as np

import copp_py as copp

from figure_style import (
    BAND,
    BLUE,
    INK,
    INK_2,
    LIMIT,
    ORANGE,
    REFERENCE,
    plt,
    save,
    style_axes,
    use_style,
)

FOLDER = "examples/polyline-fitting"
LANGUAGES = ("zh", "en")

# ---------------------------------------------------------------------------
# The example (kept identical to the Python tab of the page)
# ---------------------------------------------------------------------------
NUM_POINTS = 701
NUM_S = 2801
VEL_MAX, ACC_MAX, JERK_MAX = 150.0, 3000.0, 1.0e5
PAGE_TOLERANCES = (0.001, 0.005, 0.02, 0.05)  # mm
SWEEP_TOLERANCES = (0.0005, 0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1)  # mm
SHOWN_TOLERANCE = 0.02  # mm, the fitted path drawn in the derivative figure

THETA = 2.0 * np.pi * np.arange(NUM_POINTS) / (NUM_POINTS - 1)
RADIUS = 20.0 + 3.0 * np.cos(5.0 * THETA)
EXACT = np.column_stack([RADIUS * np.cos(THETA), RADIUS * np.sin(THETA)])
POINTS = np.floor(EXACT * 1000.0 + 0.5) / 1000.0
STEP = np.diff(POINTS, axis=0)
CHORD = np.concatenate([[0.0], np.cumsum(np.sqrt(STEP[:, 0] ** 2 + STEP[:, 1] ** 2))])
LENGTH = CHORD[-1]
S = np.arange(NUM_S) / (NUM_S - 1)
VALLEYS = CHORD[70 * (2 * np.arange(5) + 1)]  # arc length of the 5 concave valleys, theta = (2m + 1) pi / 5

TEXT = {
    "zh": {
        "contour_title": "凸轮轮廓：701 个点，坐标保留到 0.001 mm",
        "points": "折线点",
        "start": "起点和终点",
        "valley": "凹处",
        "x": r"$x\ (\mathrm{mm})$",
        "y": r"$y\ (\mathrm{mm})$",
        "jerk_title": "三阶导数：舍入误差使插值样条处处起伏",
        "jerk_y": r"$\max_j|q_j'''|\ (\mathrm{mm}^{-2})$",
        "binned": "每 0.5 mm 弧长内的最大值",
        "speed_title": "三阶时间最优轨迹的合成速度",
        "speed_y": r"速度 $(\mathrm{mm/s})$",
        "arc": r"沿轮廓的弧长 $(\mathrm{mm})$",
        "interp": "插值样条",
        "fit": "容差拟合，20 µm",
        "exact": "无舍入的同一组点（参考）",
        "tf_title": "终端时间",
        "tf_y": r"$t_\mathrm{f}\ (\mathrm{s})$",
        "tol_x": r"容差 $(\mathrm{\mu m})$",
        "fit3": "容差拟合，TOPP3-SOCP",
        "fit2": "容差拟合，TOPP2-RA",
        "interp3": "插值样条，TOPP3-SOCP",
        "exact3": "无舍入，TOPP3-SOCP",
        "spans_title": "拟合所用的段数",
        "spans_y": "段数",
        "segments": "折线的段数 700",
    },
    "en": {
        "contour_title": "Cam contour: 701 points, coordinates kept to 0.001 mm",
        "points": "polyline points",
        "start": "start and end",
        "valley": "valley",
        "x": r"$x\ (\mathrm{mm})$",
        "y": r"$y\ (\mathrm{mm})$",
        "jerk_title": "Third derivative: rounding makes the interpolating spline ripple everywhere",
        "jerk_y": r"$\max_j|q_j'''|\ (\mathrm{mm}^{-2})$",
        "binned": "maximum over each 0.5 mm of arc length",
        "speed_title": "Path speed of the third-order time-optimal trajectory",
        "speed_y": r"speed $(\mathrm{mm/s})$",
        "arc": r"arc length along the contour $(\mathrm{mm})$",
        "interp": "interpolating spline",
        "fit": "tolerance fitting, 20 µm",
        "exact": "same points without rounding (reference)",
        "tf_title": "Terminal time",
        "tf_y": r"$t_\mathrm{f}\ (\mathrm{s})$",
        "tol_x": r"tolerance $(\mathrm{\mu m})$",
        "fit3": "tolerance fitting, TOPP3-SOCP",
        "fit2": "tolerance fitting, TOPP2-RA",
        "interp3": "interpolating spline, TOPP3-SOCP",
        "exact3": "without rounding, TOPP3-SOCP",
        "spans_title": "Spans used by the fit",
        "spans_y": "spans",
        "segments": "700 polyline segments",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"


def fitted(points, tolerance):
    return copp.Path.from_waypoints_fitting(points, tolerance=tolerance, parameters=CHORD / LENGTH)


def plan(path):
    """TOPP2-RA t_f, TOPP3-SOCP t_f after two linearizations, and the final profile."""
    robot = copp.Robot(2, capacity=NUM_S)
    robot.append_s(S)
    robot.set_q_from_path_3rd(path, 0, NUM_S)
    for add, limit in ((robot.add_velocity_limits, VEL_MAX), (robot.add_acceleration_limits, ACC_MAX),
                       (robot.add_jerk_limits, JERK_MAX)):
        add(np.full(2, limit), np.full(2, -limit), start_idx_s=0, length=NUM_S)
    problem = copp.solver.topp2_ra.Problem(robot.constraints, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0))
    a_lin = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
    t_final2 = copp.interpolation.s_to_t_topp2(S, a_lin, 0.0)[0]
    b_lin = None
    for _ in range(2):
        problem = copp.solver.topp3_socp.Problem(robot.constraints, a_lin, idx_s_start=0, a_boundary=(0.0, 0.0),
                                                 b_boundary=(0.0, 0.0), b_linearization=b_lin)
        profile = copp.solver.topp3_socp.solve(problem, copp.solver.topp3_socp.Options())
        a_lin, b_lin = profile.a, profile.b
    return t_final2, copp.interpolation.s_to_t_topp3(S, profile, 0.0)[0], profile


def exact_deviation(path):
    """Largest radial distance (mm) of a path from the exact contour r = 20 + 3 cos(5 theta)."""
    q = np.asarray(path.evaluate_q(np.linspace(0.0, 1.0, 200001)).q)
    phi = np.arctan2(q[:, 1], q[:, 0])
    return float(np.abs(np.hypot(q[:, 0], q[:, 1]) - (20.0 + 3.0 * np.cos(5.0 * phi))).max())


def third_derivative(path, s):
    """max_j |d^3 q_j / d(arc length)^3| in 1/mm^2, with the arc length taken as s * LENGTH."""
    return np.abs(np.asarray(path.evaluate_up_to_3rd(s).dddq)).max(axis=1) / LENGTH**3


def binned_max(path, width=0.5):
    """Centres (mm) and the maximum third derivative within each `width` mm of arc length."""
    s_fine = np.linspace(0.0, 1.0, 40001)
    values = third_derivative(path, s_fine)
    edges = np.arange(0.0, LENGTH + width, width)
    idx = np.minimum(np.digitize(s_fine * LENGTH, edges) - 1, len(edges) - 2)
    out = np.zeros(len(edges) - 1)
    np.maximum.at(out, idx, values)
    return 0.5 * (edges[:-1] + edges[1:]), out


def speed(path, profile):
    dq = np.asarray(path.evaluate_up_to_2nd(S).dq)
    return np.sqrt(np.maximum(np.asarray(profile.a), 0.0)) * np.hypot(dq[:, 0], dq[:, 1])


def solve_all():
    paths = {
        "interp": copp.Path.from_waypoints_interpolating(POINTS),
        "exact": copp.Path.from_waypoints_interpolating(EXACT),
        "fit": fitted(POINTS, SHOWN_TOLERANCE),
    }
    plans = {key: plan(path) for key, path in paths.items()}
    sweep = []
    for tolerance in SWEEP_TOLERANCES:
        start = time.perf_counter()
        path = fitted(POINTS, tolerance)
        build_ms = 1e3 * (time.perf_counter() - start)
        report = path.smoothing_report
        t_final2, t_final3, _ = plan(path)
        sweep.append({"tolerance": tolerance, "spans": report.segments, "max_errors": np.asarray(report.max_errors),
                      "t2": t_final2, "t3": t_final3, "build_ms": build_ms, "exact": exact_deviation(path)})
    return paths, plans, sweep


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def mark_valleys(ax, lang, label=True):
    for k, s_mm in enumerate(VALLEYS):
        ax.axvspan(s_mm - 1.5, s_mm + 1.5, color=BAND, linewidth=0, zorder=0,
                   label=TEXT[lang]["valley"] if (label and k == 0) else None)


def figure_contour(lang):
    text = TEXT[lang]
    fig, ax = plt.subplots(figsize=(4.6, 4.4))
    ax.plot(POINTS[:, 0], POINTS[:, 1], ".", color=BLUE, markersize=1.6, label=text["points"], zorder=2)
    ax.plot([POINTS[0, 0]], [POINTS[0, 1]], "o", color=INK, markersize=5, label=text["start"], zorder=3)
    tangent = POINTS[12] - POINTS[0]
    ax.annotate("", xy=POINTS[0] + 3.0 * tangent / np.linalg.norm(tangent) + np.array([0.9, 0.0]),
                xytext=POINTS[0] + np.array([0.9, 0.0]),
                arrowprops={"arrowstyle": "-|>", "color": INK_2, "linewidth": 1.0})
    for k, idx in enumerate(70 * (2 * np.arange(5) + 1)):
        direction = POINTS[idx] / np.linalg.norm(POINTS[idx])
        ax.annotate(f"V{k + 1}", POINTS[idx], xytext=POINTS[idx] - 3.2 * direction, color=INK_2, fontsize=8.5,
                    ha="center", va="center")
    ax.set_aspect("equal")
    lim = 26.0
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_xlabel(text["x"])
    ax.set_ylabel(text["y"])
    ax.set_title(text["contour_title"], loc="left", fontsize=10)
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.13), ncol=2, borderaxespad=0.0)
    style_axes(ax)
    fig.tight_layout()
    return fig


def figure_derivative(paths, plans, lang):
    text = TEXT[lang]
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 5.2), sharex=True)
    cases = (("interp", text["interp"], ORANGE, 1.1), ("fit", text["fit"], BLUE, 1.3))
    for key, label, color, width in cases:
        axes[0].plot(*binned_max(paths[key]), color=color, linewidth=width, drawstyle="steps-mid", label=label,
                     zorder=2)
        axes[1].plot(S * LENGTH, speed(paths[key], plans[key][2]), color=color, linewidth=width, label=label,
                     zorder=2)
    axes[0].plot(*binned_max(paths["exact"]), color=REFERENCE, linewidth=1.0, linestyle=(0, (3, 2)),
                 drawstyle="steps-mid", label=text["exact"], zorder=3)
    axes[0].text(0.995, 0.97, text["binned"], transform=axes[0].transAxes, ha="right", va="top", color=INK_2,
                 fontsize=8.5)
    axes[1].plot(S * LENGTH, speed(paths["exact"], plans["exact"][2]), color=REFERENCE, linewidth=1.0,
                 linestyle=(0, (3, 2)), label=text["exact"], zorder=3)
    axes[0].set_yscale("log")
    axes[0].set_ylim(5e-3, 5.0)
    axes[0].set_ylabel(text["jerk_y"])
    axes[0].set_title(text["jerk_title"], loc="left", fontsize=10)
    axes[1].set_ylabel(text["speed_y"])
    axes[1].set_ylim(0.0, 220.0)
    axes[1].set_title(text["speed_title"], loc="left", fontsize=10)
    axes[1].set_xlabel(text["arc"])
    axes[1].set_xlim(0.0, LENGTH)
    for k, ax in enumerate(axes):
        mark_valleys(ax, lang, label=(k == 1))
        style_axes(ax)
    axes[1].legend(loc="upper left", bbox_to_anchor=(0.0, -0.28), ncol=4, borderaxespad=0.0)
    fig.tight_layout(h_pad=1.0)
    return fig


def figure_tolerance(plans, sweep, lang):
    text = TEXT[lang]
    tol_um = np.array([row["tolerance"] for row in sweep]) * 1000.0
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(8.4, 3.6), gridspec_kw={"width_ratios": [1.5, 1.0]})
    ax1.plot(tol_um, [row["t3"] for row in sweep], color=BLUE, marker="o", markersize=3.5, label=text["fit3"],
             zorder=3)
    ax1.plot(tol_um, [row["t2"] for row in sweep], color=ORANGE, marker="o", markersize=3.0, linewidth=1.0,
             label=text["fit2"], zorder=2)
    ax1.axhline(plans["interp"][1], color=BLUE, linewidth=0.9, linestyle=(0, (5, 3)), label=text["interp3"],
                zorder=1)
    ax1.axhline(plans["exact"][1], color=REFERENCE, linewidth=0.9, linestyle=(0, (2, 2)), label=text["exact3"],
                zorder=1)
    ax1.set_xscale("log")
    ax1.set_xticks(tol_um)
    ax1.set_xticklabels([f"{t:g}" for t in tol_um])
    ax1.minorticks_off()
    ax1.set_ylim(0.0, 6.0)
    ax1.set_xlabel(text["tol_x"])
    ax1.set_ylabel(text["tf_y"])
    ax1.set_title(text["tf_title"], loc="left")
    ax1.legend(loc="upper right", borderaxespad=0.2)
    ax2.plot(tol_um, [row["spans"] for row in sweep], color=BLUE, marker="o", markersize=3.5, zorder=2)
    ax2.axhline(NUM_POINTS - 1, color=LIMIT, linewidth=0.9, linestyle=(0, (4, 3)), zorder=1)
    ax2.annotate(text["segments"], (tol_um[-1], NUM_POINTS - 1), xytext=(0, 4), textcoords="offset points",
                 ha="right", va="bottom", color=INK_2, fontsize=8.5)
    ax2.set_xscale("log")
    ax2.set_xticks(tol_um)
    ax2.set_xticklabels([f"{t:g}" for t in tol_um])
    ax2.minorticks_off()
    ax2.set_ylim(0.0, 2200.0)
    ax2.set_xlabel(text["tol_x"])
    ax2.set_ylabel(text["spans_y"])
    ax2.set_title(text["spans_title"], loc="left")
    for ax in (ax1, ax2):
        style_axes(ax)
    fig.tight_layout(w_pad=2.0)
    return fig


def main() -> None:
    png = "--png" in sys.argv
    use_style("copp-polyline-fitting")
    print(f"copp {copp.version()}")
    print(f"polyline length {LENGTH:.3f} mm, chord {np.diff(CHORD).min():.4f}..{np.diff(CHORD).max():.4f} mm, "
          f"rounding error up to {1000 * np.abs(POINTS - EXACT).max():.3f} um")
    print("valleys at arc length", np.round(VALLEYS, 2))
    paths, plans, sweep = solve_all()
    for key in ("interp", "exact", "fit"):
        t2, t3, _ = plans[key]
        print(f"{key:>7}: TOPP2-RA t_f = {t2:.3f} s, TOPP3-SOCP t_f = {t3:.3f} s, "
              f"distance to exact contour {1000 * exact_deviation(paths[key]):.2f} um")
    s_mid = np.linspace(0.0, 1.0, 20001)
    inner = (s_mid * LENGTH > 3.0) & (s_mid * LENGTH < LENGTH - 3.0)
    for key in ("exact", "interp", "fit"):
        d3 = third_derivative(paths[key], s_mid)[inner]
        print(f"{key:>7}: |q'''| median {np.median(d3):.2e}, max {d3.max():.2e} 1/mm^2")
    for row in sweep:
        err = 1000 * row["max_errors"]
        print(f"tol {1000 * row['tolerance']:5.1f} um: {row['spans']:4d} spans, report {err[0]:5.2f}/{err[1]:5.2f} um, "
              f"to exact {1000 * row['exact']:5.2f} um, TOPP2 {row['t2']:.3f} s, TOPP3 {row['t3']:.3f} s, "
              f"build {row['build_ms']:.1f} ms")
    for lang in LANGUAGES:
        for name, fig in (("contour", figure_contour(lang)),
                          ("derivative", figure_derivative(paths, plans, lang)),
                          ("tolerance", figure_tolerance(plans, sweep, lang))):
            print("  ->", save(fig, FOLDER, file_name(name, lang), png).name)


if __name__ == "__main__":
    main()
