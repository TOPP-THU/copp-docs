"""Generate the figures of the example page ``docs/examples/six-axis.zh.md``.

The script runs the same Python program as the page (six joint-space
waypoints, per-joint limits, TOPP2-RA then TOPP3-SOCP, and the what-if loop
that relaxes one joint at a time) and writes SVG figures to
``docs/assets/images/examples/six-axis/``, each in English (``name.svg``) and
Chinese (``name.zh.svg``). It also prints the numbers quoted on the page. The
third-order column of the what-if table is computed here only.

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/six_axis_figures.py [--png]
"""

from __future__ import annotations

import sys
import time

import numpy as np

import copp_py as copp

from figure_style import (
    AQUA,
    BLUE,
    INK,
    INK_2,
    LIMIT,
    ORANGE,
    REFERENCE,
    plt,
    save,
    style_axes,
    time_derivatives,
    use_style,
)

FOLDER = "examples/six-axis"
LANGUAGES = ("zh", "en")

# ---------------------------------------------------------------------------
# The example (kept identical to the Python tab of the page)
# ---------------------------------------------------------------------------
WAYPOINTS_DEG = np.array([
    [0.0, -20.0, 40.0, 0.0, 70.0, 0.0],
    [30.0, -10.0, 35.0, 20.0, 60.0, 45.0],
    [75.0, 10.0, 20.0, 40.0, 45.0, 120.0],
    [110.0, -5.0, 45.0, 10.0, 80.0, 150.0],
    [140.0, -25.0, 60.0, -30.0, 65.0, 90.0],
    [160.0, -15.0, 50.0, -45.0, 50.0, 60.0],
])
VEL_MAX = np.deg2rad([180.0, 160.0, 180.0, 360.0, 360.0, 400.0])
ACC_MAX = np.deg2rad([450.0, 400.0, 450.0, 900.0, 900.0, 1000.0])
JERK_MAX = np.deg2rad([4500.0, 4000.0, 4500.0, 9000.0, 9000.0, 10000.0])
DIM, NUM_S = 6, 1001
DT = 1.0e-3
RELAX = 1.2
ACTIVE = 0.98

PATH = copp.Path.from_waypoints_interpolating(np.deg2rad(WAYPOINTS_DEG))
S = np.linspace(0.0, 1.0, NUM_S)

TEXT = {
    "zh": {
        "angle_y": r"关节角 $(^\circ)$",
        "angle_title": "三阶轨迹的关节角，虚线是经过各路径点的时刻",
        "vel": "速度",
        "acc": "加速度",
        "jerk": "加加速度",
        "active_title": f"各关节起作用的约束（达到上限的 {ACTIVE:.0%} 以上）",
        "time": r"时间 $t\ (\mathrm{s})$",
        "topp2": "二阶 TOPP2-RA",
        "topp3": "三阶 TOPP3-SOCP",
        "saved_x": "用时缩短 (%)",
        "whatif_title": f"把一个关节的约束放宽 {RELAX - 1:.0%} 后用时缩短多少",
    },
    "en": {
        "angle_y": r"joint angle $(^\circ)$",
        "angle_title": "Joint angles of the third-order trajectory; dashed lines: waypoint times",
        "vel": "velocity",
        "acc": "acceleration",
        "jerk": "jerk",
        "active_title": f"Active constraints per joint (above {ACTIVE:.0%} of the limit)",
        "time": r"time $t\ (\mathrm{s})$",
        "topp2": "second-order TOPP2-RA",
        "topp3": "third-order TOPP3-SOCP",
        "saved_x": "time saved (%)",
        "whatif_title": f"Time saved by relaxing the limits of one joint by {RELAX - 1:.0%}",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"


def build_robot(vel, acc, jerk=None):
    robot = copp.Robot(DIM, capacity=NUM_S)
    robot.append_s(S)
    robot.set_q_from_path_3rd(PATH, 0, NUM_S)
    robot.add_velocity_limits(vel, -vel, start_idx_s=0, length=NUM_S)
    robot.add_acceleration_limits(acc, -acc, start_idx_s=0, length=NUM_S)
    if jerk is not None:
        robot.add_jerk_limits(jerk, -jerk, start_idx_s=0, length=NUM_S)
    return robot


def solve_topp2(robot):
    problem = copp.solver.topp2_ra.Problem(
        robot.constraints, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0)
    )
    return copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())


def solve_topp3(robot, a_ra, num_iterations=2):
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    profile = None
    for _ in range(num_iterations):
        kwargs = {} if profile is None else {"b_linearization": profile.b}
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints,
            a_ra if profile is None else profile.a,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            **kwargs,
        )
        profile = copp.solver.topp3_socp.solve(problem, options)
    return profile


def solve_all():
    robot = build_robot(VEL_MAX, ACC_MAX)
    t0 = time.perf_counter()
    a_ra = solve_topp2(robot)
    topp2_ms = 1e3 * (time.perf_counter() - t0)
    t_final2, t_s2 = copp.interpolation.s_to_t_topp2(S, a_ra, 0.0)
    robot.add_jerk_limits(JERK_MAX, -JERK_MAX, start_idx_s=0, length=NUM_S)
    t0 = time.perf_counter()
    profile = solve_topp3(robot, a_ra)
    topp3_s = time.perf_counter() - t0
    t_final3, t_s3 = copp.interpolation.s_to_t_topp3(S, profile, 0.0)
    s_t3 = copp.interpolation.t_to_s_topp3_uniform(S, profile, t_s3, DT, t0=0.0, include_final=True)

    whatif = []
    for j in range(DIM):
        vel, acc, jerk = VEL_MAX.copy(), ACC_MAX.copy(), JERK_MAX.copy()
        vel[j] *= RELAX
        acc[j] *= RELAX
        jerk[j] *= RELAX
        t0 = time.perf_counter()
        a_j = solve_topp2(build_robot(vel, acc))
        ms = 1e3 * (time.perf_counter() - t0)
        t2, _ = copp.interpolation.s_to_t_topp2(S, a_j, 0.0)
        p3 = solve_topp3(build_robot(vel, acc, jerk), a_j)
        t3, _ = copp.interpolation.s_to_t_topp3(S, p3, 0.0)
        whatif.append((t2, t3, ms))

    return {
        "a_ra": a_ra,
        "topp2_ms": topp2_ms,
        "topp3_s": topp3_s,
        "t_final2": t_final2,
        "t_final3": t_final3,
        "t_s3": t_s3,
        "s_t3": s_t3,
        "profile": profile,
        "whatif": whatif,
    }


def activity(s_t):
    """Per joint and per sample: is the velocity / acceleration / jerk limit active?"""
    q_t = PATH.evaluate_q(s_t).q
    (iv, v), (ia, acc), (ij, jerk) = time_derivatives(q_t, DT)
    return {
        "vel": (iv * DT, np.abs(v) / VEL_MAX),
        "acc": (ia * DT, np.abs(acc) / ACC_MAX),
        "jerk": (ij * DT, np.abs(jerk) / JERK_MAX),
    }


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def waypoint_lines(ax, t_wp, labels=True):
    for k, t in enumerate(t_wp):
        ax.axvline(t, color=LIMIT, linewidth=0.8, linestyle=(0, (3, 3)), zorder=1)
        if labels:
            ax.annotate(f"$P_{k}$", (t, 1.0), xycoords=("data", "axes fraction"), xytext=(0, 3),
                        textcoords="offset points", ha="center", va="bottom", color=INK_2, fontsize=8.5)


def figure_bottleneck(data, lang):
    text = TEXT[lang]
    act = activity(data["s_t3"])
    t_wp = data["t_s3"][np.arange(6) * (NUM_S - 1) // 5]
    q_t = np.rad2deg(PATH.evaluate_q(data["s_t3"]).q)
    t = np.arange(len(q_t)) * DT

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 5.6), sharex=True,
                                   gridspec_kw={"height_ratios": [1.3, 1.0]})
    shades = [INK, BLUE, ORANGE, AQUA, REFERENCE, "#7d5bd6"]
    # end labels, spread apart where two joints finish at nearly the same angle
    order = np.argsort(q_t[-1])
    label_y = q_t[-1].copy()
    for a, b in zip(order[:-1], order[1:]):
        label_y[b] = max(label_y[b], label_y[a] + 14.0)
    for j in range(DIM):
        ax1.plot(t, q_t[:, j], color=shades[j], linewidth=1.3, zorder=2)
        ax1.annotate(f"J{j + 1}", (t[-1], label_y[j]), xytext=(5, 0), textcoords="offset points",
                     color=shades[j], fontsize=8.5, va="center")
    waypoint_lines(ax1, t_wp)
    ax1.set_ylabel(text["angle_y"])
    ax1.set_title(text["angle_title"], loc="left", pad=18)

    height = 0.26
    for j in range(DIM):
        y = DIM - 1 - j
        for k, (key, color) in enumerate((("vel", BLUE), ("acc", ORANGE), ("jerk", AQUA))):
            tt, ratio = act[key]
            yy = y + (1 - k) * height
            ax2.fill_between(tt, yy - height / 2, yy + height / 2, where=ratio[:, j] >= ACTIVE,
                             color=color, linewidth=0, step="mid", zorder=2)
    waypoint_lines(ax2, t_wp, labels=False)
    ax2.set_yticks(range(DIM), [f"J{j}" for j in range(DIM, 0, -1)])
    ax2.set_ylim(-0.6, DIM - 0.4)
    ax2.grid(axis="y", visible=False)
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in (BLUE, ORANGE, AQUA)]
    ax2.legend(handles, [text["vel"], text["acc"], text["jerk"]], loc="lower right", bbox_to_anchor=(1.0, 1.0),
               ncol=3, borderaxespad=0.2)
    ax2.set_title(text["active_title"], loc="left")
    ax2.set_xlabel(text["time"])
    ax2.set_xlim(0.0, t[-1] * 1.04)
    for ax in (ax1, ax2):
        style_axes(ax)
    fig.tight_layout(h_pad=1.0)
    return fig


def figure_whatif(data, lang):
    text = TEXT[lang]
    t2_0, t3_0 = data["t_final2"], data["t_final3"]
    d2 = np.array([100.0 * (1.0 - w[0] / t2_0) for w in data["whatif"]])
    d3 = np.array([100.0 * (1.0 - w[1] / t3_0) for w in data["whatif"]])
    y = np.arange(DIM)[::-1]
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    h = 0.36
    ax.barh(y + h / 2, d2, height=h, color=REFERENCE, label=text["topp2"], zorder=2)
    ax.barh(y - h / 2, d3, height=h, color=BLUE, label=text["topp3"], zorder=2)
    d2, d3 = np.where(np.abs(d2) < 0.05, 0.0, d2), np.where(np.abs(d3) < 0.05, 0.0, d3)
    for yy, v in zip(y + h / 2, d2):
        ax.annotate(f"{v:.1f}%", (v, yy), xytext=(4, 0), textcoords="offset points", va="center",
                    color=INK_2, fontsize=8)
    for yy, v in zip(y - h / 2, d3):
        ax.annotate(f"{v:.1f}%", (v, yy), xytext=(4, 0), textcoords="offset points", va="center",
                    color=INK, fontsize=8)
    ax.set_yticks(y, [f"J{j + 1}" for j in range(DIM)])
    ax.set_xlim(0, max(d2.max(), d3.max()) * 1.25)
    ax.set_xlabel(text["saved_x"])
    ax.grid(axis="y", visible=False)
    ax.legend(loc="lower right")
    ax.set_title(text["whatif_title"], loc="left")
    style_axes(ax)
    fig.tight_layout()
    return fig


def main() -> None:
    png = "--png" in sys.argv
    use_style("copp-six-axis")
    data = solve_all()
    print(f"copp {copp.version()}")
    print(f"TOPP2-RA: t_f = {data['t_final2']:.6f} s ({data['topp2_ms']:.2f} ms)")
    print(f"TOPP3-SOCP: t_f = {data['t_final3']:.6f} s ({data['topp3_s']:.3f} s for two solves)")
    t_wp = data["t_s3"][np.arange(6) * (NUM_S - 1) // 5]
    print("waypoint times:", np.round(t_wp, 3), "segments:", np.round(np.diff(t_wp), 3))
    for j, (t2, t3, ms) in enumerate(data["whatif"], start=1):
        print(f"relax J{j}: TOPP2 {t2:.4f} s ({100 * (t2 / data['t_final2'] - 1):+.2f}%, {ms:.2f} ms), "
              f"TOPP3 {t3:.4f} s ({100 * (t3 / data['t_final3'] - 1):+.2f}%)")
    act = activity(data["s_t3"])
    for key in ("vel", "acc", "jerk"):
        frac = np.mean(act[key][1] >= ACTIVE, axis=0)
        print(f"{key}: fraction of samples active per joint", np.round(frac, 3))
    for lang in LANGUAGES:
        for name, fig in (("bottleneck", figure_bottleneck(data, lang)), ("whatif", figure_whatif(data, lang))):
            out = save(fig, FOLDER, file_name(name, lang), png)
            print(f"wrote {out.name}")


if __name__ == "__main__":
    main()
