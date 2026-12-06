"""Generate the figures of the quickstart page, in English and in Chinese.

The script runs the same Python example as ``docs/get-started/quickstart.md``
and ``quickstart.zh.md`` (two-axis waypoints, TOPP2-RA, then TOPP3-SOCP) and
writes SVG figures to ``docs/assets/images/quickstart/``: ``<name>.svg`` with
English labels and ``<name>.zh.svg`` with Chinese labels. Both pages refer to
``<name>.svg``; the i18n plugin serves the ``.zh.svg`` file on the Chinese
site. The script also prints the numbers quoted on the page, so the text and
the figures come from one run.

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/quickstart_figures.py
"""

from __future__ import annotations

import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402

import copp_py as copp  # noqa: E402

OUT_DIR = Path(__file__).resolve().parents[2] / "docs" / "assets" / "images" / "quickstart"

# Reference palette (validated: blue, orange, aqua; light surface).
SURFACE = "#ffffff"
INK = "#191919"
INK_2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
LIMIT = "#9c9c9c"
BLUE = "#257de0"
ORANGE = "#f47230"
REFERENCE = "#9c9c9c"

LW = 1.5  # 2 px at 96 dpi

# Figure text per language. File suffix: "" for English (the site's default
# language), ".zh" for Chinese.
TEXT = {
    "en": {
        "suffix": "",
        "waypoints": "① Discrete waypoints",
        "smooth": r"② Smoothed into a $\mathcal{C}^3$ path $\boldsymbol{q}(s)$",
        "axis1": r"Axis 1 $q_1\ (\mathrm{m})$",
        "axis2": r"Axis 2 $q_2\ (\mathrm{m})$",
        "limit_curve": "Upper bound from velocity and acceleration limits",
        "optimal": r"Time-optimal solution $\dot{s}(s)$",
        "path_param": "Path parameter $s$",
        "constrain": r"③ Apply the limits, find the time-optimal $\dot{s}(s)$",
        "time": r"Time $t\ (\mathrm{s})$",
        "position": r"Position $q_j\ (\mathrm{m})$",
        "output": r"④ Get $\boldsymbol{q}(t)$, output $\boldsymbol{q}(t_i)$ every period",
        "sample_times": "Sample times ",
        "sample_period": "Interpolation period ",
        "velocity": "Velocity",
        "acceleration": "Acceleration",
        "limit": "Limit",
        "axis1_legend": "Axis 1",
        "axis2_legend": "Axis 2",
        "topp2_title": "TOPP2-RA: velocity and acceleration of both axes stay within the limits",
        "second_order": "TOPP2-RA",
        "third_order": "TOPP3-SOCP",
        "acc1": r"Acceleration $\ddot{q}_1\ (\mathrm{m/s^2})$",
        "acc_title": "Axis 1 acceleration: jumps in 2nd order, continuous in 3rd",
        "jerk1": r"Jerk $\dddot{q}_1\ (\mathrm{m/s^3})$",
        "jerk_title": "The jerk of the third-order trajectory also stays within the limits",
        "baseline": "Second order, TOPP2-RA (no jerk limits): {t_final:.3f} s",
        "linearizations": "Number of linearizations",
        "terminal_time": r"Terminal time $t_\mathrm{f}\ (\mathrm{s})$",
        "iter_title": "TOPP3-SOCP: more linearizations, shorter terminal time",
    },
    "zh": {
        "suffix": ".zh",
        "waypoints": "① 离散路径点",
        "smooth": r"② 光顺为 $\mathcal{C}^3$ 路径 $\boldsymbol{q}(s)$",
        "axis1": r"第 1 轴 $q_1\ (\mathrm{m})$",
        "axis2": r"第 2 轴 $q_2\ (\mathrm{m})$",
        "limit_curve": "速度、加速度约束给出的上限",
        "optimal": r"时间最优解 $\dot{s}(s)$",
        "path_param": "路径参数 $s$",
        "constrain": r"③ 施加约束，求时间最优的 $\dot{s}(s)$",
        "time": r"时间 $t\ (\mathrm{s})$",
        "position": r"位置 $q_j\ (\mathrm{m})$",
        "output": r"④ 得到 $\boldsymbol{q}(t)$，按插补周期输出 $\boldsymbol{q}(t_i)$",
        "sample_times": "插补时刻 ",
        "sample_period": "插补周期 ",
        "velocity": "速度",
        "acceleration": "加速度",
        "limit": "约束",
        "axis1_legend": "第 1 轴",
        "axis2_legend": "第 2 轴",
        "topp2_title": "TOPP2-RA：各轴速度、加速度都在约束之内",
        "second_order": "二阶 TOPP2-RA",
        "third_order": "三阶 TOPP3-SOCP",
        "acc1": r"加速度 $\ddot{q}_1\ (\mathrm{m/s^2})$",
        "acc_title": "第 1 轴加速度：二阶会跳变，三阶连续",
        "jerk1": r"加加速度 $\dddot{q}_1\ (\mathrm{m/s^3})$",
        "jerk_title": "三阶轨迹的加加速度也在约束之内",
        "baseline": "二阶 TOPP2-RA（不含加加速度约束）：{t_final:.3f} s",
        "linearizations": "线性化次数",
        "terminal_time": r"终端时间 $t_\mathrm{f}\ (\mathrm{s})$",
        "iter_title": "TOPP3-SOCP：线性化次数越多，终端时间越短",
    },
}


def _sans_fonts() -> list[str]:
    """CJK-capable sans fonts available on this machine, then a Latin fallback."""
    available = {font.name for font in font_manager.fontManager.ttflist}
    wanted = ["Microsoft YaHei", "PingFang SC", "Noto Sans CJK SC", "Source Han Sans SC"]
    return [name for name in wanted if name in available] + ["DejaVu Sans"]


plt.rcParams.update(
    {
        "font.family": _sans_fonts(),
        "mathtext.fontset": "cm",  # Computer Modern: formulas look like LaTeX
        "axes.unicode_minus": False,
        "svg.fonttype": "path",
        "svg.hashsalt": "copp-quickstart",
        "figure.facecolor": SURFACE,
        "axes.facecolor": SURFACE,
        "axes.edgecolor": AXIS,
        "axes.labelcolor": INK_2,
        "axes.titlecolor": INK,
        "axes.titlesize": 11,
        "axes.titleweight": "bold",
        "axes.labelsize": 9.5,
        "axes.grid": True,
        "grid.color": GRID,
        "grid.linewidth": 0.75,
        "grid.linestyle": "-",
        "xtick.color": INK_2,
        "ytick.color": INK_2,
        "xtick.labelsize": 8.5,
        "ytick.labelsize": 8.5,
        "legend.fontsize": 8.5,
        "legend.frameon": False,
        "lines.linewidth": LW,
        "lines.solid_capstyle": "round",
        "lines.solid_joinstyle": "round",
    }
)

# ---------------------------------------------------------------------------
# The quickstart example (kept identical to the Python tab of the page)
# ---------------------------------------------------------------------------
WAYPOINTS = np.array(
    [
        [0.0, 0.0],
        [0.2, 0.3],
        [0.5, 0.35],
        [0.7, 0.1],
        [1.0, 0.2],
    ]
)
DIM, NUM_S = 2, 1001
VEL_MAX = np.array([1.0, 1.0])
ACC_MAX = np.array([2.0, 2.0])
JERK_MAX = np.array([10.0, 10.0])
DT = 1.0e-3


def solve_all(max_iterations: int = 6):
    path = copp.Path.from_waypoints_interpolating(WAYPOINTS)
    s = np.linspace(0.0, 1.0, NUM_S)
    robot = copp.Robot(DIM, capacity=NUM_S)
    robot.append_s(s)
    robot.set_q_from_path_3rd(path, 0, NUM_S)
    robot.add_velocity_limits(VEL_MAX, -VEL_MAX, start_idx_s=0, length=NUM_S)
    robot.add_acceleration_limits(ACC_MAX, -ACC_MAX, start_idx_s=0, length=NUM_S)

    t0 = time.perf_counter()
    problem = copp.solver.topp2_ra.Problem(
        robot.constraints, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0)
    )
    a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
    topp2_ms = 1e3 * (time.perf_counter() - t0)
    t_final2, t_s2 = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
    s_t2 = copp.interpolation.t_to_s_topp2_uniform(s, a_ra, t_s2, DT, t0=0.0, include_final=True)
    exceed2 = robot.constraints.exceed_topp2(a_ra)

    robot.add_jerk_limits(JERK_MAX, -JERK_MAX, start_idx_s=0, length=NUM_S)
    robot.constraints.amax_substitute(a_ra, 0)
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)

    iterations = []
    profile = None
    for k in range(max_iterations):
        kwargs = {}
        if profile is not None:
            kwargs["b_linearization"] = profile.b
        a_lin = a_ra if profile is None else profile.a
        t0 = time.perf_counter()
        problem3 = copp.solver.topp3_socp.Problem(
            robot.constraints,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            **kwargs,
        )
        profile = copp.solver.topp3_socp.solve(problem3, options)
        elapsed = time.perf_counter() - t0
        t_final3, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        iterations.append(
            {
                "k": k + 1,
                "t_final": t_final3,
                "seconds": elapsed,
                "exceed": robot.constraints.exceed_topp3(profile),
                "profile": profile,
            }
        )

    return {
        "path": path,
        "s": s,
        "a_ra": a_ra,
        "topp2_ms": topp2_ms,
        "t_final2": t_final2,
        "s_t2": s_t2,
        "exceed2": exceed2,
        "iterations": iterations,
    }


def sample_topp3(s, profile):
    t_final, t_s = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
    s_t = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s, DT, t0=0.0, include_final=True)
    return t_final, s_t


def time_derivatives(q_t: np.ndarray):
    """Finite-difference velocity, acceleration and jerk of 1 ms samples.

    ``q_t`` has shape ``(samples, dim)``. Central differences; the returned
    arrays are aligned with the time stamps returned alongside them.
    """
    v = (q_t[2:] - q_t[:-2]) / (2.0 * DT)
    acc = (q_t[2:] - 2.0 * q_t[1:-1] + q_t[:-2]) / DT**2
    jerk = (q_t[4:] - 2.0 * q_t[3:-1] + 2.0 * q_t[1:-3] - q_t[:-4]) / (2.0 * DT**3)
    t = np.arange(len(q_t)) * DT
    return (t[1:-1], v), (t[1:-1], acc), (t[2:-2], jerk)


def speed_limit_squared(dq: np.ndarray, ddq: np.ndarray) -> np.ndarray:
    """Largest ``a = sdot^2`` allowed by the velocity and acceleration limits.

    Velocity: ``|q'_j| sqrt(a) <= v_j``. Acceleration: some ``b`` must satisfy
    ``|q''_j a + q'_j b| <= acc_j`` for every axis; the largest such ``a`` is
    found by bisection, station by station (vectorised).
    """
    with np.errstate(divide="ignore"):
        a_vel = np.min((VEL_MAX[None, :] / np.abs(dq)) ** 2, axis=1)

    def feasible(a):
        lo = np.full(a.shape, -np.inf)
        hi = np.full(a.shape, np.inf)
        for j in range(dq.shape[1]):
            d1, d2 = dq[:, j], ddq[:, j]
            with np.errstate(divide="ignore", invalid="ignore"):
                b1 = (-ACC_MAX[j] - d2 * a) / d1
                b2 = (ACC_MAX[j] - d2 * a) / d1
            moving = np.abs(d1) > 1e-12
            lo = np.where(moving, np.maximum(lo, np.minimum(b1, b2)), lo)
            hi = np.where(moving, np.minimum(hi, np.maximum(b1, b2)), hi)
            still = ~moving
            ok_still = np.abs(d2 * a) <= ACC_MAX[j]
            hi = np.where(still & ~ok_still, -np.inf, hi)
        return lo <= hi

    lo = np.zeros(len(dq))
    hi = np.full(len(dq), 1.0e3)
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        ok = feasible(mid)
        lo = np.where(ok, mid, lo)
        hi = np.where(ok, hi, mid)
    return np.minimum(a_vel, lo)


def style_axes(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.tick_params(length=0)
    ax.set_axisbelow(True)


def end_label(ax, x, y, text, dx=6, dy=0, va="center"):
    ax.annotate(
        text,
        (x, y),
        xytext=(dx, dy),
        textcoords="offset points",
        color=INK,
        fontsize=8.5,
        va=va,
    )


def limit_lines(ax, value, label):
    for sign in (1.0, -1.0):
        ax.axhline(sign * value, color=LIMIT, linewidth=1.0, zorder=1)
    ax.annotate(
        label,
        (1.0, value),
        xycoords=("axes fraction", "data"),
        xytext=(0, 3),
        textcoords="offset points",
        ha="right",
        va="bottom",
        color=INK_2,
        fontsize=8,
    )


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def figure_pipeline(data, tx):
    path, s, a_ra, s_t2 = data["path"], data["s"], data["a_ra"], data["s_t2"]
    dense = path.evaluate_up_to_2nd(s)
    q, dq = dense.q, dense.dq
    q_t = path.evaluate_q(s_t2).q
    t = np.arange(len(s_t2)) * DT

    fig, axes = plt.subplots(2, 2, figsize=(9.2, 6.4))
    (ax1, ax2), (ax3, ax4) = axes

    # (1) discrete waypoints
    ax1.scatter(WAYPOINTS[:, 0], WAYPOINTS[:, 1], s=42, color=INK, edgecolor=SURFACE, linewidth=1.5, zorder=3)
    for i, (x, y) in enumerate(WAYPOINTS):
        ax1.annotate(f"$P_{i}$", (x, y), xytext=(6, 6), textcoords="offset points", color=INK, fontsize=9)
    ax1.set_title(tx["waypoints"], loc="left")

    # (2) smooth C3 path q(s)
    ax2.plot(q[:, 0], q[:, 1], color=BLUE, zorder=2)
    ax2.scatter(WAYPOINTS[:, 0], WAYPOINTS[:, 1], s=42, color=INK, edgecolor=SURFACE, linewidth=1.5, zorder=3)
    for sv in (0.25, 0.5, 0.75):
        k = int(round(sv * (NUM_S - 1)))
        ax2.annotate(
            f"$s={sv:g}$",
            (q[k, 0], q[k, 1]),
            xytext=(8, -12),
            textcoords="offset points",
            color=INK_2,
            fontsize=8,
        )
    ax2.set_title(tx["smooth"], loc="left")

    for ax in (ax1, ax2):
        ax.set_xlabel(tx["axis1"])
        ax.set_ylabel(tx["axis2"])
        ax.set_xlim(-0.08, 1.12)
        ax.set_ylim(-0.12, 0.48)

    # (3) constraints -> optimal sdot(s)
    sdot_limit = np.sqrt(speed_limit_squared(dq, dense.ddq))
    sdot = np.sqrt(np.maximum(a_ra, 0.0))
    ymax = 1.0
    ax3.plot(s, sdot_limit, color=REFERENCE, linewidth=1.0, zorder=1)
    ax3.plot(s, sdot, color=BLUE, zorder=2)
    ax3.set_ylim(0.0, ymax)
    ax3.set_xlim(0.0, 1.0)
    ax3.annotate(tx["limit_curve"], (0.12, 0.86), color=INK_2, fontsize=8.5)
    ax3.annotate(tx["optimal"], (0.30, 0.22), color=INK, fontsize=8.5)
    ax3.set_xlabel(tx["path_param"])
    ax3.set_ylabel(r"$\dot{s}\ (\mathrm{s}^{-1})$")
    ax3.set_title(tx["constrain"], loc="left")

    # (4) q(t) and samples q(t_i)
    ax4.plot(t, q_t[:, 0], color=BLUE, label="$q_1(t)$")
    ax4.plot(t, q_t[:, 1], color=ORANGE, label="$q_2(t)$")
    end_label(ax4, t[-1], q_t[-1, 0], "$q_1$")
    end_label(ax4, t[-1], q_t[-1, 1], "$q_2$")
    ax4.set_xlim(0.0, t[-1] * 1.08)
    ax4.set_xlabel(tx["time"])
    ax4.set_ylabel(tx["position"])
    ax4.legend(loc="center right")
    ax4.set_title(tx["output"], loc="left")

    # The samples q(t_i) are 1 ms apart, too dense to draw: state the time grid.
    ax4.annotate(
        tx["sample_times"] + r"$t_i=iT_\mathrm{s},\ i=0,1,\dots,M$" + "\n"
        + tx["sample_period"] + r"$T_\mathrm{s}=1\ \mathrm{ms}$",
        (0.04, 0.95),
        xycoords="axes fraction",
        va="top",
        color=INK,
        fontsize=9.5,
        linespacing=1.7,
    )

    for ax in axes.flat:
        style_axes(ax)
    fig.tight_layout(h_pad=2.2, w_pad=2.0)
    return fig


def figure_topp2_result(data, tx):
    path, s_t2 = data["path"], data["s_t2"]
    q_t = path.evaluate_q(s_t2).q
    (tv, v), (ta, acc), _ = time_derivatives(q_t)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 4.9), sharex=True)
    for ax, (tt, y), lim, name, unit in (
        (ax1, (tv, v), VEL_MAX[0], tx["velocity"], r"$\dot{q}_j\ (\mathrm{m/s})$"),
        (ax2, (ta, acc), ACC_MAX[0], tx["acceleration"], r"$\ddot{q}_j\ (\mathrm{m/s^2})$"),
    ):
        limit_lines(ax, lim, tx["limit"] + rf" $\pm {lim:g}$")
        ax.plot(tt, y[:, 0], color=BLUE, label=tx["axis1_legend"], zorder=2)
        ax.plot(tt, y[:, 1], color=ORANGE, label=tx["axis2_legend"], zorder=2)
        ax.set_ylim(-1.3 * lim, 1.3 * lim)
        ax.set_ylabel(f"{name} {unit}")
        style_axes(ax)
    ax1.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, borderaxespad=0.2)
    ax1.set_title(tx["topp2_title"], loc="left")
    ax2.set_xlabel(tx["time"])
    ax2.set_xlim(0.0, tv[-1])
    fig.tight_layout(h_pad=1.2)
    return fig


def figure_topp3_compare(data, profile, tx):
    path, s, s_t2 = data["path"], data["s"], data["s_t2"]
    _, s_t3 = sample_topp3(s, profile)
    q2 = path.evaluate_q(s_t2).q
    q3 = path.evaluate_q(s_t3).q
    _, (ta2, acc2), _ = time_derivatives(q2)
    _, (ta3, acc3), (tj3, jerk3) = time_derivatives(q3)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 4.9), sharex=True)
    limit_lines(ax1, ACC_MAX[0], tx["limit"] + rf" $\pm {ACC_MAX[0]:g}$")
    ax1.plot(ta2, acc2[:, 0], color=REFERENCE, label=tx["second_order"], zorder=2)
    ax1.plot(ta3, acc3[:, 0], color=BLUE, label=tx["third_order"], zorder=3)
    ax1.set_ylim(-1.3 * ACC_MAX[0], 1.3 * ACC_MAX[0])
    ax1.set_ylabel(tx["acc1"])
    ax1.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, borderaxespad=0.2)
    ax1.set_title(tx["acc_title"], loc="left")

    limit_lines(ax2, JERK_MAX[0], tx["limit"] + rf" $\pm {JERK_MAX[0]:g}$")
    ax2.plot(tj3, jerk3[:, 0], color=BLUE, zorder=2)
    ax2.set_ylim(-1.3 * JERK_MAX[0], 1.3 * JERK_MAX[0])
    ax2.set_ylabel(tx["jerk1"])
    ax2.set_title(tx["jerk_title"], loc="left")
    ax2.set_xlabel(tx["time"])
    ax2.set_xlim(0.0, max(ta2[-1], ta3[-1]))
    for ax in (ax1, ax2):
        style_axes(ax)
    fig.tight_layout(h_pad=1.2)
    return fig


def figure_iterations(data, tx):
    its = data["iterations"]
    k = np.array([it["k"] for it in its])
    tf = np.array([it["t_final"] for it in its])

    fig, ax = plt.subplots(figsize=(6.4, 3.2))
    ax.axhline(data["t_final2"], color=REFERENCE, linewidth=1.0, zorder=1)
    ax.annotate(
        tx["baseline"].format(t_final=data["t_final2"]),
        (1.0, data["t_final2"]),
        xycoords=("axes fraction", "data"),
        xytext=(0, 4),
        textcoords="offset points",
        ha="right",
        va="bottom",
        color=INK_2,
        fontsize=8,
    )
    ax.plot(k, tf, color=BLUE, zorder=2)
    ax.scatter(k, tf, s=36, color=BLUE, edgecolor=SURFACE, linewidth=1.5, zorder=3)
    for kk, tt in ((k[0], tf[0]), (k[1], tf[1]), (k[-1], tf[-1])):
        ax.annotate(f"{tt:.3f} s", (kk, tt), xytext=(6, 6), textcoords="offset points", color=INK, fontsize=8.5)
    ax.set_xticks(k)
    ax.set_xlabel(tx["linearizations"])
    ax.set_ylabel(tx["terminal_time"])
    lo = data["t_final2"] - 0.1
    hi = tf[0] + 0.12
    ax.set_ylim(lo, hi)
    ax.set_xlim(0.6, k[-1] + 0.6)
    ax.set_title(tx["iter_title"], loc="left")
    style_axes(ax)
    fig.tight_layout()
    return fig


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    data = solve_all()

    print(f"copp {copp.version()}")
    print(f"TOPP2-RA: t_f = {data['t_final2']:.6f} s, solve {data['topp2_ms']:.2f} ms, "
          f"{len(data['s_t2'])} samples, exceed = {data['exceed2']}")
    for it in data["iterations"]:
        print(f"TOPP3-SOCP iteration {it['k']}: t_f = {it['t_final']:.6f} s, "
              f"solve {it['seconds'] * 1e3:.0f} ms, exceed = {it['exceed']}")
    profile2 = data["iterations"][1]["profile"]
    t_final3, s_t3 = sample_topp3(data["s"], profile2)
    print(f"Two iterations: t_f = {t_final3:.6f} s, {len(s_t3)} samples")

    for tx in TEXT.values():
        figures = {
            "pipeline": figure_pipeline(data, tx),
            "topp2-result": figure_topp2_result(data, tx),
            "topp3-compare": figure_topp3_compare(data, profile2, tx),
            "topp3-iterations": figure_iterations(data, tx),
        }
        for name, fig in figures.items():
            out = OUT_DIR / f"{name}{tx['suffix']}.svg"
            fig.savefig(out, format="svg", metadata={"Date": None})
            plt.close(fig)
            print(f"wrote {out.relative_to(OUT_DIR.parents[3])} ({out.stat().st_size // 1024} KiB)")


if __name__ == "__main__":
    main()
