"""Generate the figures of the example page ``docs/examples/second-vs-third.zh.md``.

The script builds the same 7-joint path and limits as the page, solves TOPP2-RA,
then sweeps the jerk limit and solves TOPP3-SOCP with up to ``NUM_CONVERGED``
linearizations, and writes SVG figures to
``docs/assets/images/examples/second-vs-third/``, each in English (``name.svg``)
and Chinese (``name.zh.svg``). It also prints the numbers quoted on the page
(the per-iteration table, the converged terminal times, the 1 ms
finite-difference jerk of the second-order trajectory, a COPP3-SOCP check with
the time objective, and the jerk sign changes with and without the
total-variation term of step 5).

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/second_vs_third_figures.py [--png]
"""

from __future__ import annotations

import sys
import time

import numpy as np

import copp_py as copp

from figure_style import (
    BLUE,
    INK,
    INK_2,
    LIMIT,
    ORANGE,
    AQUA,
    REFERENCE,
    plt,
    save,
    style_axes,
    time_derivatives,
    use_style,
)

FOLDER = "examples/second-vs-third"
LANGUAGES = ("zh", "en")

# ---------------------------------------------------------------------------
# The example (kept identical to the Python tab of the page)
# ---------------------------------------------------------------------------
DIM, NUM_WAYPOINTS, NUM_S = 7, 10, 1001
_k = np.arange(NUM_WAYPOINTS)[:, None]
_j = np.arange(DIM)[None, :]
WAYPOINTS = 0.5 * np.sin(1.9 * _k + 2.7 * _j + 0.37 * _k * _j)
VEL_MAX, ACC_MAX = 2.0, 10.0
PAGE_JERKS = (1000.0, 100.0, 10.0)  # the values of step 4
PROFILE_JERKS = (100.0, 10.0)  # drawn in the acceleration figure
TV_JERK, TV_WEIGHT = 100.0, 0.001  # step 5: COPP3-SOCP with time + total variation
SWEEP_JERKS = np.array([3.0, 5.0, 10.0, 20.0, 30.0, 50.0, 100.0, 200.0, 300.0, 500.0, 1000.0])
NOISE = 1.0e-3  # % ; gaps below this are at the solver tolerance and are not drawn
WINDOW = 2.5  # s ; time window of the acceleration figure
NUM_ITERATIONS = 3  # as on the page
NUM_CONVERGED = 8  # changes stay below 1e-5 s after this many linearizations
DT = 1.0e-3

PATH = copp.Path.from_waypoints_interpolating(WAYPOINTS)
S = np.linspace(0.0, 1.0, NUM_S)

# Templates with {fields} are filled in with str.format where the figure is drawn.
TEXT = {
    "zh": {
        "jerk_x": r"加加速度上限 $J\ (\mathrm{rad/s^3})$",
        "extra_y": "三阶比二阶多用的时间 (%)",
        "cost_title": "用时代价（线性化 3 次）",
        "ramp_x": r"加速度从 0 升到上限 $A$ 所需的时间 $A/J$",
        "linearized": ("线性化 1 次", "线性化 2 次", "线性化 3 次"),
        "gap_y": "比收敛值多用的时间",
        "gap_title": "线性化次数的影响",
        "topp2": "二阶 TOPP2-RA",
        "third": r"三阶 $J={jerk:.0f}$",
        "acc_y": r"加速度 $(\mathrm{rad/s^2})$",
        "acc_title": "关节 {joint} 的加速度（前 {window:g} s）",
        "jerk_y": r"加加速度 $(\mathrm{rad/s^3})$",
        "jerk_title": "关节 {joint} 的加加速度（二阶轨迹的加加速度是一串尖峰，未画出）",
        "time": r"时间 $t\ (\mathrm{s})$",
        "time_only": "TOPP3-SOCP：只优化用时",
        "time_tv": f"COPP3-SOCP：用时 + {TV_WEIGHT:g} × TotalVariationTorque",
        "row_title": r"{title}，$t_\mathrm{{f}}={t_f:.3f}$ s",
    },
    "en": {
        "jerk_x": r"jerk limit $J\ (\mathrm{rad/s^3})$",
        "extra_y": "extra time vs. second order (%)",
        "cost_title": "Time cost (3 linearizations)",
        "ramp_x": r"time for the acceleration to rise from 0 to its limit $A$: $A/J$",
        "linearized": ("1 linearization", "2 linearizations", "3 linearizations"),
        "gap_y": "extra time vs. converged value",
        "gap_title": "Effect of the number of linearizations",
        "topp2": "second-order TOPP2-RA",
        "third": r"third-order $J={jerk:.0f}$",
        "acc_y": r"acceleration $(\mathrm{rad/s^2})$",
        "acc_title": "Joint {joint} acceleration (first {window:g} s)",
        "jerk_y": r"jerk $(\mathrm{rad/s^3})$",
        "jerk_title": "Joint {joint} jerk (the second-order jerk is a train of spikes, not drawn)",
        "time": r"time $t\ (\mathrm{s})$",
        "time_only": "TOPP3-SOCP: time only",
        "time_tv": f"COPP3-SOCP: time + {TV_WEIGHT:g} × TotalVariationTorque",
        "row_title": r"{title}, $t_\mathrm{{f}}={t_f:.3f}$ s",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"


def build_robot(jerk=None):
    robot = copp.Robot(DIM, capacity=NUM_S)
    robot.append_s(S)
    robot.set_q_from_path_3rd(PATH, 0, NUM_S)
    vel, acc = np.full(DIM, VEL_MAX), np.full(DIM, ACC_MAX)
    robot.add_velocity_limits(vel, -vel, start_idx_s=0, length=NUM_S)
    robot.add_acceleration_limits(acc, -acc, start_idx_s=0, length=NUM_S)
    if jerk is not None:
        jerk_max = np.full(DIM, jerk)
        robot.add_jerk_limits(jerk_max, -jerk_max, start_idx_s=0, length=NUM_S)
    return robot


def solve_topp3(robot, a_ra, num_iterations, solver=copp.solver.topp3_socp):
    """Return the profile after each linearization."""
    options = solver.Options(allow_almost_solved=True)
    a_lin, b_lin, profiles = a_ra, None, []
    for _ in range(num_iterations):
        problem = solver.Problem(robot.constraints, a_lin, idx_s_start=0, a_boundary=(0.0, 0.0),
                                 b_boundary=(0.0, 0.0), b_linearization=b_lin)
        profile = solver.solve(problem, options)
        profiles.append(profile)
        a_lin, b_lin = profile.a, profile.b
    return profiles


def t_final3(profile):
    return copp.interpolation.s_to_t_topp3(S, profile, 0.0)[0]


def sample_topp3(profile):
    _, t_s = copp.interpolation.s_to_t_topp3(S, profile, 0.0)
    s_t = copp.interpolation.t_to_s_topp3_uniform(S, profile, t_s, DT, t0=0.0, include_final=True)
    return PATH.evaluate_q(s_t).q


def solve_all():
    robot2 = build_robot()
    t0 = time.perf_counter()
    a_ra = copp.solver.topp2_ra.solve(
        copp.solver.topp2_ra.Problem(robot2.constraints, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0)),
        copp.solver.topp2_ra.Options(),
    )
    topp2_ms = 1e3 * (time.perf_counter() - t0)
    t_final2, t_s2 = copp.interpolation.s_to_t_topp2(S, a_ra, 0.0)
    s_t2 = copp.interpolation.t_to_s_topp2_uniform(S, a_ra, t_s2, DT, t0=0.0, include_final=True)

    sweep = []  # rows: jerk, t_f after linearization 1..NUM_CONVERGED, seconds per solve
    profiles = {}
    for jerk in SWEEP_JERKS:
        robot = build_robot(jerk)
        t0 = time.perf_counter()
        ps = solve_topp3(robot, a_ra, NUM_CONVERGED)
        per_solve = (time.perf_counter() - t0) / NUM_CONVERGED
        sweep.append((jerk, [t_final3(p) for p in ps], per_solve))
        if jerk in PROFILE_JERKS:
            profiles[jerk] = ps[NUM_ITERATIONS - 1]

    # COPP3-SOCP with only the time objective solves the same problem as TOPP3-SOCP
    robot = build_robot(100.0)
    a_lin, b_lin, copp3 = a_ra, None, []
    for _ in range(NUM_ITERATIONS):
        problem = copp.solver.copp3_socp.Problem(robot, [copp.objective.Time(1.0)], a_lin, idx_s_start=0,
                                                 a_boundary=(0.0, 0.0), b_boundary=(0.0, 0.0),
                                                 b_linearization=b_lin)
        p = copp.solver.copp3_socp.solve(problem, copp.solver.copp3_socp.Options(allow_almost_solved=True))
        copp3.append(t_final3(p))
        a_lin, b_lin = p.a, p.b

    # Step 5: time plus a small total-variation term (torque = ddq without inverse dynamics)
    robot = build_robot(TV_JERK)
    objectives = [copp.objective.Time(1.0), copp.objective.TotalVariationTorque(TV_WEIGHT, np.full(DIM, 1.0 / ACC_MAX))]
    a_lin, b_lin = a_ra, None
    for _ in range(NUM_ITERATIONS):
        problem = copp.solver.copp3_socp.Problem(robot, objectives, a_lin, idx_s_start=0, a_boundary=(0.0, 0.0),
                                                 b_boundary=(0.0, 0.0), b_linearization=b_lin)
        p_tv = copp.solver.copp3_socp.solve(problem, copp.solver.copp3_socp.Options(allow_almost_solved=True))
        a_lin, b_lin = p_tv.a, p_tv.b

    return {
        "topp2_ms": topp2_ms,
        "t_final2": t_final2,
        "q_t2": PATH.evaluate_q(s_t2).q,
        "sweep": sweep,
        "q_t3": {jerk: sample_topp3(p) for jerk, p in profiles.items()},
        "copp3": copp3,
        "t_tv": t_final3(p_tv),
        "q_tv": sample_topp3(p_tv),
    }


def jerk_flips(q_t, jerk_max):
    """Per joint: sign changes of the 1 ms jerk, counting only samples above 20 % of the limit."""
    _, _, (_, jerk) = time_derivatives(q_t, DT)
    flips = []
    for j in range(DIM):
        big = jerk[np.abs(jerk[:, j]) > 0.2 * jerk_max, j]
        flips.append(int(np.sum(np.diff(np.sign(big)) != 0)))
    return np.array(flips)


def busiest_joint(q_t):
    """Joint whose acceleration sits at its limit for the most samples."""
    _, (_, acc), _ = time_derivatives(q_t, DT)
    return int(np.argmax(np.mean(np.abs(acc) >= 0.98 * ACC_MAX, axis=0)))


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def figure_tradeoff(data, lang):
    text = TEXT[lang]
    jerks = np.array([row[0] for row in data["sweep"]])
    t = np.array([row[1] for row in data["sweep"]])  # (len(jerks), NUM_CONVERGED)
    t2 = data["t_final2"]
    converged = t[:, -1]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(8.8, 3.6))
    increase = 100.0 * (t[:, NUM_ITERATIONS - 1] / t2 - 1.0)
    ax1.plot(jerks, increase, color=BLUE, marker="o", markersize=3.5, zorder=3)
    for jerk in PAGE_JERKS:
        i = int(np.flatnonzero(jerks == jerk)[0])
        ax1.annotate(f"+{increase[i]:.1f}%", (jerk, increase[i]), xytext=(6, 4), textcoords="offset points",
                     color=INK, fontsize=8.5)
    ax1.set_xscale("log")
    ax1.set_xlabel(text["jerk_x"])
    ax1.set_ylabel(text["extra_y"])
    ax1.set_ylim(bottom=0.0)
    ax1.set_title(text["cost_title"], loc="left", pad=26)
    ramp = (lambda x: ACC_MAX / np.maximum(x, 1e-12), lambda x: ACC_MAX / np.maximum(x, 1e-12))
    top = ax1.secondary_xaxis("top", functions=ramp)
    top.set_xticks([1.0, 0.1, 0.01], ["1 s", "100 ms", "10 ms"])
    top.minorticks_off()
    top.set_xlabel(text["ramp_x"], color=INK_2, fontsize=8.5)
    top.tick_params(length=0, labelsize=8, colors=INK_2)
    top.spines["top"].set_visible(False)

    colors = (ORANGE, BLUE, AQUA)
    for i, color in enumerate(colors):
        gap = 100.0 * (t[:, i] / converged - 1.0)
        gap = np.where(gap >= NOISE, gap, np.nan)
        ax2.plot(jerks, gap, color=color, marker="o", markersize=3.5, zorder=3, label=text["linearized"][i])
    ax2.set_xscale("log")
    ax2.set_yscale("log")
    ax2.set_ylim(NOISE, 100.0)
    ax2.set_yticks([1e-3, 1e-2, 1e-1, 1, 10, 100], ["0.001%", "0.01%", "0.1%", "1%", "10%", "100%"])
    ax2.set_xlabel(text["jerk_x"])
    ax2.set_ylabel(text["gap_y"])
    ax2.legend(loc="upper right")
    for ax in (ax1, ax2):
        style_axes(ax)
    fig.tight_layout(w_pad=2.0)
    # the left title sits above the secondary axis; put the right one at the same height
    fig.canvas.draw()
    title_y = ax1.title.get_window_extent().y0
    y_axes = ax2.transAxes.inverted().transform((0.0, title_y))[1]
    ax2.set_title(text["gap_title"], loc="left", y=y_axes, pad=0)
    return fig


def figure_acceleration(data, joint, lang):
    text = TEXT[lang]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 4.8), sharex=True)
    series = [(text["topp2"], data["q_t2"], REFERENCE)]
    series += [(text["third"].format(jerk=jerk), data["q_t3"][jerk], c)
               for jerk, c in zip(PROFILE_JERKS, (BLUE, ORANGE))]
    for label, q_t, color in series:
        (_, _), (ia, acc), (ij, jerk) = time_derivatives(q_t, DT)
        ax1.plot(ia * DT, acc[:, joint], color=color, linewidth=1.2, label=label, zorder=2)
        if color != REFERENCE:  # the second-order jerk is a train of spikes, off this scale
            ax2.plot(ij * DT, jerk[:, joint], color=color, linewidth=1.0, zorder=2)
    for ax, lim in ((ax1, ACC_MAX), (ax2, max(PROFILE_JERKS))):
        for sign in (1, -1):
            ax.axhline(sign * lim, color=LIMIT, linewidth=0.8, linestyle=(0, (4, 3)), zorder=1)
    for jerk in PROFILE_JERKS[1:]:
        for sign in (1, -1):
            ax2.axhline(sign * jerk, color=ORANGE, linewidth=0.8, linestyle=(0, (4, 3)), zorder=1, alpha=0.7)
    ax1.set_ylabel(text["acc_y"])
    ax1.set_title(text["acc_title"].format(joint=joint + 1, window=WINDOW), loc="left")
    ax1.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=3, borderaxespad=0.2)
    ax2.set_ylabel(text["jerk_y"])
    ax2.set_title(text["jerk_title"].format(joint=joint + 1), loc="left")
    ax2.set_ylim(-1.25 * max(PROFILE_JERKS), 1.25 * max(PROFILE_JERKS))
    ax2.set_xlabel(text["time"])
    ax2.set_xlim(0.0, WINDOW)
    for ax in (ax1, ax2):
        style_axes(ax)
    fig.tight_layout(h_pad=1.0)
    return fig


def figure_smoothing(data, joint, lang):
    text = TEXT[lang]
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 4.4), sharex=True, sharey=True)
    t_topp3 = next(tfs[NUM_ITERATIONS - 1] for jerk, tfs, _ in data["sweep"] if jerk == TV_JERK)
    rows = (
        (data["q_t3"][TV_JERK], t_topp3, BLUE, text["time_only"]),
        (data["q_tv"], data["t_tv"], AQUA, text["time_tv"]),
    )
    t_end = max(len(row[0]) for row in rows) * DT
    for ax, (q_t, t_f, color, title) in zip(axes, rows):
        _, _, (ij, jerk) = time_derivatives(q_t, DT)
        ax.plot(ij * DT, jerk[:, joint], color=color, linewidth=1.0, zorder=2)
        for sign in (1, -1):
            ax.axhline(sign * TV_JERK, color=LIMIT, linewidth=0.8, linestyle=(0, (4, 3)), zorder=1)
        ax.set_title(text["row_title"].format(title=title, t_f=t_f), loc="left")
        ax.set_ylabel(text["jerk_y"])
        style_axes(ax)
    axes[0].set_ylim(-1.3 * TV_JERK, 1.3 * TV_JERK)
    axes[1].set_xlabel(text["time"])
    axes[1].set_xlim(0.0, t_end * 1.01)
    fig.tight_layout(h_pad=1.0)
    return fig


def main() -> None:
    png = "--png" in sys.argv
    use_style("copp-second-vs-third")
    data = solve_all()
    t2 = data["t_final2"]
    print(f"copp {copp.version()}")
    print(f"TOPP2-RA: t_f = {t2:.4f} s ({data['topp2_ms']:.2f} ms)")
    _, (_, acc2), (_, jerk2) = time_derivatives(data["q_t2"], DT)
    print(f"TOPP2 1 ms samples: peak |acc| = {np.abs(acc2).max():.2f}, peak |jerk| = {np.abs(jerk2).max():.0f}")
    joint = busiest_joint(data["q_t2"])
    print(f"busiest joint: {joint + 1}")
    print("jerk  A/J(ms)  t_f[1..3]  converged  +%(3)  gap1 gap2 gap3  s/solve")
    for jerk, tfs, per_solve in data["sweep"]:
        conv = tfs[-1]
        gaps = " ".join(f"{100 * (x / conv - 1):.3f}%" for x in tfs[:3])
        print(f"{jerk:6.0f} {1e3 * ACC_MAX / jerk:7.1f}  {' '.join(f'{x:.4f}' for x in tfs[:3])}  {conv:.4f}  "
              f"{100 * (tfs[2] / t2 - 1):+.2f}%  {gaps}  {per_solve:.3f}")
    last_change = max(abs(tfs[-1] - tfs[-2]) for _, tfs, _ in data["sweep"])
    print(f"largest change of t_f between the last two linearizations: {last_change:.1e} s")
    print("COPP3-SOCP (Time) at J=100:", " ".join(f"{x:.4f}" for x in data["copp3"]))
    for jerk, q_t in data["q_t3"].items():
        _, (_, acc), (_, jk) = time_derivatives(q_t, DT)
        print(f"J={jerk:.0f}: 1 ms peak |acc| {np.abs(acc).max():.3f}, peak |jerk| {np.abs(jk).max():.2f}")
    print(f"COPP3-SOCP time + {TV_WEIGHT:g} TV at J={TV_JERK:.0f}: t_f = {data['t_tv']:.4f} s")
    f_topp = jerk_flips(data["q_t3"][TV_JERK], TV_JERK)
    f_tv = jerk_flips(data["q_tv"], TV_JERK)
    print(f"jerk sign flips per joint (|jerk| > 20 % of J): TOPP3-SOCP {f_topp} total {f_topp.sum()}; "
          f"with TV {f_tv} total {f_tv.sum()}")
    for lang in LANGUAGES:
        figures = (
            ("tradeoff", figure_tradeoff(data, lang)),
            ("acceleration", figure_acceleration(data, joint, lang)),
            ("smoothing", figure_smoothing(data, joint, lang)),
        )
        for name, fig in figures:
            out = save(fig, FOLDER, file_name(name, lang), png)
            print(f"wrote {out.name}")


if __name__ == "__main__":
    main()
