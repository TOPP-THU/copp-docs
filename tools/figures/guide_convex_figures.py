"""Generate the figure of the guide page ``docs/guide/convex-objective.md``.

The script solves the quickstart example (two-axis waypoints, velocity and
acceleration limits 1 and 2, jerk limits 10) with the time-optimal solvers and
with COPP2-SOCP / COPP3-SOCP, and writes ``convex-compare.svg`` (English) and
``convex-compare.zh.svg`` (Chinese) to ``docs/assets/images/guide/``:

- top: axis 2 acceleration of the second-order trajectories, TOPP2-RA and
  time + w * thermal energy (w = 0.1, 1);
- bottom: axis 2 jerk of the third-order trajectories, TOPP3-SOCP and
  time + 0.01 * total variation of torque (two linearizations each).

Without inverse dynamics, COPP evaluates the torque as tau = ddq, and the page
uses normalize = 1 / acc_max. The script also prints the numbers quoted on the
page.

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/guide_convex_figures.py [--png]
"""

from __future__ import annotations

import sys

import numpy as np

import copp_py as copp

from figure_style import (
    AQUA,
    BLUE,
    LIMIT,
    ORANGE,
    plt,
    save,
    style_axes,
    use_style,
)

FOLDER = "guide"
LANGUAGES = ("zh", "en")

TEXT = {
    "zh": {
        "acc_title": "二阶，第 2 轴加速度：加入热能后，跳变变成斜坡",
        "jerk_title": "三阶，第 2 轴加加速度：加入力矩全变分后，不再来回切换",
        "topp2": "TOPP2-RA（{t:.3f} s）",
        "thermal": "用时 + {w:g} × 热能（{t:.3f} s）",
        "topp3": "TOPP3-SOCP（{t:.3f} s）",
        "tv": "用时 + {w:g} × 力矩全变分（{t:.3f} s）",
        "time": r"时间 $t\ (\mathrm{s})$",
    },
    "en": {
        "acc_title": "Second order, axis 2 acceleration: with thermal energy, jumps become ramps",
        "jerk_title": "Third order, axis 2 jerk: with total variation, no more chattering",
        "topp2": "TOPP2-RA ({t:.3f} s)",
        "thermal": "time + {w:g} × thermal energy ({t:.3f} s)",
        "topp3": "TOPP3-SOCP ({t:.3f} s)",
        "tv": "time + {w:g} × total variation ({t:.3f} s)",
        "time": r"Time $t\ (\mathrm{s})$",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"


# ---------------------------------------------------------------------------
# The quickstart example
# ---------------------------------------------------------------------------
WAYPOINTS = np.array([[0.0, 0.0], [0.2, 0.3], [0.5, 0.35], [0.7, 0.1], [1.0, 0.2]])
DIM, NUM_S = 2, 1001
VEL_MAX = np.array([1.0, 1.0])
ACC_MAX = np.array([2.0, 2.0])
JERK_MAX = np.array([10.0, 10.0])
NORMALIZE = 1.0 / ACC_MAX
THERMAL_WEIGHTS = (0.1, 1.0)
TV_WEIGHT = 0.01
AXIS = 1  # axis 2
DT = 1.0e-3

PATH = copp.Path.from_waypoints_interpolating(WAYPOINTS)
S = np.linspace(0.0, 1.0, NUM_S)


def as_rows(m) -> np.ndarray:
    """Path evaluations as (samples, DIM)."""
    m = np.asarray(m)
    return m if m.shape[-1] == DIM else m.T


def build_robot() -> copp.Robot:
    robot = copp.Robot(DIM, capacity=NUM_S)
    robot.append_s(S)
    robot.set_q_from_path_3rd(PATH, 0, NUM_S)
    robot.add_velocity_limits(VEL_MAX, -VEL_MAX, start_idx_s=0, length=NUM_S)
    robot.add_acceleration_limits(ACC_MAX, -ACC_MAX, start_idx_s=0, length=NUM_S)
    return robot


def acceleration_2nd(a):
    """Exact axis accelerations of a second-order profile, sampled every DT.

    In interval k, b is constant and a is linear in s, so
    ddq = q''(s) a(s) + q'(s) b_k.
    """
    t_final, t_s = copp.interpolation.s_to_t_topp2(S, a, 0.0)
    s_t = np.asarray(copp.interpolation.t_to_s_topp2_uniform(S, a, t_s, DT, t0=0.0, include_final=False))
    b = np.diff(a) / (2.0 * np.diff(S))
    k = np.clip(np.searchsorted(S, s_t, side="right") - 1, 0, NUM_S - 2)
    a_t = a[k] + 2.0 * b[k] * (s_t - S[k])
    d = PATH.evaluate_up_to_2nd(s_t)
    acc = as_rows(d.ddq) * a_t[:, None] + as_rows(d.dq) * b[k][:, None]
    return t_final, np.arange(len(s_t)) * DT, acc


def jerk_3rd(profile):
    """Axis jerk of a third-order profile: central differences of 1 ms samples."""
    t_final, t_s = copp.interpolation.s_to_t_topp3(S, profile, 0.0)
    s_t = np.asarray(copp.interpolation.t_to_s_topp3_uniform(S, profile, t_s, DT, t0=0.0, include_final=False))
    q = as_rows(PATH.evaluate_q(s_t).q)
    jerk = (q[4:] - 2.0 * q[3:-1] + 2.0 * q[1:-3] - q[:-4]) / (2.0 * DT**3)
    return t_final, np.arange(2, len(q) - 2) * DT, jerk


def thermal_energy_2nd(a) -> float:
    """J_th = int sum_j (nu_j ddq_j)^2 dt, exact per interval (tau = ddq)."""
    _, t_s = copp.interpolation.s_to_t_topp2(S, a, 0.0)
    d = PATH.evaluate_up_to_2nd(S)
    dq, ddq = as_rows(d.dq), as_rows(d.ddq)
    b = np.diff(a) / (2.0 * np.diff(S))
    left = ddq[:-1] * a[:-1, None] + dq[:-1] * b[:, None]
    right = ddq[1:] * a[1:, None] + dq[1:] * b[:, None]
    dt = np.diff(t_s)
    return float(np.sum(0.5 * dt * (np.sum((left * NORMALIZE) ** 2, 1) + np.sum((right * NORMALIZE) ** 2, 1))))


def solve_third_order(robot, objectives, num_iterations=2):
    """TOPP3-SOCP (objectives None) or COPP3-SOCP, linearized num_iterations times."""
    module = copp.solver.topp3_socp if objectives is None else copp.solver.copp3_socp
    head = (robot.constraints,) if objectives is None else (robot, objectives)
    options = module.Options(allow_almost_solved=True)
    profile = None
    for _ in range(num_iterations):
        a_lin = A_RA if profile is None else profile.a
        b_lin = None if profile is None else profile.b
        problem = module.Problem(*head, a_lin, idx_s_start=0, a_boundary=(0.0, 0.0), b_boundary=(0.0, 0.0),
                                 b_linearization=b_lin)
        profile = module.solve(problem, options)
    return profile


ROBOT = build_robot()
A_RA = copp.solver.topp2_ra.solve(
    copp.solver.topp2_ra.Problem(ROBOT.constraints, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0)),
    copp.solver.topp2_ra.Options(),
)


def solve_all():
    second = {"topp2": A_RA}
    for w in THERMAL_WEIGHTS:
        objectives = [copp.objective.Time(1.0), copp.objective.ThermalEnergy(w, NORMALIZE)]
        problem = copp.solver.copp2_socp.Problem(ROBOT, objectives, idx_s_interval=(0, NUM_S - 1),
                                                 a_boundary=(0.0, 0.0))
        second[w] = np.asarray(copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options()))
    ROBOT.add_jerk_limits(JERK_MAX, -JERK_MAX, start_idx_s=0, length=NUM_S)
    ROBOT.constraints.amax_substitute(A_RA, 0)
    third = {
        "topp3": solve_third_order(ROBOT, None),
        "tv": solve_third_order(ROBOT, [copp.objective.Time(1.0),
                                        copp.objective.TotalVariationTorque(TV_WEIGHT, NORMALIZE)]),
    }
    return second, third


def limit_lines(ax, value):
    for sign in (1, -1):
        ax.axhline(sign * value, color=LIMIT, linewidth=0.8, linestyle=(0, (4, 3)), zorder=1)


def draw(second, third, lang: str, png: bool):
    text = TEXT[lang]
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 5.4), sharex=True)
    ax = axes[0]
    curves = [(text["topp2"], second["topp2"], BLUE, None)]
    curves += [(text["thermal"], second[w], color, w) for w, color in zip(THERMAL_WEIGHTS, (ORANGE, AQUA))]
    for label, a, color, w in curves:
        t_final, t, acc = acceleration_2nd(a)
        ax.plot(t, acc[:, AXIS], color=color, linewidth=1.3, zorder=2,
                label=label.format(t=t_final, w=w if w is not None else 0.0))
    limit_lines(ax, ACC_MAX[AXIS])
    ax.set_ylim(-1.25 * ACC_MAX[AXIS], 1.25 * ACC_MAX[AXIS])
    ax.set_ylabel(r"$\ddot{q}_2\ (\mathrm{m/s^2})$")
    ax.set_title(text["acc_title"], loc="left", pad=24)
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=3, borderaxespad=0.1)

    ax = axes[1]
    for label, key, color in ((text["topp3"], "topp3", BLUE), (text["tv"], "tv", ORANGE)):
        t_final, t, jerk = jerk_3rd(third[key])
        ax.plot(t, jerk[:, AXIS], color=color, linewidth=1.1 if key == "topp3" else 1.3, zorder=2,
                label=label.format(t=t_final, w=TV_WEIGHT))
    limit_lines(ax, JERK_MAX[AXIS])
    ax.set_ylim(-1.25 * JERK_MAX[AXIS], 1.25 * JERK_MAX[AXIS])
    ax.set_ylabel(r"$\dddot{q}_2\ (\mathrm{m/s^3})$")
    ax.set_title(text["jerk_title"], loc="left", pad=24)
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=2, borderaxespad=0.1)
    ax.set_xlabel(text["time"])
    ax.set_xlim(0.0, 3.1)
    for ax in axes:
        style_axes(ax)
    fig.tight_layout(h_pad=1.2)
    print(f"[convex-compare {lang}] ->", save(fig, FOLDER, file_name("convex-compare", lang), png))


def print_reference_numbers(second, third):
    t0, j0 = copp.interpolation.s_to_t_topp2(S, A_RA, 0.0)[0], thermal_energy_2nd(A_RA)
    print(f"TOPP2-RA: t_f = {t0:.4f} s, J_th = {j0:.4f}")
    for w in THERMAL_WEIGHTS:
        tf, jt = copp.interpolation.s_to_t_topp2(S, second[w], 0.0)[0], thermal_energy_2nd(second[w])
        print(f"time + {w:g} x thermal: t_f = {tf:.4f} s ({100 * (tf / t0 - 1):+.1f}%), "
              f"J_th = {jt:.4f} ({100 * (jt / j0 - 1):+.0f}%)")
    t3 = copp.interpolation.s_to_t_topp3(S, third["topp3"], 0.0)[0]
    tv = copp.interpolation.s_to_t_topp3(S, third["tv"], 0.0)[0]
    print(f"TOPP3-SOCP: t_f = {t3:.4f} s; time + {TV_WEIGHT:g} x TV: t_f = {tv:.4f} s ({100 * (tv / t3 - 1):+.2f}%)")


def main():
    png = "--png" in sys.argv
    use_style("copp-guide-convex")
    print(f"copp {copp.version()}")
    second, third = solve_all()
    print_reference_numbers(second, third)
    for lang in LANGUAGES:
        draw(second, third, lang, png)


if __name__ == "__main__":
    main()
