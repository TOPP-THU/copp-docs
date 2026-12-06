"""Generate the figures of the example page ``docs/examples/torque-thermal.zh.md``.

The script builds the same two-link arm, path and limits as the page, solves
TOPP2-RA and COPP2-SOCP (time + w * thermal energy for a sweep of w, and the
thermal energy alone), and writes SVG figures to
``docs/assets/images/examples/torque-thermal/``, each in English (``name.svg``)
and Chinese (``name.zh.svg``). It also prints the numbers quoted on the page
(the gravity share of the thermal energy, and the thermal-only solution of the
same arm without gravity).

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/torque_thermal_figures.py [--png]
"""

from __future__ import annotations

import sys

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
    use_style,
)

FOLDER = "examples/torque-thermal"
LANGUAGES = ("zh", "en")

# ---------------------------------------------------------------------------
# The example (kept identical to the Python tab of the page)
# ---------------------------------------------------------------------------
L1, L2 = 0.4, 0.3
M1, M2 = 3.0, 2.0
G = 9.81
WAYPOINTS_DEG = np.array([[-10.0, 110.0], [40.0, 50.0], [100.0, -10.0], [150.0, -70.0]])
DIM, NUM_S = 2, 1001
VEL_MAX = np.array([6.0, 8.0])
TAU_MAX = np.array([60.0, 25.0])
NORMALIZE = 1.0 / TAU_MAX
PAGE_WEIGHTS = (1.0, 10.0, 100.0)
SWEEP_WEIGHTS = np.logspace(-1, 3, 17)

PATH = copp.Path.from_waypoints_interpolating(np.deg2rad(WAYPOINTS_DEG))
S = np.linspace(0.0, 1.0, NUM_S)
D = PATH.evaluate_up_to_2nd(S)

TEXT = {
    "zh": {
        "tip": "末端轨迹",
        "gravity": "重力",
        "x": r"$x\ (\mathrm{m})$",
        "y": r"$y\ (\mathrm{m})$",
        "arm_title": "二轴连杆在竖直平面内经过 4 个路径点",
        "fastest": "TOPP2-RA（用时最短）",
        "weighted": "用时 + 10 × 热能",
        "thermal": "只优化热能",
        "tau1_title": "关节 1 的力矩",
        "tau2_title": "关节 2 的力矩",
        "time": r"时间 $t\ (\mathrm{s})$",
        "tf_x": r"终端时间 $t_\mathrm{f}\ (\mathrm{s})$",
        "energy_y": r"热能 $J_\mathrm{th}\ (\mathrm{s})$",
        "tradeoff_title": r"用时与热能的取舍：目标为 $t_\mathrm{f}+w\,J_\mathrm{th}$",
    },
    "en": {
        "tip": "end-effector path",
        "gravity": "gravity",
        "x": r"$x\ (\mathrm{m})$",
        "y": r"$y\ (\mathrm{m})$",
        "arm_title": "Two-link arm in a vertical plane, through 4 waypoints",
        "fastest": "TOPP2-RA (minimum time)",
        "weighted": "time + 10 × thermal energy",
        "thermal": "thermal energy only",
        "tau1_title": "Joint 1 torque",
        "tau2_title": "Joint 2 torque",
        "time": r"time $t\ (\mathrm{s})$",
        "tf_x": r"terminal time $t_\mathrm{f}\ (\mathrm{s})$",
        "energy_y": r"thermal energy $J_\mathrm{th}\ (\mathrm{s})$",
        "tradeoff_title": r"Time versus heat: objective $t_\mathrm{f}+w\,J_\mathrm{th}$",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"


def make_dynamics(g):
    def inverse_dynamics(q, dq, ddq):
        c1, c12 = np.cos(q[0]), np.cos(q[0] + q[1])
        s2, c2 = np.sin(q[1]), np.cos(q[1])
        m11 = (M1 + M2) * L1**2 + M2 * L2**2 + 2.0 * M2 * L1 * L2 * c2
        m12 = M2 * L2**2 + M2 * L1 * L2 * c2
        m22 = M2 * L2**2
        h = M2 * L1 * L2 * s2
        g1 = (M1 + M2) * g * L1 * c1 + M2 * g * L2 * c12
        g2 = M2 * g * L2 * c12
        return np.array([
            m11 * ddq[0] + m12 * ddq[1] - h * (2.0 * dq[0] * dq[1] + dq[1] ** 2) + g1,
            m12 * ddq[0] + m22 * ddq[1] + h * dq[0] ** 2 + g2,
        ])

    return inverse_dynamics


inverse_dynamics = make_dynamics(G)


def build_robot(dynamics=inverse_dynamics):
    robot = copp.Robot(DIM, capacity=NUM_S, inverse_dynamics=dynamics)
    robot.append_s(S)
    robot.set_q_from_path_3rd(PATH, 0, NUM_S)
    robot.add_velocity_limits(VEL_MAX, -VEL_MAX, start_idx_s=0, length=NUM_S)
    robot.add_torque_limits(TAU_MAX, -TAU_MAX, start_idx_s=0, length=NUM_S)
    return robot


def solve_copp2(robot, objectives):
    problem = copp.solver.copp2_socp.Problem(robot, objectives, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0))
    return copp.solver.copp2_socp.solve(problem, copp.solver.copp2_socp.Options(allow_almost_solved=True))


def interval_torques(a, dynamics=inverse_dynamics):
    """Torque on each interval (right limit at s_k), time per interval, station times."""
    ds = np.diff(S)
    b = np.diff(a) / (2.0 * ds)
    dt = 2.0 * ds / (np.sqrt(a[:-1]) + np.sqrt(a[1:]))
    tau = np.array([dynamics(D.q[k], D.dq[k] * np.sqrt(a[k]), D.ddq[k] * a[k] + D.dq[k] * b[k])
                    for k in range(NUM_S - 1)])
    t_s = np.concatenate([[0.0], np.cumsum(dt)])
    return tau, dt, t_s


def energy(a, dynamics=inverse_dynamics):
    tau, dt, _ = interval_torques(a, dynamics)
    return float(np.sum(dt * np.sum((tau * NORMALIZE) ** 2, axis=1)))


def gravity_energy(a):
    """Thermal energy of the gravity torque alone, along the timing of profile a."""
    _, dt, _ = interval_torques(a)
    tau_g = np.array([inverse_dynamics(D.q[k], np.zeros(DIM), np.zeros(DIM)) for k in range(NUM_S - 1)])
    return float(np.sum(dt * np.sum((tau_g * NORMALIZE) ** 2, axis=1)))


def solve_all():
    robot = build_robot()
    a_ra = copp.solver.topp2_ra.solve(
        copp.solver.topp2_ra.Problem(robot.constraints, idx_s_interval=(0, NUM_S - 1), a_boundary=(0.0, 0.0)),
        copp.solver.topp2_ra.Options(),
    )
    profiles = {"TOPP2-RA": a_ra}
    for w in PAGE_WEIGHTS:
        profiles[w] = solve_copp2(robot, [copp.objective.Time(1.0), copp.objective.ThermalEnergy(w, NORMALIZE)])
    profiles["thermal"] = solve_copp2(robot, [copp.objective.ThermalEnergy(1.0, NORMALIZE)])

    sweep = []
    for w in SWEEP_WEIGHTS:
        a = solve_copp2(robot, [copp.objective.Time(1.0), copp.objective.ThermalEnergy(w, NORMALIZE)])
        sweep.append((w, copp.interpolation.s_to_t_topp2(S, a, 0.0)[0], energy(a)))

    no_gravity = make_dynamics(0.0)
    robot0 = build_robot(no_gravity)
    a0 = solve_copp2(robot0, [copp.objective.ThermalEnergy(1.0, NORMALIZE)])
    return {"profiles": profiles, "sweep": sweep,
            "no_gravity": (copp.interpolation.s_to_t_topp2(S, a0, 0.0)[0], energy(a0, no_gravity))}


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def arm_points(q):
    elbow = np.array([L1 * np.cos(q[0]), L1 * np.sin(q[0])])
    tip = elbow + np.array([L2 * np.cos(q[0] + q[1]), L2 * np.sin(q[0] + q[1])])
    return np.array([[0.0, 0.0], elbow, tip])


def figure_arm(lang):
    text = TEXT[lang]
    fig, ax = plt.subplots(figsize=(5.6, 4.2))
    q_path = PATH.evaluate_q(S).q
    tips = np.array([arm_points(q)[2] for q in q_path])
    elbows = np.array([arm_points(q)[1] for q in q_path])
    ax.plot(elbows[:, 0], elbows[:, 1], color=REFERENCE, linewidth=1.0, linestyle=(0, (3, 3)), zorder=1)
    ax.plot(tips[:, 0], tips[:, 1], color=BLUE, linewidth=1.5, zorder=2, label=text["tip"])
    shades = ["#9cc3f0", "#6aa5e8", "#3f88dc", "#1c5fae"]
    for k, (q_deg, shade) in enumerate(zip(WAYPOINTS_DEG, shades)):
        pts = arm_points(np.deg2rad(q_deg))
        ax.plot(pts[:, 0], pts[:, 1], color=shade, linewidth=3.0, solid_capstyle="round", zorder=3)
        ax.plot(pts[1:, 0], pts[1:, 1], "o", color=shade, markersize=6, zorder=4)
        offset = {0: (8, -4), 1: (8, 2), 2: (-8, 6), 3: (-20, 4)}[k]
        ax.annotate(f"$P_{k}$", pts[2], xytext=offset, textcoords="offset points", color=INK, fontsize=9.5)
    ax.plot([0.0], [0.0], "s", color=INK, markersize=7, zorder=5)
    ax.annotate("", xy=(0.52, 0.18), xytext=(0.52, 0.38),
                arrowprops={"arrowstyle": "-|>", "color": INK_2, "linewidth": 1.2})
    ax.annotate(text["gravity"], (0.52, 0.28), xytext=(6, 0), textcoords="offset points", color=INK_2,
                va="center", fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlim(-0.62, 0.72)
    ax.set_ylim(-0.12, 0.78)
    ax.set_xlabel(text["x"])
    ax.set_ylabel(text["y"])
    ax.set_title(text["arm_title"], loc="left")
    style_axes(ax)
    fig.tight_layout()
    return fig


def figure_torque(data, lang):
    text = TEXT[lang]
    cases = (
        (text["fastest"], data["profiles"]["TOPP2-RA"], BLUE),
        (text["weighted"], data["profiles"][10.0], ORANGE),
        (text["thermal"], data["profiles"]["thermal"], AQUA),
    )
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 4.8), sharex=True)
    for label, a, color in cases:
        tau, _, t_s = interval_torques(a)
        for j, ax in enumerate(axes):
            ax.step(t_s[:-1], tau[:, j], where="post", color=color, linewidth=1.3, label=label, zorder=2)
    for j, ax in enumerate(axes):
        for sign in (1, -1):
            ax.axhline(sign * TAU_MAX[j], color=LIMIT, linewidth=0.8, linestyle=(0, (4, 3)), zorder=1)
        ax.set_ylabel(rf"$\tau_{j + 1}\ (\mathrm{{N\,m}})$")
        ax.set_ylim(-1.2 * TAU_MAX[j], 1.2 * TAU_MAX[j])
        style_axes(ax)
    axes[0].set_title(text["tau1_title"], loc="left")
    axes[1].set_title(text["tau2_title"], loc="left")
    axes[0].legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=3, borderaxespad=0.2)
    axes[1].set_xlabel(text["time"])
    axes[1].set_xlim(0.0, 0.95)
    fig.tight_layout(h_pad=1.0)
    return fig


def figure_tradeoff(data, lang):
    text = TEXT[lang]
    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    t = np.array([row[1] for row in data["sweep"]])
    e = np.array([row[2] for row in data["sweep"]])
    ax.plot(t, e, color=BLUE, marker="o", markersize=3.0, zorder=2)
    a_ra = data["profiles"]["TOPP2-RA"]
    a_th = data["profiles"]["thermal"]
    points = [("TOPP2-RA", a_ra, (8, 2))]
    points += [(f"$w={w:g}$", data["profiles"][w], (8, 2)) for w in PAGE_WEIGHTS]
    points += [(text["thermal"], a_th, (-8, -14))]
    for label, a, offset in points:
        tf = copp.interpolation.s_to_t_topp2(S, a, 0.0)[0]
        en = energy(a)
        ax.plot([tf], [en], "o", color=INK if label != "TOPP2-RA" else BLUE, markersize=5, zorder=3)
        ha = "right" if offset[0] < 0 else "left"
        ax.annotate(label, (tf, en), xytext=offset, textcoords="offset points", color=INK, fontsize=8.5, ha=ha)
    ax.set_xlabel(text["tf_x"])
    ax.set_ylabel(text["energy_y"])
    ax.set_title(text["tradeoff_title"], loc="left")
    ax.set_xlim(0.55, 0.95)
    ax.set_ylim(0.14, 0.32)
    style_axes(ax)
    fig.tight_layout()
    return fig


def main() -> None:
    png = "--png" in sys.argv
    use_style("copp-torque-thermal")
    data = solve_all()
    print(f"copp {copp.version()}")
    q_path = PATH.evaluate_q(S).q
    g_path = np.array([inverse_dynamics(q, np.zeros(DIM), np.zeros(DIM)) for q in q_path])
    print("max |gravity torque| / tau_max along the path:", np.round(np.abs(g_path).max(axis=0) / TAU_MAX, 3))
    for key, a in data["profiles"].items():
        tf = copp.interpolation.s_to_t_topp2(S, a, 0.0)[0]
        en, eg = energy(a), gravity_energy(a)
        print(f"{str(key):>9}: t_f = {tf:.4f} s, E = {en:.4f}, gravity-only E along it = {eg:.4f} ({eg / en:.0%})")
    for w, tf, en in data["sweep"]:
        print(f"  w = {w:8.3f}: t_f = {tf:.4f} s, E = {en:.4f}")
    tf0, e0 = data["no_gravity"]
    print(f"without gravity, thermal only: t_f = {tf0:.2f} s, E = {e0:.5f}")
    for lang in LANGUAGES:
        figures = (("arm", figure_arm(lang)), ("torque", figure_torque(data, lang)),
                   ("tradeoff", figure_tradeoff(data, lang)))
        for name, fig in figures:
            out = save(fig, FOLDER, file_name(name, lang), png)
            print(f"wrote {out.name}")


if __name__ == "__main__":
    main()
