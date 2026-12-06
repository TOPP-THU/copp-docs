"""Generate the figures of the formulation pages (``docs/formulation/*.md``).

Figures written to ``docs/assets/images/formulation/``, each in Chinese
(``name.zh.svg``) and English (``name.svg``). The pages of both languages link
to ``name.svg``; the i18n plugin (suffix structure) serves ``name.zh.svg`` to
the Chinese site in its place.

- ``third-order-profile``  discretization page: a, b, c of a TOPP3-SOCP
  profile on a coarse grid, with the stationary intervals at both ends.
- ``between-grid``  discretization page: an axis acceleration of a TOPP2-RA
  profile between grid points, for three grid densities.
- ``linearization``  solver page: 1/sqrt(a) and its tangent at a_lin.

The script also prints the numbers quoted on the pages.

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib

Run from the repository root::

    python tools/figures/formulation_figures.py [--png]
"""

from __future__ import annotations

import sys

import numpy as np

import copp_py as copp

from figure_style import (
    AQUA,
    BAND,
    BLUE,
    INK,
    INK_2,
    LIMIT,
    ORANGE,
    plt,
    save,
    style_axes,
    use_style,
)

FOLDER = "formulation"
LANGUAGES = ("zh", "en")

TEXT = {
    "zh": {
        "profile_title": "三阶问题在各区间内的 $a$、$b$、$c$（16 个区间）",
        "profile_note": "静止区间（橙色）内 $c$ 趋于无穷，\n改用 $\\dddot{s}$ 为常数的模板",
        "grid_title": "二阶轨迹的各轴加速度：约束只在离散点上检查",
        "grid_label": "{n} 个区间（超出 {pct:.1f}%）",
        "grid_nodes": "离散点（区间起点一侧）",
        "grid_limit": "加速度上限",
        "grid_ylabel": r"$\max_j|\ddot{q}_j|\,/\,$上限",
        "lin_title": "切线始终在 $1/\\sqrt{a}$ 下方",
        "lin_tangent": r"切线 $(3a_\mathrm{lin}-a)/(2a_\mathrm{lin}^{3/2})$",
        "lin_touch": r"$a=a_\mathrm{lin}$ 处相切",
        "lin_zero": r"$a=3a_\mathrm{lin}$ 处切线为 0",
    },
    "en": {
        "profile_title": "Third-order profile: $a$, $b$, $c$ in each interval (16 intervals)",
        "profile_note": "In the stationary intervals (orange) $c$ tends to infinity;\n"
                        "a template with constant $\\dddot{s}$ is used instead",
        "grid_title": "Axis acceleration: limits are checked only at stations",
        "grid_label": "{n} intervals (exceeds by {pct:.1f}%)",
        "grid_nodes": "Stations (start side of each interval)",
        "grid_limit": "acceleration limit",
        "grid_ylabel": r"$\max_j|\ddot{q}_j|\,/\,$limit",
        "lin_title": "The tangent always lies below $1/\\sqrt{a}$",
        "lin_tangent": r"tangent $(3a_\mathrm{lin}-a)/(2a_\mathrm{lin}^{3/2})$",
        "lin_touch": r"tangent at $a=a_\mathrm{lin}$",
        "lin_zero": r"tangent is 0 at $a=3a_\mathrm{lin}$",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"

# ---------------------------------------------------------------------------
# A small two-axis example: q(s) = (L s, H sin(2 pi s)), s in [0, 1], in m.
# ---------------------------------------------------------------------------
L, H = 1.0, 0.15
VEL_MAX = np.array([1.0, 1.0])  # m/s
ACC_MAX = np.array([2.0, 2.0])  # m/s^2
JERK_MAX = np.array([10.0, 10.0])  # m/s^3


class SinePath:
    dim = 2

    def evaluate_up_to_3rd(self, s):
        s = np.atleast_1d(np.asarray(s, dtype=float))
        w = 2.0 * np.pi
        zero, one = np.zeros_like(s), np.ones_like(s)
        q = np.column_stack([L * s, H * np.sin(w * s)])
        dq = np.column_stack([L * one, H * w * np.cos(w * s)])
        ddq = np.column_stack([zero, -H * w**2 * np.sin(w * s)])
        dddq = np.column_stack([zero, -H * w**3 * np.cos(w * s)])
        return q, dq, ddq, dddq


PATH = copp.Path.from_evaluator_3rd(SinePath(), 0.0, 1.0)


def make_robot(s: np.ndarray, jerk: bool):
    n = len(s)
    robot = copp.Robot(2, capacity=n)
    robot.append_s(s)
    robot.set_q_from_path_3rd(PATH, 0, n)
    robot.add_velocity_limits(VEL_MAX, -VEL_MAX, start_idx_s=0, length=n)
    robot.add_acceleration_limits(ACC_MAX, -ACC_MAX, start_idx_s=0, length=n)
    if jerk:
        robot.add_jerk_limits(JERK_MAX, -JERK_MAX, start_idx_s=0, length=n)
    return robot


def solve_topp2(s: np.ndarray):
    robot = make_robot(s, jerk=False)
    problem = copp.solver.topp2_ra.Problem(
        robot.constraints, idx_s_interval=(0, len(s) - 1), a_boundary=(0.0, 0.0)
    )
    return copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())


def solve_topp3(s: np.ndarray, num_iterations: int = 3):
    a_ra = solve_topp2(s)
    robot = make_robot(s, jerk=True)
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    profile = None
    for _ in range(num_iterations):
        kwargs = {} if profile is None else {"b_linearization": profile.b}
        a_lin = a_ra if profile is None else profile.a
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints,
            a_lin,
            idx_s_start=0,
            a_boundary=(0.0, 0.0),
            b_boundary=(0.0, 0.0),
            **kwargs,
        )
        profile = copp.solver.topp3_socp.solve(problem, options)
    return profile


# ---------------------------------------------------------------------------
# Profiles inside the intervals (the formulas of the discretization page)
# ---------------------------------------------------------------------------
def third_order_curves(s, a, b, ns, nf, per_interval: int = 60):
    """a(s), b(s), c(s) inside every interval of a third-order profile."""
    n = len(s) - 1
    pieces = []
    u = np.linspace(0.0, 1.0, per_interval)
    for k in range(n):
        ds = s[k + 1] - s[k]
        sigma = ds * u
        if k < ns:  # stationary start: constant d3s/dt3, a ~ (s - s0)^(4/3)
            sigma = ds * u**4  # b ~ (s - s0)^(1/3) is steep at s0: pack samples there
            d = s[k] - s[0] + sigma
            a_k = a[ns] * (d / (s[ns] - s[0])) ** (4.0 / 3.0)
            with np.errstate(divide="ignore", invalid="ignore"):
                b_k = 2.0 * a_k / (3.0 * d)
                c_k = 2.0 * a_k / (9.0 * d**2)
            pieces.append((s[k] + sigma, a_k, b_k, c_k, True))
        elif k >= n - nf:  # stationary end, mirrored
            sigma = ds * (1.0 - u[::-1] ** 4)
            d = s[n] - (s[k] + sigma)
            a_k = a[n - nf] * (d / (s[n] - s[n - nf])) ** (4.0 / 3.0)
            with np.errstate(divide="ignore", invalid="ignore"):
                b_k = -2.0 * a_k / (3.0 * d)
                c_k = 2.0 * a_k / (9.0 * d**2)
            pieces.append((s[k] + sigma, a_k, b_k, c_k, True))
        else:
            c = (b[k + 1] - b[k]) / (s[k + 1] - s[k])
            pieces.append(
                (s[k] + sigma, a[k] + 2 * b[k] * sigma + c * sigma**2, b[k] + c * sigma,
                 np.full_like(sigma, c), False)
            )
    return pieces


def topp2_axis_acc_ratio(s, a, per_interval: int = 80):
    """max_j |qdd_j| / limit along s, with b constant in every interval."""
    ss, ratio = [], []
    for k in range(len(s) - 1):
        ds = s[k + 1] - s[k]
        b_k = (a[k + 1] - a[k]) / (2.0 * ds)
        sk = np.linspace(s[k], s[k + 1], per_interval)
        a_s = a[k] + 2.0 * b_k * (sk - s[k])
        _, dq, ddq, _ = SinePath().evaluate_up_to_3rd(sk)
        acc = ddq * a_s[:, None] + dq * b_k
        ss.append(sk)
        ratio.append(np.max(np.abs(acc) / ACC_MAX, axis=1))
    return np.concatenate(ss), np.concatenate(ratio)


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def figure_third_order_profile(png: bool):
    num_intervals = 16
    s = np.linspace(0.0, 1.0, num_intervals + 1)
    profile = solve_topp3(s)
    a, b = np.asarray(profile.a), np.asarray(profile.b)
    ns, nf = profile.num_stationary
    print(f"[third-order-profile] N={num_intervals}, num_stationary=({ns}, {nf})")
    # check the discrete relation a_{k+1} = a_k + (b_k + b_{k+1}) ds on ordinary intervals
    k = np.arange(ns, num_intervals - nf)
    resid = a[k + 1] - a[k] - (b[k] + b[k + 1]) * (s[k + 1] - s[k])
    print(f"  max |a_(k+1) - a_k - (b_k + b_(k+1)) ds| = {np.max(np.abs(resid)):.2e}")
    # check the stationary template at the start: b_k = 2 a_k / (3 (s_k - s_0))
    if ns > 0:
        print(f"  b_Ns = {b[ns]:.6f}, 2 a_Ns / (3 (s_Ns - s_0)) = {2 * a[ns] / (3 * (s[ns] - s[0])):.6f}")

    pieces = third_order_curves(s, a, b, ns, nf)
    for lang in LANGUAGES:
        draw_third_order_profile(s, a, b, ns, nf, pieces, lang, png)


def draw_third_order_profile(s, a, b, ns, nf, pieces, lang: str, png: bool):
    text = TEXT[lang]
    num_intervals = len(s) - 1
    fig, axes = plt.subplots(3, 1, figsize=(6.4, 5.6), sharex=True)
    labels = [r"$a=\dot{s}^2\ (\mathrm{s^{-2}})$", r"$b=\ddot{s}\ (\mathrm{s^{-2}})$",
              r"$c=\dddot{s}/\dot{s}\ (\mathrm{s^{-2}})$"]
    for ax in axes:
        style_axes(ax)
        for lo, hi in ((s[0], s[ns]), (s[num_intervals - nf], s[num_intervals])):
            if hi > lo:
                ax.axvspan(lo, hi, color=BAND, zorder=0, linewidth=0)
        for sk in s:
            ax.axvline(sk, color="#e7e7e7", linewidth=0.75, zorder=0)
        ax.grid(False)
    c_ordinary = []
    for x, a_k, b_k, c_k, stationary in pieces:
        color = ORANGE if stationary else BLUE
        axes[0].plot(x, a_k, color=color)
        axes[1].plot(x, b_k, color=color)
        axes[2].plot(x, c_k, color=color)
        if not stationary:
            c_ordinary.append(c_k[0])
    axes[0].scatter(s, a, s=14, color=INK, zorder=4)
    axes[1].scatter(s, b, s=14, color=INK, zorder=4)
    span = max(np.abs(c_ordinary)) if c_ordinary else 1.0
    axes[2].set_ylim(-1.6 * span, 1.6 * span)
    axes[2].annotate(text["profile_note"],
                     (s[ns] + 0.012, 1.5 * span), ha="left", va="top", color=ORANGE, fontsize=8)
    for ax, label in zip(axes, labels):
        ax.set_ylabel(label)
    axes[-1].set_xlabel(r"$s$")
    axes[0].set_title(text["profile_title"], loc="left")
    fig.tight_layout()
    print("  ->", save(fig, FOLDER, file_name("third-order-profile", lang), png))


def figure_between_grid(png: bool):
    curves = []
    for num_intervals, color in ((12, ORANGE), (24, BLUE), (48, AQUA)):
        s = np.linspace(0.0, 1.0, num_intervals + 1)
        a = np.asarray(solve_topp2(s))
        ss, ratio = topp2_axis_acc_ratio(s, a)
        print(f"[between-grid] N={num_intervals}: max ratio between grid points = {ratio.max():.4f}"
              f" (exceed {100 * (ratio.max() - 1):.2f}%)")
        nodes = None
        if num_intervals == 12:
            # node values: both sides of every node are checked by the solver
            _, dq, ddq, _ = SinePath().evaluate_up_to_3rd(s)
            b = (a[1:] - a[:-1]) / (2.0 * (s[1:] - s[:-1]))
            right = np.max(np.abs(ddq[:-1] * a[:-1, None] + dq[:-1] * b[:, None]) / ACC_MAX, axis=1)
            nodes = (s[:-1], right)
        curves.append((num_intervals, color, ss, ratio, nodes))
    for lang in LANGUAGES:
        draw_between_grid(curves, lang, png)


def draw_between_grid(curves, lang: str, png: bool):
    text = TEXT[lang]
    fig, ax = plt.subplots(figsize=(6.4, 3.7))
    style_axes(ax)
    for num_intervals, color, ss, ratio, nodes in curves:
        ax.plot(ss, ratio, color=color,
                label=text["grid_label"].format(n=num_intervals, pct=100 * (ratio.max() - 1)))
        if nodes is not None:
            ax.scatter(*nodes, s=14, color=INK, zorder=4, label=text["grid_nodes"])
    ax.axhline(1.0, color=LIMIT, linewidth=1.0, linestyle="--")
    ax.annotate(text["grid_limit"], (1.0, 1.0), xytext=(0, 3), textcoords="offset points",
                ha="right", va="bottom", color=INK_2, fontsize=8)
    ax.set_xlim(0.0, 1.0)
    ax.set_ylim(0.0, 1.12)
    ax.set_xlabel(r"$s$")
    ax.set_ylabel(text["grid_ylabel"])
    ax.set_title(text["grid_title"], loc="left")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=2)
    fig.tight_layout()
    print("  ->", save(fig, FOLDER, file_name("between-grid", lang), png))


def figure_linearization(png: bool):
    for lang in LANGUAGES:
        draw_linearization(lang, png)


def draw_linearization(lang: str, png: bool):
    text = TEXT[lang]
    a_lin = 1.0
    a = np.linspace(0.04, 3.6, 400)
    f = 1.0 / np.sqrt(a)
    tangent = (3.0 * a_lin - a) / (2.0 * a_lin**1.5)
    fig, ax = plt.subplots(figsize=(5.4, 3.2))
    style_axes(ax)
    ax.plot(a, f, color=BLUE, label=r"$1/\sqrt{a}$")
    ax.plot(a, tangent, color=ORANGE, label=text["lin_tangent"])
    ax.fill_between(a, tangent, f, where=f >= tangent, color=BAND, linewidth=0, zorder=0)
    ax.scatter([a_lin], [1.0 / np.sqrt(a_lin)], s=20, color=INK, zorder=4)
    ax.annotate(text["lin_touch"], (a_lin, 1.0), xytext=(10, 12), textcoords="offset points",
                color=INK, fontsize=8.5)
    ax.scatter([3 * a_lin], [0.0], s=20, color=ORANGE, zorder=4)
    ax.annotate(text["lin_zero"], (3 * a_lin, 0.0), xytext=(-8, -6),
                textcoords="offset points", ha="right", va="top", color=ORANGE, fontsize=8.5)
    ax.axhline(0.0, color=LIMIT, linewidth=0.8)
    ax.set_xlim(0.0, 3.6)
    ax.set_ylim(-0.4, 3.2)
    ax.set_xlabel(r"$a\ /\ a_\mathrm{lin}$")
    ax.set_title(text["lin_title"], loc="left")
    ax.legend(loc="upper right")
    fig.tight_layout()
    print(f"[linearization {lang}] ->", save(fig, FOLDER, file_name("linearization", lang), png))


def print_reference_numbers():
    """Solver page: the cap a <= 3 a_lin of direct linearization, and its cost in t_f."""
    s = np.linspace(0.0, 1.0, 201)
    a_ra = np.asarray(solve_topp2(s))
    t_ra, _ = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
    print(f"[reference] 200 intervals, TOPP2-RA t_f = {t_ra:.3f} s")
    robot = make_robot(s, jerk=True)
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    for scale in (1.0, 0.1):
        a_lin = scale * a_ra
        problem = copp.solver.topp3_socp.Problem(
            robot.constraints, a_lin, idx_s_start=0, a_boundary=(0.0, 0.0), b_boundary=(0.0, 0.0)
        )
        profile = copp.solver.topp3_socp.solve(problem, options)
        a = np.asarray(profile.a)
        t_f, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        inner = slice(2, -2)
        print(f"  a_lin = {scale:g} * a_RA: first TOPP3-SOCP t_f = {t_f:.3f} s,"
              f" max a/a_lin = {np.max(a[inner] / a_lin[inner]):.3f}")


def main():
    png = "--png" in sys.argv
    use_style("copp-formulation")
    figure_third_order_profile(png)
    figure_between_grid(png)
    figure_linearization(png)
    print_reference_numbers()


if __name__ == "__main__":
    main()
