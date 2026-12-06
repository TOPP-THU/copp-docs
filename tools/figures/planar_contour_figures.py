"""Generate the figures of the example page ``docs/examples/planar-contour.zh.md``.

The script runs the same Python program as the page (five-lobe contour, axis
limits, feed limit with a slow zone, TOPP2-RA then TOPP3-SOCP) and writes SVG
figures to ``docs/assets/images/examples/planar-contour/``, each in English
(``name.svg``) and Chinese (``name.zh.svg``). It also prints the numbers quoted
on the page, so the text and the figures come from one run.

Requirements (not needed to build the site)::

    python -m pip install "copp-py==0.2.3" numpy matplotlib sympy

Run from the repository root::

    python tools/figures/planar_contour_figures.py [--png]
"""

from __future__ import annotations

import sys
import time

import numpy as np
import sympy as sp

import copp_py as copp

from figure_style import (
    AQUA,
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
    time_derivatives,
    use_style,
)

FOLDER = "examples/planar-contour"
LANGUAGES = ("zh", "en")

# ---------------------------------------------------------------------------
# The example (kept identical to the Python tab of the page)
# ---------------------------------------------------------------------------
RADIUS, EPS, LOBES = 40.0, 0.25, 5
DIM, NUM_S = 2, 1001
VEL_MAX = np.array([120.0, 120.0])
ACC_MAX = np.array([1500.0, 1500.0])
JERK_MAX = np.array([30000.0, 30000.0])
FEED, FEED_SLOW = 150.0, 50.0
SLOW_ZONE = (0.55, 0.70)
DT = 1.0e-3
ACTIVE = 0.98  # a constraint counts as active above this fraction of its limit

TEXT = {
    "zh": {
        "zone_band": f"限速区 {FEED_SLOW:g} mm/s",
        "start": "起点 / 终点\n$s=0,\\ 1$",
        "zone_note": f"限速区 $s\\in[{SLOW_ZONE[0]:g},\\ {SLOW_ZONE[1]:g}]$\n"
                     f"进给速度 $\\leq {FEED_SLOW:g}$ mm/s",
        "x": r"$x\ (\mathrm{mm})$",
        "y": r"$y\ (\mathrm{mm})$",
        "contour_title": "五瓣轮廓与限速区",
        "feed_limit": "进给速度上限 $F(s)$",
        "topp2": "二阶 TOPP2-RA",
        "topp3": "三阶 TOPP3-SOCP",
        "feed_y": r"进给速度 $\|\dot{\boldsymbol{q}}\|\ (\mathrm{mm/s})$",
        "feed_title": "进给速度：限速区内保持 50 mm/s，限速区外多由各轴约束限制",
        "feed": "进给速度",
        "vel": "轴速度",
        "acc": "轴加速度",
        "jerk": "轴加加速度",
        "active_title": f"三阶轨迹上起作用的约束（达到上限的 {ACTIVE:.0%} 以上）",
        "s": "路径参数 $s$",
    },
    "en": {
        "zone_band": f"speed-limit zone {FEED_SLOW:g} mm/s",
        "start": "start / end\n$s=0,\\ 1$",
        "zone_note": f"speed-limit zone $s\\in[{SLOW_ZONE[0]:g},\\ {SLOW_ZONE[1]:g}]$\n"
                     f"feedrate $\\leq {FEED_SLOW:g}$ mm/s",
        "x": r"$x\ (\mathrm{mm})$",
        "y": r"$y\ (\mathrm{mm})$",
        "contour_title": "Five-lobe contour and speed-limit zone",
        "feed_limit": "feedrate limit $F(s)$",
        "topp2": "TOPP2-RA",
        "topp3": "TOPP3-SOCP",
        "feed_y": r"feedrate $\|\dot{\boldsymbol{q}}\|\ (\mathrm{mm/s})$",
        "feed_title": "Feedrate: 50 mm/s in the zone, mostly axis-limited outside",
        "feed": "feedrate",
        "vel": "axis velocity",
        "acc": "axis acceleration",
        "jerk": "axis jerk",
        "active_title": f"Active constraints on the third-order trajectory (above {ACTIVE:.0%} of the limit)",
        "s": "path parameter $s$",
    },
}


def file_name(name: str, lang: str) -> str:
    """English is the default language of the site: its figure has no suffix."""
    return name if lang == "en" else f"{name}.{lang}"


def build_path():
    u = sp.symbols("s")
    theta = 2 * sp.pi * u
    r = RADIUS * (1 + EPS * sp.cos(LOBES * theta))
    return copp.Path.from_sympy([r * sp.cos(theta), r * sp.sin(theta)], symbol=u)


def solve(num_s: int = NUM_S, num_iterations: int = 2):
    path = build_path()
    s = np.arange(num_s) / (num_s - 1)
    robot = copp.Robot(DIM, capacity=num_s)
    robot.append_s(s)
    robot.set_q_from_path_3rd(path, 0, num_s)
    robot.add_velocity_limits(VEL_MAX, -VEL_MAX, start_idx_s=0, length=num_s)
    robot.add_acceleration_limits(ACC_MAX, -ACC_MAX, start_idx_s=0, length=num_s)

    slow = (s >= SLOW_ZONE[0]) & (s <= SLOW_ZONE[1])
    feed_max = np.where(slow, FEED_SLOW, FEED)
    dq = path.evaluate_up_to_2nd(s).dq
    dq_norm2 = np.sum(dq**2, axis=1)
    robot.constraints.add_constraint_1st((feed_max**2 / dq_norm2)[:, None], 0)

    t0 = time.perf_counter()
    problem = copp.solver.topp2_ra.Problem(
        robot.constraints, idx_s_interval=(0, num_s - 1), a_boundary=(0.0, 0.0)
    )
    a_ra = copp.solver.topp2_ra.solve(problem, copp.solver.topp2_ra.Options())
    topp2_ms = 1e3 * (time.perf_counter() - t0)
    t_final2, t_s2 = copp.interpolation.s_to_t_topp2(s, a_ra, 0.0)
    s_t2 = copp.interpolation.t_to_s_topp2_uniform(s, a_ra, t_s2, DT, t0=0.0, include_final=True)

    robot.add_jerk_limits(JERK_MAX, -JERK_MAX, start_idx_s=0, length=num_s)
    options = copp.solver.topp3_socp.Options(allow_almost_solved=True)
    profile = None
    history = []
    for _ in range(num_iterations):
        kwargs = {} if profile is None else {"b_linearization": profile.b}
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
        seconds = time.perf_counter() - t0
        t_f, _ = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
        history.append((t_f, seconds))
    t_final3, t_s3 = copp.interpolation.s_to_t_topp3(s, profile, 0.0)
    s_t3 = copp.interpolation.t_to_s_topp3_uniform(s, profile, t_s3, DT, t0=0.0, include_final=True)

    return {
        "path": path,
        "s": s,
        "slow": slow,
        "feed_max": feed_max,
        "dq_norm2": dq_norm2,
        "a_ra": a_ra,
        "topp2_ms": topp2_ms,
        "t_final2": t_final2,
        "s_t2": s_t2,
        "exceed2": robot.constraints.exceed_topp2(a_ra),
        "profile": profile,
        "history": history,
        "t_final3": t_final3,
        "s_t3": s_t3,
        "exceed3": robot.constraints.exceed_topp3(profile),
    }


def sampled_ratios(path, s_t):
    """Feed and axis velocity/acceleration/jerk on the 1 ms grid, relative to their limits.

    Derivatives come from central differences of q(t_i); each value is mapped
    back to the path parameter of the sample it is centred on.
    """
    q_t = path.evaluate_q(s_t).q
    (iv, v), (ia, acc), (ij, jerk) = time_derivatives(q_t, DT)
    feed = np.linalg.norm(v, axis=1)
    slow = (s_t[iv] >= SLOW_ZONE[0]) & (s_t[iv] <= SLOW_ZONE[1])
    feed_limit = np.where(slow, FEED_SLOW, FEED)
    return {
        "feed": (s_t[iv], feed, feed_limit),
        "vel": (s_t[iv], np.max(np.abs(v) / VEL_MAX, axis=1)),
        "acc": (s_t[ia], np.max(np.abs(acc) / ACC_MAX, axis=1)),
        "jerk": (s_t[ij], np.max(np.abs(jerk) / JERK_MAX, axis=1)),
    }


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------
def shade_slow_zone(ax, lang, label: bool = False):
    ax.axvspan(*SLOW_ZONE, color=BAND, zorder=0, linewidth=0)
    if label:
        ax.annotate(
            TEXT[lang]["zone_band"],
            (0.5 * sum(SLOW_ZONE), 1.0),
            xycoords=("data", "axes fraction"),
            xytext=(0, -2),
            textcoords="offset points",
            ha="center",
            va="top",
            color=ORANGE,
            fontsize=8.5,
        )


def figure_contour(data, lang):
    text = TEXT[lang]
    path, s, slow = data["path"], data["s"], data["slow"]
    q = path.evaluate_q(s).q
    fig, ax = plt.subplots(figsize=(4.6, 4.4))
    ax.plot(q[:, 0], q[:, 1], color=BLUE, zorder=2)
    ax.plot(q[slow, 0], q[slow, 1], color=ORANGE, linewidth=4.0, zorder=3, solid_capstyle="butt")
    ax.scatter([q[0, 0]], [q[0, 1]], s=36, color=INK, zorder=4)
    ax.annotate(text["start"], (q[0, 0], q[0, 1]), xytext=(8, 0),
                textcoords="offset points", ha="left", va="center", color=INK, fontsize=8.5)
    # direction of travel
    k = 90
    ax.annotate("", xy=(q[k + 6, 0], q[k + 6, 1]), xytext=(q[k, 0], q[k, 1]),
                arrowprops={"arrowstyle": "-|>", "color": BLUE, "lw": 1.5, "mutation_scale": 12})
    k_mid = int(np.flatnonzero(slow).mean())
    ax.annotate(
        text["zone_note"],
        (q[k_mid, 0], q[k_mid, 1]),
        xytext=(22, -40),
        textcoords="offset points",
        color=ORANGE,
        fontsize=8.5,
        arrowprops={"arrowstyle": "-", "color": ORANGE, "lw": 0.8},
    )
    for sv in (0.25, 0.5, 0.75):
        kk = int(round(sv * (len(s) - 1)))
        ax.scatter([q[kk, 0]], [q[kk, 1]], s=10, color=INK_2, zorder=4)
        ax.annotate(f"$s={sv:g}$", (q[kk, 0], q[kk, 1]), xytext=(5, 4), textcoords="offset points",
                    color=INK_2, fontsize=8)
    ax.set_aspect("equal")
    ax.set_xlim(-55, 78)
    ax.set_xlabel(text["x"])
    ax.set_ylabel(text["y"])
    ax.set_title(text["contour_title"], loc="left")
    style_axes(ax)
    fig.tight_layout()
    return fig


def figure_feed(data, lang):
    text = TEXT[lang]
    path = data["path"]
    r2 = sampled_ratios(path, data["s_t2"])
    r3 = sampled_ratios(path, data["s_t3"])

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 5.0), sharex=True,
                                   gridspec_kw={"height_ratios": [2.4, 1.0]})
    # feed
    shade_slow_zone(ax1, lang, label=True)
    s_lim, _, lim = r3["feed"]
    ax1.plot(s_lim, lim, color=LIMIT, linewidth=1.0, zorder=1)
    ax1.annotate(text["feed_limit"], (0.30, FEED), xytext=(0, 3), textcoords="offset points",
                 color=INK_2, fontsize=8, va="bottom")
    s2, f2, _ = r2["feed"]
    s3, f3, _ = r3["feed"]
    ax1.plot(s2, f2, color=REFERENCE, label=text["topp2"], zorder=2)
    ax1.plot(s3, f3, color=BLUE, label=text["topp3"], zorder=3)
    ax1.set_ylim(0, 175)
    ax1.set_ylabel(text["feed_y"])
    ax1.legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, borderaxespad=0.2)
    ax1.set_title(text["feed_title"], loc="left")

    # which constraint is active along the third-order trajectory
    shade_slow_zone(ax2, lang)
    rows = (
        (text["feed"], r3["feed"][0], r3["feed"][1] / r3["feed"][2], INK),
        (text["vel"], *r3["vel"], BLUE),
        (text["acc"], *r3["acc"], ORANGE),
        (text["jerk"], *r3["jerk"], AQUA),
    )
    for row, (label, ss, ratio, color) in enumerate(rows):
        y = len(rows) - 1 - row
        ax2.fill_between(ss, y - 0.32, y + 0.32, where=ratio >= ACTIVE, color=color,
                         linewidth=0, step="mid", zorder=2)
    ax2.set_yticks(range(len(rows)), [r[0] for r in rows][::-1])
    ax2.set_ylim(-0.6, len(rows) - 0.4)
    ax2.grid(axis="y", visible=False)
    ax2.set_title(text["active_title"], loc="left")
    ax2.set_xlabel(text["s"])
    ax2.set_xlim(0.0, 1.0)
    for ax in (ax1, ax2):
        style_axes(ax)
    fig.tight_layout(h_pad=1.2)
    return fig


def main() -> None:
    png = "--png" in sys.argv
    use_style("copp-planar-contour")
    data = solve()
    print(f"copp {copp.version()}")
    print(f"path length = {np.sum(np.sqrt(data['dq_norm2'][:-1]) * np.diff(data['s'])):.1f} mm")
    print(f"TOPP2-RA: t_f = {data['t_final2']:.6f} s, {data['topp2_ms']:.2f} ms, exceed = {data['exceed2']}")
    for k, (t_f, sec) in enumerate(data["history"], start=1):
        print(f"TOPP3-SOCP iteration {k}: t_f = {t_f:.6f} s, {sec:.3f} s")
    print(f"TOPP3: {len(data['s_t3'])} samples, exceed = {data['exceed3']}")
    feed = np.sqrt(data["dq_norm2"] * np.maximum(data["profile"].a, 0.0))
    print(f"feed at stations: max {feed.max():.4f}, slow zone {feed[data['slow']].max():.4f}")
    r3 = sampled_ratios(data["path"], data["s_t3"])
    s3, f3, lim = r3["feed"]
    print(f"1 ms grid: max feed/limit = {np.max(f3 / lim):.6f}, "
          f"max vel ratio = {r3['vel'][1].max():.4f}, acc = {r3['acc'][1].max():.4f}, jerk = {r3['jerk'][1].max():.4f}")
    slow3 = (s3 >= SLOW_ZONE[0]) & (s3 <= SLOW_ZONE[1])
    print(f"1 ms grid: max feed in slow zone = {f3[slow3].max():.3f} mm/s")
    last_fast = np.flatnonzero((s3 < SLOW_ZONE[0]) & (f3 > FEED_SLOW * 1.01))[-1]
    print(f"feed falls below {FEED_SLOW * 1.01:g} mm/s at s = {s3[last_fast]:.4f}")
    active = {key: np.mean(r3[key][1] >= ACTIVE) for key in ("vel", "acc", "jerk")}
    active["feed"] = np.mean(f3 / lim >= ACTIVE)
    print("fraction of samples with each constraint active:", {k: round(v, 3) for k, v in active.items()})
    any_active = np.zeros(len(s3), bool)
    for key in ("vel", "acc"):
        any_active |= np.interp(s3, r3[key][0], r3[key][1]) >= ACTIVE
    any_active |= np.interp(s3, r3["jerk"][0], r3["jerk"][1]) >= ACTIVE
    any_active |= f3 / lim >= ACTIVE
    print(f"fraction of samples with at least one active constraint: {np.mean(any_active):.3f}")
    if "--grid" in sys.argv:
        for num_s in (501, 2001):
            d = solve(num_s)
            print(f"N+1 = {num_s}: TOPP2 {d['t_final2']:.4f} s, TOPP3 {d['t_final3']:.4f} s")
    for lang in LANGUAGES:
        for name, fig in (("contour", figure_contour(data, lang)), ("feed", figure_feed(data, lang))):
            out = save(fig, FOLDER, file_name(name, lang), png)
            print(f"wrote {out.name}")


if __name__ == "__main__":
    main()
