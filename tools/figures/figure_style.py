"""Shared look of the example-page figures.

Same palette and rcParams as ``quickstart_figures.py``, so every figure of the
site reads as one system. Import this module before creating any figure.
"""

from __future__ import annotations

import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402

IMAGES_DIR = Path(__file__).resolve().parents[2] / "docs" / "assets" / "images"

# Reference palette (validated: blue, orange, aqua; light surface).
SURFACE = "#ffffff"
INK = "#191919"
INK_2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
LIMIT = "#9c9c9c"
BLUE = "#257de0"
ORANGE = "#f47230"
AQUA = "#1baf9c"
REFERENCE = "#9c9c9c"
BAND = "#fdeadf"  # light orange: highlighted path region

LW = 1.5  # 2 px at 96 dpi


def _sans_fonts() -> list[str]:
    """CJK-capable sans fonts available on this machine, then a Latin fallback."""
    available = {font.name for font in font_manager.fontManager.ttflist}
    wanted = ["Microsoft YaHei", "PingFang SC", "Noto Sans CJK SC", "Source Han Sans SC"]
    return [name for name in wanted if name in available] + ["DejaVu Sans"]


def use_style(hashsalt: str) -> None:
    plt.rcParams.update(
        {
            "font.family": _sans_fonts(),
            "mathtext.fontset": "cm",
            "axes.unicode_minus": False,
            "svg.fonttype": "path",
            "svg.hashsalt": hashsalt,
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


def style_axes(ax) -> None:
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.tick_params(length=0)
    ax.set_axisbelow(True)


def time_derivatives(q_t: np.ndarray, dt: float):
    """Central finite-difference velocity, acceleration and jerk of sampled positions.

    ``q_t`` has shape ``(samples, dim)``. Returns ``(index, v)``, ``(index, acc)``
    and ``(index, jerk)``, where ``index`` holds the sample index each value is
    centred on.
    """
    v = (q_t[2:] - q_t[:-2]) / (2.0 * dt)
    acc = (q_t[2:] - 2.0 * q_t[1:-1] + q_t[:-2]) / dt**2
    jerk = (q_t[4:] - 2.0 * q_t[3:-1] + 2.0 * q_t[1:-3] - q_t[:-4]) / (2.0 * dt**3)
    idx = np.arange(len(q_t))
    return (idx[1:-1], v), (idx[1:-1], acc), (idx[2:-2], jerk)


def save(fig, folder: str, name: str, png: bool = False) -> Path:
    out_dir = IMAGES_DIR / folder
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"{name}.svg"
    fig.savefig(out, format="svg", metadata={"Date": None})
    if png:  # review copy for the author, kept out of the site
        review_dir = Path(tempfile.gettempdir()) / "copp-figures" / folder
        review_dir.mkdir(parents=True, exist_ok=True)
        fig.savefig(review_dir / f"{name}.png", dpi=110)
    plt.close(fig)
    return out
