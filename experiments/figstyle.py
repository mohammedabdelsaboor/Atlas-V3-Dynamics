"""One figure style for every graph in results/graphs.

Light background, thin lines, recessive grid and axes, colours taken in a fixed
order, limits drawn as dashed grey reference lines with a text label, plan
dashed and measurement solid so the two never depend on colour alone.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from cycler import cycler  # noqa: E402

from common import GRAPHS  # noqa: E402

# categorical colours, always used in this order
BLUE, ORANGE, GREEN, YELLOW, PINK, DARK_GREEN, VIOLET, RED = (
    "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
COLORS = [BLUE, ORANGE, GREEN, YELLOW, PINK, DARK_GREEN, VIOLET, RED]
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
BAND = "#f3f3f3"
# sequential blue ramp (light to dark) and the diverging midpoint
BLUE_RAMP = ["#cce3fd", "#9fc9f8", "#6aa9ef", "#3d8be6", "#1f6fd0", "#1656a8", "#0e3d7e"]
NEUTRAL = "#efefef"


def apply():
    plt.rcParams.update({
        "font.size": 9, "axes.titlesize": 9.5, "axes.labelsize": 9,
        "xtick.labelsize": 8.5, "ytick.labelsize": 8.5, "legend.fontsize": 8.5,
        "text.color": INK, "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2,
        "axes.edgecolor": AXIS, "axes.linewidth": 0.8,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "grid.linestyle": "-",
        "axes.axisbelow": True, "axes.titlelocation": "left", "axes.titlepad": 6,
        "axes.prop_cycle": cycler(color=COLORS),
        "lines.linewidth": 1.5, "lines.solid_capstyle": "round",
        "legend.frameon": False, "legend.handlelength": 2.2,
        "figure.dpi": 100, "savefig.dpi": 200, "savefig.bbox": "tight",
        "savefig.facecolor": "white", "figure.facecolor": "white",
        "mathtext.fontset": "dejavusans",
    })


def limit_line(ax, value, label, xpos=0.995, va="bottom", horizontal=True, ypos=0.03,
               side="right"):
    """Dashed grey reference line with a 'name value' label.
    Horizontal: label at axes-fraction xpos, above (va='bottom') or below the line.
    Vertical: label rotated, starting at axes-fraction ypos, on `side` of the line."""
    if horizontal:
        ax.axhline(value, color=INK2, lw=1.1, ls=(0, (4, 3)), zorder=1)
        ax.annotate(label, xy=(xpos, value), xycoords=("axes fraction", "data"),
                    ha="right" if xpos > 0.5 else "left", va=va, fontsize=8, color=INK2,
                    xytext=(0, 2 if va == "bottom" else -2), textcoords="offset points")
    else:
        ax.axvline(value, color=INK2, lw=1.1, ls=(0, (4, 3)), zorder=1)
        ax.annotate(label, xy=(value, ypos), xycoords=("data", "axes fraction"),
                    ha="left" if side == "right" else "right",
                    va="bottom" if ypos < 0.5 else "top", fontsize=8, color=INK2,
                    xytext=(3 if side == "right" else -3, 0), textcoords="offset points",
                    rotation=90)


def phase_bands(axes, spans, label_axis=None):
    """Shade every other phase in light grey; write the phase names on top of
    label_axis (default: the first axis). spans = [(name, t0, t1), ...]."""
    axes = np.atleast_1d(axes)
    for i, (name, t0, t1) in enumerate(spans):
        for ax in axes:
            if i % 2 == 0:
                ax.axvspan(t0, t1, color=BAND, lw=0, zorder=0)
        ax = label_axis if label_axis is not None else axes[0]
        ax.annotate(name, xy=(0.5 * (t0 + t1), 1.0), xycoords=("data", "axes fraction"),
                    ha="center", va="bottom", fontsize=7.5, color=INK2,
                    xytext=(0, 1), textcoords="offset points")


def panel_label(ax, text):
    ax.set_title(text, loc="left", fontsize=9.5, color=INK)


def moving_average(x, n):
    """Centred moving average over n samples (n odd), same length as x."""
    x = np.asarray(x, float)
    k = np.ones(n) / n
    pad = n // 2
    xp = np.pad(x, pad, mode="edge")
    return np.convolve(xp, k, mode="valid")


def save(fig, name):
    os.makedirs(GRAPHS, exist_ok=True)
    path = os.path.join(GRAPHS, name)
    fig.savefig(path)
    plt.close(fig)
    return path
