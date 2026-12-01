import math

import numpy as np
import solara
from matplotlib import colormaps
from matplotlib.cm import ScalarMappable
from matplotlib.colors import Normalize
from matplotlib.figure import Figure  # NOT pyplot: pyplot leaks figures in a server
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle, Patch
from matplotlib.ticker import FuncFormatter
from mesa.visualization import SolaraViz, make_plot_component
from mesa.visualization.utils import update_counter

from driver import DANGEROUS
from model import TrafficModel, LANE_WIDTH

FOLLOW_WIDTH = 150      # meters visible in the follow-car view
SPACETIME_WINDOW = 120  # seconds of history in the space-time diagram

CMAP = colormaps["RdYlGn"]                       # slow = red, fast = green
NORM = Normalize(vmin=0, vmax=DANGEROUS.desired_speed)

BEHAVIOR_EDGE = {"DANGEROUS": "red", "AVERAGE": "black", "CAUTIOUS": "blue"}

DEFAULTS = {"length": 500, "num_lanes": 2, "num_drivers": 30, "t_step": 0.1}


def draw_road(ax, model, xmin, xmax, min_car_len=0.0, label_ids=False):
    """Asphalt, lane lines, wrap seams and cars.
    Fill = speed. Edge = behavior. Hatched = changing lanes. Black = crashed."""
    road_len, road_w = model.length, model.width
    view = xmax - xmin

    ax.set_facecolor("0.85")
    ax.add_patch(Rectangle((xmin, 0), view, road_w, facecolor="0.25", zorder=0))
    ax.axhline(0, color="white", lw=2, zorder=1)
    ax.axhline(road_w, color="white", lw=2, zorder=1)
    for i in range(1, model.n_lanes):
        ax.axhline(i * LANE_WIDTH, color="white", lw=1.5,
                   linestyle=(0, (8, 8)), zorder=1)

    for k in range(math.ceil(xmin / road_len), math.floor(xmax / road_len) + 1):
        ax.axvline(k * road_len, color="gold", lw=1.5, linestyle=":", zorder=1)

    k_lo = math.floor(xmin / road_len) - 1
    k_hi = math.ceil(xmax / road_len) + 1
    for idx, a in enumerate(model.agents):
        x, y = a.position
        disp_len = max(a.length, min_car_len)
        edge = BEHAVIOR_EDGE.get(a.behavior.name, "gray")
        color = "black" if a.collided else CMAP(NORM(a.velo))
        hatch = "////" if a.switching_lanes else None
        for k in range(k_lo, k_hi + 1):
            cx = x + k * road_len
            if cx + disp_len / 2 < xmin or cx - disp_len / 2 > xmax:
                continue
            ax.add_patch(Rectangle(
                (cx - disp_len / 2, y - a.width / 2), disp_len, a.width,
                facecolor=color, edgecolor=edge, hatch=hatch,
                lw=2 if idx == 0 else 1, zorder=3 if idx == 0 else 2))
            if label_ids and idx == 0:
                ax.text(cx, y, "0", ha="center", va="center", fontsize=8,
                        fontweight="bold", color="white" if a.collided else "black",
                        zorder=4)

    ax.set_xlim(xmin, xmax)
    ax.set_ylim(-0.5, road_w + 0.5)
    ax.set_aspect("auto")
    ax.set_yticks([(i + 0.5) * LANE_WIDTH for i in range(model.n_lanes)])
    ax.set_yticklabels([f"Lane {i}" for i in range(model.n_lanes)])
    ax.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f"{v % road_len:.0f}"))


def _legend(ax):
    handles = [Patch(facecolor="white", edgecolor=c, lw=2, label=n.title())
               for n, c in BEHAVIOR_EDGE.items()]
    handles += [
        Patch(facecolor="white", edgecolor="gray", hatch="////", label="Changing lanes"),
        Patch(facecolor="black", edgecolor="gray", label="Crashed"),
        Line2D([0], [0], color="gold", linestyle=":", label="Wrap point"),
    ]
    ax.legend(handles=handles, loc="upper right", fontsize=8, ncol=6)


def _lane_counts(model):
    counts = [0] * model.n_lanes
    for a in model.agents:
        counts[min(max(a.lane, 0), model.n_lanes - 1)] += 1
    return counts


def FullRoadView(model):
    """Whole ring, fixed camera."""
    update_counter.get()
    fig = Figure(figsize=(12, 1.8 + 0.7 * model.n_lanes))
    ax = fig.subplots()
    draw_road(ax, model, 0.0, float(model.length),
              min_car_len=0.012 * model.length, label_ids=True)
    ax.set_xlabel(f"Position (m), road length = {model.length} m (cars enlarged)")
    ax.set_title(f"t = {model.sim_time:.1f} s | cars per lane {_lane_counts(model)} | "
                 f"lane changes {model.n_lane_changes} | collisions {model.n_collisions}")
    fig.colorbar(ScalarMappable(norm=NORM, cmap=CMAP), ax=ax,
                 pad=0.01, fraction=0.03, label="speed (m/s)")
    _legend(ax)
    return solara.FigureMatplotlib(fig, format="png", bbox_inches="tight")


def FollowView(model):
    """Zoomed window that tracks car 0."""
    update_counter.get()
    agents = list(model.agents)
    center = agents[0].position[0] if agents else model.length / 2
    fig = Figure(figsize=(12, 1.8 + 0.7 * model.n_lanes))
    ax = fig.subplots()
    draw_road(ax, model, center - FOLLOW_WIDTH / 2, center + FOLLOW_WIDTH / 2,
              label_ids=True)
    ax.set_xlabel("Position (m), centered on car 0")
    if agents:
        a0 = agents[0]
        state = ("crashed" if a0.collided
                 else "changing lanes" if a0.switching_lanes else f"lane {a0.lane}")
        ax.set_title(f"Car 0 ({a0.behavior.name.title()}, {state}): "
                     f"{a0.velo:.1f} m/s, gap {a0.gap:.1f} m")
    fig.colorbar(ScalarMappable(norm=NORM, cmap=CMAP), ax=ax,
                 pad=0.01, fraction=0.03, label="speed (m/s)")
    return solara.FigureMatplotlib(fig, format="png", bbox_inches="tight")


def SpaceTimeView(model):
    """Position vs time, one panel per lane, colored by speed."""
    update_counter.get()
    n = model.n_lanes
    fig = Figure(figsize=(12, 1.6 + 2.0 * n))
    axes = fig.subplots(n, 1, sharex=True, squeeze=False)[:, 0]

    hist = list(model.history)
    t_now = hist[-1][0]
    if len(hist) > 1:
        hist = [h for h in hist if h[0] >= t_now - SPACETIME_WINDOW]
        hist = hist[::max(1, len(hist) // 400)]      # thin out for speed
        ts = np.concatenate([np.full(len(x), t) for t, x, _, _ in hist])
        xs = np.concatenate([h[1] for h in hist])
        ys = np.concatenate([h[2] for h in hist])
        vs = np.concatenate([h[3] for h in hist])
        lanes = np.clip((ys // LANE_WIDTH).astype(int), 0, n - 1)
        for i, ax in enumerate(axes):
            sel = lanes == i
            ax.scatter(ts[sel], xs[sel], c=vs[sel], s=4, cmap=CMAP, norm=NORM,
                       linewidths=0)
        axes[-1].set_xlim(max(0, t_now - SPACETIME_WINDOW), max(t_now, 1))

    for i, ax in enumerate(axes):
        ax.set_ylim(0, model.length)
        ax.set_ylabel(f"Lane {i}\nposition (m)")
    axes[-1].set_xlabel("Time (s)")
    axes[0].set_title("Space-time diagram by lane (red bands = slow traffic)")
    fig.colorbar(ScalarMappable(norm=NORM, cmap=CMAP), ax=list(axes),
                 pad=0.01, fraction=0.03, label="speed (m/s)")
    return solara.FigureMatplotlib(fig, format="png", bbox_inches="tight")


model_params = {
    "rng": 42,
    "length": {"type": "SliderInt", "value": DEFAULTS["length"], "min": 100, "max": 1000, "step": 100, "label": "Road length (m)"},
    "num_lanes": {"type": "SliderInt", "value": DEFAULTS["num_lanes"], "min": 1, "max": 3, "step": 1, "label": "Num Lanes"},
    "num_drivers": {"type": "SliderInt", "value": DEFAULTS["num_drivers"], "min": 1, "max": 100, "step": 1, "label": "Num Drivers (total)"},
    "t_step": {"type": "SliderFloat", "value": DEFAULTS["t_step"], "min": 0.01, "max": 1.0, "step": 0.01, "label": "Time Step (s)"},
}

traffic_model = TrafficModel(rng=42, **DEFAULTS)

SpeedPlot = make_plot_component({"mean_speed": "black",
                                 "speed_DANGEROUS": "tab:red",
                                 "speed_AVERAGE": "tab:blue",
                                 "speed_CAUTIOUS": "tab:green"})
CollisionPlot = make_plot_component({"n_collisions": "tab:red"})
LaneChangePlot = make_plot_component({"n_lane_changes": "tab:purple"})
MinTTCPlot = make_plot_component({"min_ttc": "tab:pink"})

page = SolaraViz(
    traffic_model,
    components=[FullRoadView, FollowView, SpaceTimeView,
                SpeedPlot, CollisionPlot, LaneChangePlot, MinTTCPlot],
    model_params=model_params,
    name="Ring-road with passing",
    play_interval=100,
)
page