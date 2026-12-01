import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from model import TrafficModel

LENGTH, SECONDS, WARMUP, SEEDS = 1000, 120, 40, 1
LANE_COUNTS = [1, 2, 3]                  # one row of plots per entry
PER_LANE_CARS = range(5, 100, 65)        # KNOB: cars per lane (density sweep)
MIXES = {
    "Cautious":  {"DANGEROUS": 0, "AVERAGE": 0, "CAUTIOUS": 1},
    "Average":   {"DANGEROUS": 0, "AVERAGE": 1, "CAUTIOUS": 0},
    "Dangerous": {"DANGEROUS": 1, "AVERAGE": 0, "CAUTIOUS": 0},
    "Mixed":     None,
}

def run(lanes, per_lane, mix, seed):
    n = per_lane * lanes                 # total cars, so density per lane matches across rows
    m = TrafficModel(length=LENGTH, num_lanes=lanes, num_drivers=n,
                     rng=seed, behavior_mix=mix)
    for _ in range(int(SECONDS / m.time_step)):
        m.step()
        if m.n_collisions:
            break
    df = m.datacollector.get_model_vars_dataframe()
    steady = df.iloc[int(WARMUP / m.time_step):]
    ok = len(steady) > 0
    return dict(lanes=lanes, n=n, density=1000 * per_lane / LENGTH,   # veh/km/lane
                flow=steady.flow_veh_hr.mean() if ok else np.nan,
                speed=steady.mean_speed.mean() if ok else np.nan,
                crashed=m.n_collisions > 0, t_first=m.first_collision_time,
                hard_brake_s=df.n_hard_braking.sum() * m.time_step,
                **{f"rear_{k}": v for k, v in m.collisions_by_behavior.items()})

rows = []
for lanes in LANE_COUNTS:
    for name, mix in MIXES.items():
        for per_lane in PER_LANE_CARS:
            for s in range(SEEDS):
                print(f"lanes={lanes}, {name}, cars/lane={per_lane}, seed={s}", flush=True)
                rows.append(dict(mix=name, seed=s, **run(lanes, per_lane, mix, s))) #HERE CAN ADJUST THE DENSITY
df = pd.DataFrame(rows)
g = (df.groupby(["lanes", "mix", "n"])
       .agg(density=("density", "first"), flow=("flow", "mean"),
            speed=("speed", "mean"), crash_rate=("crashed", "mean"))
       .reset_index())

ylabels = ["Flow (veh/h/lane)", "Mean speed (m/s)", "Fraction of runs with a crash"]
fig, axs = plt.subplots(len(LANE_COUNTS), 3, figsize=(15, 4 * len(LANE_COUNTS)),
                        sharex=True, sharey="col", squeeze=False)
for r, lanes in enumerate(LANE_COUNTS):
    for name, sub in g[g.lanes == lanes].groupby("mix"):
        sub = sub.sort_values("density")
        axs[r, 0].plot(sub.density, sub.flow, "o-", label=name)
        axs[r, 1].plot(sub.density, sub.speed, "o-", label=name)
        axs[r, 2].plot(sub.density, sub.crash_rate, "o-", label=name)
    axs[r, 0].set_title(f"{lanes} lane{'s' if lanes > 1 else ''}: fundamental diagram")
    for c in range(3):
        axs[r, c].set_ylabel(ylabels[c])
        if r == len(LANE_COUNTS) - 1:
            axs[r, c].set_xlabel("Density (veh/km/lane)")
axs[0, 0].legend()
plt.tight_layout(); plt.show()