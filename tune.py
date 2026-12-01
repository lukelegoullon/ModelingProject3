import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from model import TrafficModel

LENGTH, SECONDS, WARMUP, SEEDS = 1000, 120, 40, 1
MIXES = {
    "Cautious":  {"DANGEROUS": 0, "AVERAGE": 0, "CAUTIOUS": 1},
    "Average":   {"DANGEROUS": 0, "AVERAGE": 1, "CAUTIOUS": 0},
    "Dangerous": {"DANGEROUS": 1, "AVERAGE": 0, "CAUTIOUS": 0},
    "Mixed":     None,
}

def run(n, mix, seed):
    m = TrafficModel(length=LENGTH, num_drivers=n, rng=seed, behavior_mix=mix)
    for _ in range(int(SECONDS / m.time_step)):
        m.step()
        if m.n_collisions:
            break
    df = m.datacollector.get_model_vars_dataframe()
    steady = df.iloc[int(WARMUP / m.time_step):]
    ok = len(steady) > 0
    return dict(n=n, density=1000 * n / LENGTH,
                flow=steady.flow_veh_hr.mean() if ok else np.nan,
                speed=steady.mean_speed.mean() if ok else np.nan,
                crashed=m.n_collisions > 0, t_first=m.first_collision_time,
                hard_brake_s=df.n_hard_braking.sum() * m.time_step,
                **{f"rear_{k}": v for k, v in m.collisions_by_behavior.items()})
rows = []
for name, mix in MIXES.items():
    for n in range(5, 100, 10):
        for s in range(SEEDS):
            print(f"{name}, n={n}, seed={s}", flush=True)
            rows.append(dict(mix=name, seed=s, **run(n, mix, s)))
df = pd.DataFrame(rows)
g = df.groupby(["mix", "n"]).agg(density=("density", "first"), flow=("flow", "mean"),
                                 speed=("speed", "mean"), crash_rate=("crashed", "mean")).reset_index()

fig, axs = plt.subplots(1, 3, figsize=(15, 4))
for name, sub in g.groupby("mix"):
    axs[0].plot(sub.density, sub.flow, "o-", label=name)
    axs[1].plot(sub.density, sub.speed, "o-", label=name)
    axs[2].plot(sub.density, sub.crash_rate, "o-", label=name)
for ax, yl in zip(axs, ["Flow (veh/h/lane)", "Mean speed (m/s)", "Fraction of runs with a crash"]):
    ax.set_xlabel("Density (veh/km/lane)"); ax.set_ylabel(yl); ax.legend()
axs[0].set_title("Fundamental diagram")
plt.tight_layout(); plt.show()