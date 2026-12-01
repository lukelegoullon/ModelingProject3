from mesa import Agent, Model
from mesa.experimental.continuous_space import(ContinuousSpace, ContinuousSpaceAgent)
import random
import driver
import numpy as np
import math
from mesa.datacollection import DataCollector
from collections import deque

LANE_WIDTH = 3.6576  # meters, ~12 ft

class TrafficModel(Model):
    """A traffic model with some number of agents given in the init."""
    def __init__(self, 
                 length=1000, 
                 num_lanes=1,
                 num_drivers=1, 
                 t_step=0.1, 
                 rng=None,
                 behavior_mix=None #for testing single types of drivers
                 #Agents):
        ):
        if rng is None:
            rng = int(np.random.SeedSequence().entropy % (2**32))
        self.seed_used = rng
        super().__init__(rng=rng)

        # Note I can seed the RNG in continuous space to make the models more reproducible.
        self.n_lanes = num_lanes
        self.n_drivers = num_drivers
        self.time_step = t_step
        self.length = length
        self.width = num_lanes * LANE_WIDTH #add a .5 meter on each side? +1?
        self.sim_time = 0.0
        self.n_collisions = 0
        self.collision_pairs = set()
        self.first_collision_time = None
        self.collisions_by_behavior = {"DANGEROUS": 0, "AVERAGE": 0, "CAUTIOUS": 0}

        # Note I can seed the RNG in continuous space to make the models more reproducible. 
        self.space = ContinuousSpace(
            dimensions=[[0, self.length], [0, self.width]],
            torus = True,
            random = self.rng,
            n_agents = num_drivers
        )

        car_len, car_w, min_gap = 4.5, 1.8, 2.0
        per_lane = math.ceil(num_drivers / num_lanes)
        spacing = length / per_lane
        min_spacing = car_len + min_gap
        if spacing < min_spacing:
            raise ValueError(f"Too many drivers: {per_lane}/lane needs >= {per_lane*min_spacing:.0f} m of road")

        pool = [driver.DANGEROUS, driver.AVERAGE, driver.CAUTIOUS]
        mix = behavior_mix or {}
        weights = [mix.get(p.name, 1.0) for p in pool]
        for i in range(num_drivers):
            lane, slot = i % num_lanes, i // num_lanes
            jitter = self.rng.uniform(-1, 1) * (spacing - min_spacing) / 4
            x = (slot * spacing + jitter) % length
            y = (lane + 0.5) * LANE_WIDTH
            b = self.random.choices(pool, weights=weights)[0]
            # Start at a speed that fits the gap (v ~ (gap - s0) / T) to avoid t=0 crashes
            lead_gap = spacing - car_len
            v0 = min(b.desired_speed, max(0.0, (lead_gap - b.dist_threshold) / b.headway))
            driver.Driver(self, behavior_type=b,
                        init_speed=v0,
                        init_lane_num=lane, travel_direction=1,
                        init_pos=np.array([x, y]), length=car_len, width=car_w)

        #seed agents onto road using the above random positions
        # driver.Driver.create_agents(
        #     self,
        #     init_speed = 80.4672, #50 mph = 80.4672 kmh
        #     init_pos = used_positions,
        #     travel_direction = 1, #always right? use 1 for right and 0 for left?
        #     length = 4.5, #length and width of cars right?
        #     width = 1.8, 
        #     init_accel = 0,
        #     behavior=self.random.choices(
        #         [driver.DANGEROUS, driver.AVERAGE, driver.CAUTIOUS],
        #         k=num_drivers),
        #     )
        BEHAVIOR_NAMES = ["DANGEROUS", "AVERAGE", "CAUTIOUS"]
        GAP_CAP, TTC_CAP = 100.0, 20.0     # cap inf so plots stay readable

        def _active(m):
            return [a for a in m.agents if not a.collided]

        def _min_capped(vals, cap):
            return float(min(vals + [cap]))

        def _time_gaps(m):
            return [a.gap / a.velo for a in _active(m) if a.velo > 1.0 and np.isfinite(a.gap)]

        def _speed_of(m, name):
            v = [a.velo for a in m.agents if a.behavior.name == name]
            return float(np.mean(v)) if v else np.nan

        by_behavior = {f"speed_{n}": (lambda m, n=n: _speed_of(m, n)) for n in BEHAVIOR_NAMES}

        self.datacollector = DataCollector(
            agent_reporters={
                "x": lambda a: float(a.position[0]),
                "lane": lambda a: int(a.position[1] // LANE_WIDTH),
                "speed": "velo", "accel": "accel", "gap": "gap", "ttc": "ttc",
                "reaction_time": "reaction_time", "collided": "collided",
                "behavior": lambda a: a.behavior.name,
            },
            model_reporters={
                "n_vehicles": lambda m: len(m.agents),
                "mean_speed": lambda m: float(np.mean([a.velo for a in m.agents])),
                "speed_std": lambda m: float(np.std([a.velo for a in m.agents])),
                "min_speed": lambda m: float(min(a.velo for a in m.agents)),
                # Collisions
                "n_collisions": lambda m: m.n_collisions,
                "n_collided_cars": lambda m: sum(a.collided for a in m.agents),
                # Traffic flow
                "density_veh_km": lambda m: 1000 * len(m.agents) / (m.length * m.n_lanes),
                "flow_veh_hr": lambda m: 3600 * float(np.mean([a.velo for a in m.agents]))
                                        * len(m.agents) / (m.length * m.n_lanes),
                # Safety (collided cars excluded: their gap/ttc are stale)
                "min_gap": lambda m: _min_capped([a.gap for a in _active(m)], GAP_CAP),
                "min_ttc": lambda m: _min_capped([a.ttc for a in _active(m)], TTC_CAP),
                "mean_time_gap": lambda m: float(np.mean(_time_gaps(m))) if _time_gaps(m) else np.nan,
                "n_hard_braking": lambda m: sum(a.accel < -driver.HARD_BRAKE for a in _active(m)),
                **by_behavior,
            },
        )
        self.history = deque(maxlen=1500)   # (time, x positions, speeds)
        self._record_history()
        self.datacollector.collect(self) #collect data after init for initial positions

    def _record_history(self):
        xs = np.array([a.position[0] for a in self.agents])
        vs = np.array([a.velo for a in self.agents])
        self.history.append((self.sim_time, xs, vs))

    #MINIMUM SCOPE TEST
    def step(self):
        self.agents.do("update_state")   # phase 1: everyone perceives + computes accel
        self.agents.do("move")           # phase 2: everyone integrates
        self.sim_time += self.time_step
        self._record_history()
        self.datacollector.collect(self)
        
    # Continuous spaces give us a lot of functions for free -- calculate distances, add, remove agents, difference vector, get agents in radius, etc. Look at documention:
    # https://mesa.readthedocs.io/stable/_modules/experimental/continuous_space/continuous_space.html