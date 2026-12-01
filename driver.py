from mesa import Agent, Model
from mesa.experimental.continuous_space import(ContinuousSpace, ContinuousSpaceAgent)
from dataclasses import dataclass
import numpy as np
import math

# Change this value -- we may want to go to SI units m/s 
MPH = 0.44704
SPEED_LIMIT = 60 * MPH      
HARD_BRAKE = 4.0            # m/s^2: threshold for a "hard braking" event (for tracking/plotting)

DUMMY_BRAKE = -1
# Rule of thumb for a safe_tailgating distance is 3 seconds of distance
# Update this, shuld change based on speed
# SAFE_TAILGATE = 3 * SPEED_LIMIT

# For non threatening braking and acceleration, we will have instant driver reactions. 
BRAKE_TRIGGER = 0.1

LANE_WIDTH = 3.6576

## Braking class
class Braking: 
    def __init__(self, init_time):

        # Once a decision to brake is made, we start tracking braking times and corresponding brake amounts.
        self.react_times = []
        self.brake_amts = []
        self.act_times = []

        # The time where the braking was initialized
        self.init_time = init_time

        # Starting lane - for now always 1
        self.init_lane = 1

# Data class is a simplified class meant to hold data -- automatically generates an init()
# Current parameters to define driving 
@dataclass
class Behavior:
    name: str
    desired_speed: float
    dist_threshold: float     
    reaction_time_max: float
    reaction_time_min: float
    ttc_crit: float
    ttc_sensitivity: float
    tailgating_dist_coeff: float
    pass_aggro_score: float
    max_accel: float
    max_brake: float
    brake_coeff: float   
    startup_time: float

    @property
    def headway(self):
        # AVERAGE 1.5 s, CAUTIOUS 2.25 s, DANGEROUS 0.6 s
        return self.tailgating_dist_coeff / 3 * 1.5

# Average driving reaction time in real-world conditions is about 1-1.5 seconds, with median around 0.6 for pure natural reflexes and 1-1.5 when taking into account perception + decision + motor
# FUTURE WORK: I bet that reaction time changes based on the threat, like if the person slams on their breaks right in front of you, reaction time decreases from normal conditions. 
# I think we can have a more sophisticated model of reaction time -- for now I will arbitrarily put values

AVERAGE = Behavior(
    "AVERAGE",
    SPEED_LIMIT + 5*MPH, #DO WE NEED TO FIX THIS FOR SI UNITS?
    dist_threshold=6, #CHANGE
    reaction_time_max=0.9,
    reaction_time_min=0.5,
    ttc_crit=4.0,
    ttc_sensitivity=1.0,
    tailgating_dist_coeff=3,
    pass_aggro_score=50,
    max_accel = 2, #CHANGE
    max_brake=8, #CHANGE
    brake_coeff=4, #CHANGE
    startup_time = 1.2 #Time taken to start accelerating
)

CAUTIOUS = Behavior(
    "CAUTIOUS",
    SPEED_LIMIT,
    dist_threshold=12, #CHANGE
    reaction_time_max=1.0,
    reaction_time_min=0.4,
    ttc_crit=6.0,
    ttc_sensitivity=1.2,
    tailgating_dist_coeff=1.5*3,
    pass_aggro_score=0,
    max_accel = 2, #CHANGE
    max_brake=8, #CHANGE
    brake_coeff=6, #CHANGE
    startup_time = 1.0 #Time taken to start accelerating
)

DANGEROUS = Behavior(
    "DANGEROUS",
    SPEED_LIMIT + 10*MPH,
    dist_threshold=2, #CHANGE
    reaction_time_max=1.1,
    reaction_time_min=0.7,
    ttc_crit=2.0,
    ttc_sensitivity=0.8,
    tailgating_dist_coeff=0.8*3,
    pass_aggro_score=100,
    max_accel = 2, #CHANGE
    max_brake=8, #CHANGE
    brake_coeff=2, #CHANGE
    startup_time = 0.6 #Time taken to start accelerating
)

# Do the modulus to update the taurus after all collision, ttc checks and everything
class Driver(ContinuousSpaceAgent):
    def __init__(self,model, behavior_type,init_speed, init_lane_num, travel_direction, init_pos, length, width, init_accel = 0):
        super().__init__(model.space, model)
        self.velo = init_speed #* travel_direction
        self.travel_dir = travel_direction
        self.lane = init_lane_num
        self.accel = init_accel

        self.behavior = behavior_type
        self.reaction_time = behavior_type.reaction_time_max

        # Center of vehicle in global coordinates
        self.position = init_pos

        # Vechiles are represented by rectangles with length and width. 
        self.length = length
        self.width = width

        # Initialize leading vehicle, TTC, gap, variables
        self.lead_vehicle = None
        self.gap = np.inf
        self.ttc = np.inf

        # Set initial acceleration and braking
        self.accel = 0 # CHANGE
        self.braking = None

        # Compute acceleration
        self.accel = self.compute_acceleration(self.ttc, self.gap, self.reaction_time)

        # If it is collided, set to True. This will set the car velocities to 0, keeping them as an obstacle in the road. 
        self.collided = False

        # If the car is currently switching lanes - set to True. 
        self.switching_lanes = False
        # if switching lanes, target_lane is the lane the car is going to currently:
        self.target_lane = self.lane
        # Get the amount of time to pass remaining: 
        self.ttsl = 0

    #collect collision data for plotting and registering WHO/what type of driver was at fault
    def register_collision(self, other):
        m = self.model
        key = frozenset((self.unique_id, other.unique_id))
        if key not in m.collision_pairs:
            m.collision_pairs.add(key)
            m.n_collisions += 1
            if m.first_collision_time is None:
                m.first_collision_time = m.sim_time
            # The car behind is the one that failed to stop
            dx = (other.position[0] - self.position[0]) % m.length
            rear = self if dx < m.length / 2 else other
            m.collisions_by_behavior[rear.behavior.name] += 1
        self.collided = True
        other.collided = True

    @staticmethod
    def mph_to_ms(mph_speed):
        ms = 0.44704 * mph_speed
        return ms

    # def update_bumpers(self):

    #     self.front_right = self.pos + [self.travel_dir*self.length / 2, self.width/2]
    #     self.front_left = self.pos + [self.travel_dir*self.length/2, -self.width/2]

    #     self.back_right = self.pos + [-self.travel_dir*self.length/2, self.width/2]
    #     self.back_left = self.pos + [-self.travel_dir*self.length/2, -self.width/2]

    # Get from a point in the driver frame to the frame
    # def inv_kinematics(self,x_loc, y_loc):
    #     yaw = self.yaw
    #     x,y = self.posistion
    #     rot_mat = np.array([[math.cos(yaw), -math.sin(yaw), x],[math.sin(yaw), math.cos(yaw) ,y], [0,0,1]])
    #     point = rot_mat @ np.array([x_loc, y_loc, 1])
    #     return point[:2]

    
    # def set_speed(self, new_speed):
    #     self.speed = new_speed

    # Every driver every time step runs this method. It computes acceleration, checks collision, decides to change lanes, etc.
    def update_state(self):

        # Check if we have a collision between cars 
        # We assume that the cars can switch lanes without getting in a collision
        if not self.collided and not self.switching_lanes:
            for car in self.colliding():
                self.register_collision(car)

        # If we don't have a collision check for collisions:
        if self.collided:
            self.velo = 0
            self.accel = 0
            return 


        # If switching lanes, continue switching lanes, else
        if self.switching_lanes:
            self.switch_lanes(self.target_lane)
        else:
            lane_to_switch = self.passing_decision()
            if not lane_to_switch == self.lane:
                self.switch_lanes(lane_to_switch)
                self.braking = None

        
            
            

        # Find leading vehicle
        self.lead_vehicle = self.find_leading_vehicle()

        # If switching lanes, continue switching lanes, else
        if self.switching_lanes:
            self.switch_lanes(self.target_lane)
        else:
            lane_to_switch = self.passing_decision()
            if not lane_to_switch == self.lane:
                self.switch_lanes(lane_to_switch)
                self.braking = None

        # Calculate TTC and gap between leading vehicle 
        self.gap, _,self.ttc = self.compute_ttc(self.lead_vehicle)
        self.reaction_time = self.get_reaction_time(self.ttc, self.gap)

        # Compute acceleration given leading vehicle
        accel_amt = self.compute_acceleration(self.ttc, self.gap, self.reaction_time)
        
        # If we are currently braking or we need to brake
        if accel_amt < -BRAKE_TRIGGER or self.braking is not None:
            self.accel = self.track_brake_amount(self.model.sim_time, self.reaction_time, accel_amt)
            # Stops accelerating before braking is applied
            if self.braking is not None and accel_amt < 0:
                self.accel = min(self.accel, 0.0)
        else:
            self.accel = accel_amt
            self.braking = None


        return

    # Helper function, so braking sees both cars changing lanes and cars already in the lane
    def lanes_occupied(self):
        return {self.lane} if self.target_lane == self.lane else {self.lane, self.target_lane}
    

    # Populated passing_decision function
    def passing_decision(self):

        # No lead vehicle, stay put
        if self.lead_vehicle is None:
            return self.lane

        # Not being slowed down
        if self.lead_vehicle.velo >= self.velo:
            return self.lane

        candidate_lanes = []

        # Lane to the left
        if self.lane + 1 < self.model.num_lanes:
            candidate_lanes.append(self.lane + 1)

        # Lane to the right
        if self.lane - 1 >= 0:
            candidate_lanes.append(self.lane - 1)

        # Check each adjacent lane
        for lane in candidate_lanes:

            safe_lane = self.collision_risk(lane)

            if safe_lane != self.lane:
                return safe_lane

        return self.lane

    # Only call if the decision to pass has been made. Pass the target lane found by passing_decision()
    def switch_lanes(self, target_lane=None):
        # front_car = self.find_leading_vehicle()
        # leading_velo = front_car.velo

        self.target_lane = target_lane
        y_target = (self.target_lane + 0.5) * LANE_WIDTH
        y_current = (self.lane + 0.5) * LANE_WIDTH
        y_mid = (y_target + y_current) * 0.5

        if self.switching_lanes:
            self.ttsl = self.ttsl - self.model.time_step
            if self.ttsl <= 0:
                # Teleport the car 
                self.pos[1] = y_target
                self.switching_lanes = False
                self.lane = self.target_lane

        # If it has not yet indicated that it is switching lanes
        else:
            self.switching_lanes = True
            self.pos[1] = y_mid

            # ttsl is the time to switch lanes -- dependent on the passing aggresiveness core and ranges between 2.5 and 5 seconds
            self.ttsl = 5-0.025*self.behavior.pass_aggro_score
        

        # Typical Lane changing speeds:
        # Aggressive: 2-3 secs
        # Average: 3-5 seconds
        # Cautious 5-7 seconds

     # Call this method each time step ONLY if we need decide to brake
    # Inputs:
    # model_time -- in the time stepping function pass model.time here
    # If accelerating, we go by "startup_time", if braking, go by "reaction time"
    def track_brake_amount(self, model_time, react_time, accel_amt):

        # If we just registered that we need to brake, we have to create a new braking object.  
        if self.braking is None:

            # Here model_time will be the initial brake time
            self.braking = Braking(model_time)

        
        self.braking.brake_amts.append(accel_amt)
        if accel_amt >= 0:
            self.braking.react_times.append(self.behavior.startup_time)
            self.braking.act_times.append(model_time + self.behavior.startup_time)
        else:
            self.braking.react_times.append(react_time)   
            self.braking.act_times.append(model_time + react_time)

        # To prevent acceleration in the middle of braking, we need to add this check
        # If we are told to accelerate based on reaction/startup times, but there is still some breaking being perceived,
        # Do not accelerate:
        # Get all the indices reactions that are "due" by this time
        due = [k for k, t in enumerate(self.braking.act_times) if model_time >= t]

        # We only accelerate if there are no "due" brakes. Otherwise, we brake. 
        # Gets all indices of reactions that are allowed -- braking. 
        allowed = [k for k in due
           if self.braking.brake_amts[k] < 0
           or not any(a < 0 for a in self.braking.brake_amts[:k])]

        if not(len(allowed) == 0):
            j = allowed[-1]
            self.accel = self.braking.brake_amts[j]
            del self.braking.act_times[:j+1]
            del self.braking.brake_amts[:j+1]
            del self.braking.react_times[:j+1]

        # End the braking event if we only need to accelerate -- The more dire braking event is over
        if self.accel >= 0 and all(a >= -BRAKE_TRIGGER for a in self.braking.brake_amts):
            self.braking = None
        return self.accel

    # Forward Euler Integration + Kinematic bicycle model, as found here: https://github.com/winstxnhdw/KinematicBicycleModel/blob/main/README.md 
    def move(self):
        dt = self.model.time_step
        self.velo = max(0.0, self.velo + dt * self.accel)
        x = (self.pos[0] + dt * self.travel_dir * self.velo) % self.model.length
        self.pos = np.array([x, self.pos[1]])

        
    # Assume the two cars are travelling the same direction.
    # AI generated function here -- to handle torus
    def check_collision(self, other):
        L = self.model.length  # Or your stored road length

        dx = other.pos[0] - self.pos[0]
        dx = (dx + L/2) % L - L/2

        dy = other.pos[1] - self.pos[1]

        x_overlap = abs(dx) <= (self.length + other.length) / 2
        y_overlap = abs(dy) <= (self.width + other.width) / 2

        return x_overlap and y_overlap

    def colliding(self):
        colliding_vehicles = []
        neighbors,distances = self.get_neighbors_in_radius(15)
        other_drivers = [driver for driver in neighbors if driver is not self]
        
        for driver in other_drivers:
            if(self.check_collision(driver)):
                colliding_vehicles.append(driver)
        return colliding_vehicles

    # Finding a lead vehicle
    def find_leading_vehicle(self):
        lead_vehicle = None
        min_gap = np.inf

        for other in self.model.agents:
            if other is self:
                continue
            # Changing to check both the occupied lanes and target lanes 
            # if other.lane != self.lane:
            #     continue

            # If a car is switching lanes, it now checks the cars in both its current lanes and the lane it is switching into
            # Additionally, if two cars are merging into the same lane, it checks both of these. 
            # The braking only responds to vehicles in front of each other (in the x axis direction)
            if not (self.lanes_occupied() & other.lanes_occupied()):
                continue
            dx = (other.pos[0] - self.pos[0]) % self.model.length

            if 0 < dx < min_gap:
                min_gap = dx
                lead_vehicle = other
        
        return lead_vehicle
    
    def bumper_gap(self, lead):
        """Bumper-to-bumper distance on the ring. Negative means overlapping. Moved some logic from compute_ttc here."""
        gap = (lead.pos[0] - self.pos[0]) % self.model.length
        return gap - 0.5 * (self.length + lead.length)
    
    # Added definitions for controlling reaction time - TTC calculation
    def compute_ttc(self, lead_vehicle):
        if lead_vehicle is None:
            return np.inf, 0.0, np.inf

        #to avoid negative values added a helper function and this clamp
        gap = max(self.bumper_gap(lead_vehicle), 0.0)
        closing_speed = self.velo - lead_vehicle.velo

        if closing_speed <= 0:
            return gap, closing_speed, np.inf
        
        return gap, closing_speed, gap / closing_speed

        
    # Assign reaction time to driver based on TTC
        # LIKELY NEED TO UPDATE THIS
    def get_reaction_time(self, ttc, gap):

        b = self.behavior

        if np.isinf(ttc):
            return b.reaction_time_max

        if gap < (SPEED_LIMIT*b.tailgating_dist_coeff)/4:
            return b.reaction_time_min
        
        reaction_time = (b.reaction_time_min + (b.reaction_time_max - b.reaction_time_min)
            / (1 + np.exp(-b.ttc_sensitivity * (ttc - b.ttc_crit))))
        
        return reaction_time

    # Formula for calculating acceleration/deceleration
    # def compute_acceleration(self, ttc, gap, t_react):
    #     b = self.behavior
    #     a_free = (1 - self.velo/b.desired_speed) * b.max_accel

    #     if gap > b.dist_threshold:
    #         return a_free
        
    #     a_brake = b.max_brake * (1 / (1 + np.exp(b.brake_coeff * (ttc - t_react))))
        
    #     return (a_free - a_brake)

    def compute_acceleration(self, ttc, gap, t_react):
        b = self.behavior
        v = self.velo

        # Desired time headway, derived from your tailgating coefficient
        # (AVERAGE 1.5 s, CAUTIOUS 2.25 s, DANGEROUS 0.6 s)
        T = b.tailgating_dist_coeff / 3 * 1.5

        # Free-road term
        a_free = b.max_accel * (1 - (v / b.desired_speed) ** 4)

        if self.lead_vehicle is None or np.isinf(gap):
            return a_free

        gap = max(gap, 0.1)  # avoid divide-by-zero on overlap
        dv = v - self.lead_vehicle.velo  # closing speed

        s_star = (b.dist_threshold + v * T
                + v * dv / (2 * np.sqrt(b.max_accel * b.brake_coeff)))
        s_star = max(s_star, b.dist_threshold)

        a = b.max_accel * (1 - (v / b.desired_speed) ** 4 - (s_star / gap) ** 2)
        return max(a, -b.max_brake)  # allow emergency braking beyond comfortable- LUKE elimated the max_brake*2 because it exceed car capabilities

    # Function to check neighbors in adjacent lanes
    def find_lane_neighbors(self, target_lane):
        front = None
        rear = None

        front_gap = np.inf
        rear_gap = np.inf

        for other in self.model.agents:

            if other is self:
                continue

            if target_lane not in other.lanes_occupied():
                continue

            dx = other.pos[0] - self.pos[0]

            dx = (dx + self.model.length/2) % self.model.length - self.model.length/2

            if dx > 0:

                if dx < front_gap:
                    front_gap = dx
                    front = other

            elif dx < 0:

                rear_dx = abs(dx)

                if rear_dx < rear_gap:
                    rear_gap = rear_dx
                    rear = other

        return front, rear

    # Define collision risk function that determines whether it is safe to move into target lane
    def collision_risk(self, target_lane):

        if target_lane == self.lane:
            return self.lane

        front, rear = self.find_lane_neighbors(target_lane)

        ttc_limit = self.behavior.ttc_crit

        # Check vehicle ahead
        if front is not None:

            gap = self.bumper_gap(front)

            if gap <= 0:
                return self.lane

            dv = self.velo - front.velo

            if dv > 0:

                ttc = gap / dv

                if ttc < ttc_limit:
                    return self.lane

        # Check vehicle behind
        if rear is not None:

            gap = (self.pos[0] - rear.pos[0]) % self.model.length
            gap -= 0.5 * (self.length + rear.length)

            if gap <= 0:
                return self.lane

            dv = rear.velo - self.velo

            if dv > 0:

                ttc = gap / dv

                if ttc < ttc_limit:
                    return self.lane

        return target_lane

if __name__ == "__main__":
    print('hi')