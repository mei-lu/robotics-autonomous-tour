# the tour stops and the house as an environment for a2c. HouseEnv is the real gazebo sim and
# MapEnv fakes it on the 2d floor plan so we can train fast. both share the same obs and rewards

import math
import subprocess

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


FRONT_DOOR = (6.27, -3.81)
TOUR_STOPS = [ # (name, x, y) in visiting order
    ('kitchen', 6.43, -2.10),
    ('living room', 0.69, -3.40),
    ('gym', 0.69, 2.76),
    ('lower-left room', -5.09, -3.81),
    ('bedroom', -5.65, -0.35),
]

# leg = (start, goal), leg 0 = front door -> kitchen
starts = [FRONT_DOOR] + [(x, y) for _, x, y in TOUR_STOPS[:-1]]
LEGS = [(start, (x, y)) for start, (_, x, y) in zip(starts, TOUR_STOPS)]

# always drives forward, action = turn rate (rad/s)
TURN_RATES = [-0.8, -0.4, 0.0, 0.4, 0.8]
FORWARD_SPEED = 0.2 # m/s
STEP_TIME = 0.25 # sim seconds per step
MAX_STEPS = 600
GOAL_RADIUS = 0.3 # m
CRASH_DISTANCE = 0.2 # m, any closer lidar reading = crash

# reward weights (tune these)
REWARD_PROGRESS = 10.0 # per meter closer along the path
REWARD_GOAL = 20.0
REWARD_CRASH = -20.0
REWARD_STEP = -0.02
REWARD_TURN_CHANGE = -0.3 # per rad/s of steering change, smooth video

# obs = 24 lidar sectors + path distance + sin/cos angle to the path + last turn
OBS_SIZE = 24 + 4

# floor plan from the zip (map.yaml): 0 = wall, 205 = unknown, 254 = open floor
MAP_PATH = '/opt/small_house/maps/turtlebot3_waffle_pi/map.pgm'
RESOLUTION = 0.05 # m per pixel
ORIGIN = (-10.0, -10.0) # world coords of the bottom-left pixel


def get_yaw(odom):
    # quaternion -> heading
    q = odom.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    # keep angles between -pi and pi
    return math.atan2(math.sin(angle), math.cos(angle))


class FloorPlan:
    # shortest paths around furniture, so the robot knows which way around things is shorter
    def __init__(self):
        image = cv2.imread(MAP_PATH, cv2.IMREAD_GRAYSCALE)
        self.walls = image == 0
        # paths keep 0.45 m from walls (grow every wall pixel by 9 px)
        self.blocked = cv2.dilate(self.walls.astype(np.uint8), np.ones((19, 19), np.uint8)) > 0
        self.fields = {}
        # pixels within 0.6 m, for looking ahead along the path
        r = round(0.6 / RESOLUTION)
        rows, cols = np.mgrid[-r:r + 1, -r:r + 1]
        inside = rows ** 2 + cols ** 2 <= r ** 2
        self.near_rows, self.near_cols = rows[inside], cols[inside]
        self.near_dist = np.hypot(rows[inside], cols[inside]) * RESOLUTION

    def to_pixel(self, x, y):
        # row 0 is the top of the image (biggest y)
        col = ((np.asarray(x) - ORIGIN[0]) / RESOLUTION).astype(int)
        row = self.walls.shape[0] - 1 - ((np.asarray(y) - ORIGIN[1]) / RESOLUTION).astype(int)
        return row, col

    def to_world(self, row, col):
        return ORIGIN[0] + (col + 0.5) * RESOLUTION, ORIGIN[1] + (self.walls.shape[0] - row - 0.5) * RESOLUTION

    def path_field(self, goal):
        # walking distance from every pixel to the goal (inf = blocked). spreads out
        # from the goal one pixel per loop until nothing changes, then gets cached
        if goal not in self.fields:
            moves = [(dr, dc, math.hypot(dr, dc) * RESOLUTION)
                     for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
            field = np.full(self.walls.shape, np.inf)
            field[self.to_pixel(*goal)] = 0
            while True:
                new = field.copy()
                for dr, dc, cost in moves:
                    new = np.minimum(new, np.roll(field, (dr, dc), axis=(0, 1)) + cost)
                new[self.blocked] = np.inf
                if np.array_equal(new, field):
                    break
                field = new
            self.fields[goal] = field
        return self.fields[goal]

    def path_to(self, goal, x, y):
        # (walking distance to the goal, point ~0.6 m ahead on the path)
        field = self.path_field(goal)
        row, col = self.to_pixel(x, y)
        rows = np.clip(row + self.near_rows, 0, field.shape[0] - 1)
        cols = np.clip(col + self.near_cols, 0, field.shape[1] - 1)
        values = field[rows, cols]
        if np.isinf(values).all(): # stuck in a wall somehow, just go straight
            return math.hypot(goal[0] - x, goal[1] - y), goal
        best = values.argmin()
        return (values + self.near_dist).min(), self.to_world(rows[best], cols[best])


class TourEnv:
    # the rl part both envs share. subclasses give pose(), lidar(), place(x, y, yaw), move(turn)
    plan = FloorPlan()

    def goal_info(self):
        x, y, yaw = self.pose()
        distance, (ahead_x, ahead_y) = self.plan.path_to(self.goal, x, y)
        angle = wrap(math.atan2(ahead_y - y, ahead_x - x) - yaw)
        straight = math.hypot(self.goal[0] - x, self.goal[1] - y)
        return distance, angle, straight

    def observation(self, ranges):
        # 360 beams -> 24 sectors (closest in each), scaled 0-1
        lidar = ranges.reshape(24, -1).min(axis=1) / 3.5
        distance, angle, _ = self.goal_info()
        extra = [min(distance, 10) / 10, math.sin(angle), math.cos(angle), self.last_turn / 0.8]
        return np.concatenate([lidar, extra]).astype(np.float32)

    def set_goal(self, x, y):
        # new goal from the current position
        self.goal = (x, y)
        self.last_distance = self.goal_info()[0]
        self.last_turn = 0.0
        self.steps = 0
        return self.observation(self.lidar())

    def reset(self, leg, anywhere=False):
        # start near the leg start facing any direction (after a spin it can face anywhere)
        (start_x, start_y), goal = leg
        x = start_x + np.random.uniform(-0.2, 0.2)
        y = start_y + np.random.uniform(-0.2, 0.2)
        if anywhere:
            # or somewhere random that's closer to the goal, so it practices corners more
            field = self.plan.path_field(goal)
            rows, cols = np.nonzero(field < field[self.plan.to_pixel(start_x, start_y)])
            i = np.random.randint(len(rows))
            x, y = self.plan.to_world(rows[i], cols[i])
        self.place(x, y, np.random.uniform(-math.pi, math.pi))
        return self.set_goal(*goal)

    def step(self, action):
        turn = TURN_RATES[action]
        self.move(turn)
        self.steps += 1

        ranges = self.lidar()
        distance, _, straight = self.goal_info()
        reward = REWARD_PROGRESS * (self.last_distance - distance) + REWARD_STEP
        reward += REWARD_TURN_CHANGE * abs(turn - self.last_turn)
        self.last_distance = distance
        self.last_turn = turn

        outcome = None
        if straight < GOAL_RADIUS:
            reward += REWARD_GOAL
            outcome = 'goal'
        elif ranges.min() < CRASH_DISTANCE:
            reward += REWARD_CRASH
            outcome = 'crash'
        elif self.steps >= MAX_STEPS:
            outcome = 'timeout'
        return self.observation(ranges), reward, outcome is not None, outcome


class MapEnv(TourEnv):
    # robot = a dot driving on the floor plan, lidar = rays drawn on the image
    LIDAR_OFFSET = -0.064 # m, lidar sits behind the robot's center (same as gazebo)
    BEAM_ANGLES = np.arange(360) * 0.017493 # same beams as gazebo, 0 = straight ahead
    RAY_POINTS = np.arange(0.12, 3.5, 0.025) # points checked along each beam

    def pose(self):
        return self.x, self.y, self.yaw

    def place(self, x, y, yaw):
        self.x, self.y, self.yaw = x, y, yaw

    def move(self, turn):
        # 5 small pieces so driving + turning makes a proper curve
        for _ in range(5):
            self.x += FORWARD_SPEED * math.cos(self.yaw) * STEP_TIME / 5
            self.y += FORWARD_SPEED * math.sin(self.yaw) * STEP_TIME / 5
            self.yaw = wrap(self.yaw + turn * STEP_TIME / 5)

    def lidar(self):
        lidar_x = self.x + self.LIDAR_OFFSET * math.cos(self.yaw)
        lidar_y = self.y + self.LIDAR_OFFSET * math.sin(self.yaw)
        angles = self.yaw + self.BEAM_ANGLES
        rows, cols = self.plan.to_pixel(lidar_x + np.cos(angles)[:, None] * self.RAY_POINTS,
                                        lidar_y + np.sin(angles)[:, None] * self.RAY_POINTS)
        walls = self.plan.walls
        on_map = (rows >= 0) & (rows < walls.shape[0]) & (cols >= 0) & (cols < walls.shape[1])
        hits = ~on_map # off the map counts as a wall
        hits[on_map] = walls[rows[on_map], cols[on_map]]
        # first wall along each beam, plus a bit of noise so it doesn't overfit the perfect map
        ranges = np.where(hits.any(axis=1), self.RAY_POINTS[hits.argmax(axis=1)], 3.5)
        return np.clip(ranges + np.random.normal(0, 0.02, 360), 0, 3.5)


class HouseEnv(TourEnv, Node):
    # the real gazebo robot over ros
    def __init__(self):
        # sim time, so steps don't depend on how fast gazebo runs
        Node.__init__(self, 'house_env', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.odom = None
        self.scan = None
        self.cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        while self.odom is None or self.scan is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def on_odom(self, msg):
        self.odom = msg

    def on_scan(self, msg):
        self.scan = msg

    def sim_time(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, seconds):
        end = self.sim_time() + seconds
        while self.sim_time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def drive(self, forward, turn):
        twist = Twist()
        twist.linear.x = float(forward) # ros needs floats
        twist.angular.z = float(turn)
        self.cmd_vel.publish(twist)

    def teleport(self, x, y, yaw):
        pose = f'name: "waffle_pi", position: {{x: {x}, y: {y}, z: 0.01}}, orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}'
        subprocess.run(['gz', 'service', '-s', '/world/default/set_pose', '--reqtype', 'gz.msgs.Pose',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', pose], capture_output=True)

    def pose(self):
        position = self.odom.pose.pose.position
        return position.x, position.y, get_yaw(self.odom)

    def place(self, x, y, yaw):
        self.drive(0, 0)
        self.teleport(x, y, yaw)
        self.wait(0.5) # let it settle

    def move(self, turn):
        self.drive(FORWARD_SPEED, turn)
        self.wait(STEP_TIME)

    def lidar(self):
        ranges = np.array(self.scan.ranges)
        ranges[~np.isfinite(ranges)] = 3.5 # inf = nothing hit
        return np.clip(ranges, 0, 3.5)

    def step(self, action):
        result = super().step(action)
        if result[2]: # done, stop the robot
            self.drive(0, 0)
        return result

    def spin_360(self, speed=0.35):
        # panorama: add up the turning (a full turn ends at the start yaw)
        turned = 0.0
        last_yaw = get_yaw(self.odom)
        while turned < 2 * math.pi:
            self.drive(0, speed)
            rclpy.spin_once(self, timeout_sec=0.05)
            turned += abs(wrap(get_yaw(self.odom) - last_yaw))
            last_yaw = get_yaw(self.odom)
        self.drive(0, 0)
