from controller import Robot, GPS, Emitter, Compass
import struct
import math
import heapq

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Devices
gps = robot.getDevice('gps')
gps.enable(timestep)

emitter = robot.getDevice('emitter')

compass = robot.getDevice('compass')
compass.enable(timestep)

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0)
right_motor.setVelocity(0)

MAX_SPEED = 6.0
GOAL = (7.5, -10.0)       # (X, Z) goal position
GRID_RES = 0.5             # grid cell size in meters

# ─── A* Functions ────────────────────────────────────────────

def world_to_grid(x, z):
    return (int(round(x / GRID_RES)), int(round(z / GRID_RES)))

def grid_to_world(gx, gz):
    return (gx * GRID_RES, gz * GRID_RES)

def heuristic(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def astar(start, goal, obstacles):
    open_set = []
    heapq.heappush(open_set, (0, start))
    came_from = {}
    g_score = {start: 0}

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.reverse()
            return path

        for dx, dz in [(-1,0),(1,0),(0,-1),(0,1),
                       (-1,-1),(-1,1),(1,-1),(1,1)]:
            neighbor = (current[0]+dx, current[1]+dz)
            if neighbor in obstacles:
                continue
            tentative_g = g_score[current] + heuristic(current, neighbor)
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f, neighbor))
    return []  # no path found

# ─── Obstacle Map (add your wall cells here) ─────────────────
# Format: world_to_grid(x, z) for each wall center
# Example walls based on your screenshot — adjust to match your world
OBSTACLES = set()

# Horizontal walls (approximate from screenshot)
for gx in range(-10, 0):  OBSTACLES.add((gx,  4))   # top-left wall
for gx in range( 0, 12):  OBSTACLES.add((gx,  6))   # top-right wall
for gx in range(-4,  4):  OBSTACLES.add((gx,  0))   # middle wall
for gx in range( 2,  8):  OBSTACLES.add((gx, -4))   # lower wall
for gx in range(-8, -2):  OBSTACLES.add((gx, -6))   # bottom-left wall

# Vertical walls
for gz in range(-4,  4):  OBSTACLES.add(( 4, gz))   # right vertical
for gz in range(-8,  0):  OBSTACLES.add((-4, gz))   # left vertical

# ─── State ───────────────────────────────────────────────────
path = []
path_index = 0
path_computed = False

def get_bearing(compass_vals):
    return math.atan2(compass_vals[0], compass_vals[2])

# ─── Main Loop ───────────────────────────────────────────────
while robot.step(timestep) != -1:
    pos   = gps.getValues()       # [x, y, z]
    north = compass.getValues()
    x, z  = pos[0], pos[2]

    # Compute A* path once at start
    if not path_computed:
        start_grid = world_to_grid(x, z)
        goal_grid  = world_to_grid(GOAL[0], GOAL[1])
        path = astar(start_grid, goal_grid, OBSTACLES)
        path_computed = True
        path_index = 0
        print(f"Path computed: {len(path)} waypoints")

    # Navigate along path
    if path_index < len(path):
        target_gx, target_gz = path[path_index]
        tx, tz = grid_to_world(target_gx, target_gz)

        angle_to_target = math.atan2(tx - x, tz - z)
        robot_angle     = get_bearing(north)
        angle_diff      = angle_to_target - robot_angle

        # Normalize to [-pi, pi]
        while angle_diff >  math.pi: angle_diff -= 2 * math.pi
        while angle_diff < -math.pi: angle_diff += 2 * math.pi

        dist = math.sqrt((tx - x)**2 + (tz - z)**2)

        if dist < 0.4:
            path_index += 1   # move to next waypoint
        else:
            left_speed  = MAX_SPEED - 3.0 * angle_diff
            right_speed = MAX_SPEED + 3.0 * angle_diff
            left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left_speed)))
            right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right_speed)))
    else:
        # Reached goal
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        print("Leader reached goal!")

    # ✅ Broadcast position to both followers every timestep
    message = struct.pack('dd', x, z)
    emitter.send(message)