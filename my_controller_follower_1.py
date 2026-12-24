from controller import Robot, GPS, Receiver, Compass
import struct
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Devices
gps = robot.getDevice('gps')
gps.enable(timestep)

receiver = robot.getDevice('receiver')
receiver.enable(timestep)

compass = robot.getDevice('compass')
compass.enable(timestep)

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0)
right_motor.setVelocity(0)

MAX_SPEED = 6.0
FOLLOW_DISTANCE = 1.2    # Follower 2 stays ~1.2m behind leader (further back)

def get_bearing(compass_vals):
    return math.atan2(compass_vals[0], compass_vals[2])

leader_x, leader_z = None, None

# ─── Main Loop ───────────────────────────────────────────────
while robot.step(timestep) != -1:
    pos   = gps.getValues()
    north = compass.getValues()
    x, z  = pos[0], pos[2]

    # Receive leader position
    if receiver.getQueueLength() > 0:
        data = receiver.getBytes()                 # ✅ correct for new Webots
        leader_x, leader_z = struct.unpack('dd', data)
        receiver.nextPacket()

    # Move toward leader if we have a position
    if leader_x is not None:
        dx   = leader_x - x
        dz   = leader_z - z
        dist = math.sqrt(dx**2 + dz**2)

        if dist > FOLLOW_DISTANCE:
            angle_to_leader = math.atan2(dx, dz)
            robot_angle     = get_bearing(north)
            angle_diff      = angle_to_leader - robot_angle

            # Normalize to [-pi, pi]
            while angle_diff >  math.pi: angle_diff -= 2 * math.pi
            while angle_diff < -math.pi: angle_diff += 2 * math.pi

            left_speed  = MAX_SPEED - 3.0 * angle_diff
            right_speed = MAX_SPEED + 3.0 * angle_diff
            left_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left_speed)))
            right_motor.setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right_speed)))
        else:
            left_motor.setVelocity(0)
            right_motor.setVelocity(0)