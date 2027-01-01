"""Compass-heading waypoint follower over the scaled moose path, with a robot camera."""

import math

from controller import Robot

TIME_STEP = 16  # ms; equals basicTimeStep in the test world
BASE_SPEED = 2.5  # rad/s; about 0.075 m/s
CORNER_SPEED = 1.25  # rad/s; half speed while turning
CORNER_ANGLE = 0.52  # rad; about 30 deg heading error
MAX_SPEED = 3.0  # rad/s; motor maxVelocity is 3.5
TURN_COEFFICIENT = 1.0
DISTANCE_TOLERANCE = 0.05  # m; about half a robot length
TILT_LIMIT = math.radians(30)  # rad; IMU roll or pitch, latched once exceeded
SCALE = 0.03 / 0.32  # wheel radius ratio: robot 0.03 m / moose tireRadius 0.32 m
MOOSE_TARGETS = [
    (-4.209318, 9.147717), (0.946812, 9.404304), (0.175989, -1.784311),
    (-2.805353, -8.829694), (-3.846730, -15.602851), (-4.394915, -24.550777),
    (-3.846730, -15.602851),
    (-2.805353, -8.829694), (0.175989, -1.784311), (0.946812, 9.404304),
    (-7.930821, 6.421292),
]
TARGETS = [(x * SCALE, y * SCALE) for x, y in MOOSE_TARGETS]


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v: float) -> float:
    return max(-MAX_SPEED, min(MAX_SPEED, v))


def main() -> None:
    robot = Robot()
    robot.step(1000)
    left = robot.getDevice("wheel_motor_left")
    right = robot.getDevice("wheel_motor_right")
    left.setPosition(float("inf"))
    right.setPosition(float("inf"))
    gps = robot.getDevice("gps")
    compass = robot.getDevice("compass")
    gps.enable(TIME_STEP)
    compass.enable(TIME_STEP)
    imu = robot.getDevice("imu")
    imu.enable(TIME_STEP)
    camera = robot.getDevice("camera")
    camera.enable(TIME_STEP)

    index = 0
    tilted = False
    while robot.step(TIME_STEP) != -1:
        x, y, z = gps.getValues()
        roll, pitch, _ = imu.getRollPitchYaw()
        north_x, _, north_z = compass.getValues()
        heading = math.atan2(north_x, north_z)
        tx, ty = TARGETS[index]
        print(f"x {x:.3f} y {y:.3f} z {z:.3f} roll {roll:.3f} pitch {pitch:.3f} target {index + 1}")
        if tilted or abs(roll) > TILT_LIMIT or abs(pitch) > TILT_LIMIT:
            tilted = True
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            continue
        if math.hypot(tx - x, ty - y) < DISTANCE_TOLERANCE:
            print(f"target {index + 1} reached")
            index = (index + 1) % len(TARGETS)
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            continue
        error = wrap(math.atan2(ty - y, tx - x) - heading)
        base = CORNER_SPEED if abs(error) > CORNER_ANGLE else BASE_SPEED
        left.setVelocity(clamp(base - TURN_COEFFICIENT * error))
        right.setVelocity(clamp(base + TURN_COEFFICIENT * error))


if __name__ == "__main__":
    main()
