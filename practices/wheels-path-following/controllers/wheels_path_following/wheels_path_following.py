"""Webots controller: GPS/compass waypoint autopilot for the two-wheel robot."""

import math

from controller import GPS, Compass, Motor, Robot

TIME_STEP = 16  # ms; equals basicTimeStep in worlds/wheels_path_following.wbt
MAX_SPEED = 3.0  # rad/s; motor maxVelocity is 3.5
BASE_SPEED = 2.0  # rad/s; forward speed when heading is aligned
SCALE = 0.01  # reference moose world metres -> this world metres
DISTANCE_TOLERANCE = 1.5 * SCALE  # m; moose tolerance scaled
TURN_COEFFICIENT = 4.0
MOOSE_TARGETS: list[tuple[float, float]] = [
    (-4.209318, 9.147717),
    (0.946812, 9.404304),
    (0.175989, -1.784311),
    (-2.805353, -8.829694),
    (-3.84673, -15.602851),
    (-4.394915, -24.550777),
    (-1.701877, -33.617226),
    (-4.394915, -24.550777),
    (-3.84673, -15.602851),
    (-2.805353, -8.829694),
    (0.175989, -1.784311),
    (0.946812, 9.404304),
    (-7.930821, 6.421292),
]
TARGETS: list[tuple[float, float]] = [(x * SCALE, y * SCALE) for x, y in MOOSE_TARGETS]
ORDINAL_SUFFIXES = {0: "st", 1: "nd", 2: "rd"}

current_target_index = 0


def modulus_double(a: float, m: float) -> float:
    r = a - int(a / m) * m
    if r < 0.0:
        r += m
    return r


def set_speed(left_motor: Motor, right_motor: Motor, left: float, right: float) -> None:
    left_motor.setVelocity(left)
    right_motor.setVelocity(right)


def run_autopilot(
    left_motor: Motor, right_motor: Motor, gps: GPS, compass: Compass
) -> None:
    global current_target_index
    left = 0.0
    right = 0.0
    x, y, _ = gps.getValues()
    north_x, _, north_z = compass.getValues()
    target_x, target_y = TARGETS[current_target_index]
    dx = target_x - x
    dy = target_y - y
    distance = math.sqrt(dx * dx + dy * dy)
    # Robot is rolled -90 deg about x, so local y is vertical; horizontal north is x and z.
    robot_angle = math.atan2(-north_x, north_z)
    target_angle = math.atan2(dy, dx)
    beta = modulus_double(target_angle - robot_angle, 2.0 * math.pi) - math.pi
    if beta > 0:
        beta = math.pi - beta
    else:
        beta = -beta - math.pi
    if distance < DISTANCE_TOLERANCE:
        suffix = ORDINAL_SUFFIXES.get(current_target_index, "th")
        print(f"{current_target_index + 1}{suffix} target reached")
        current_target_index = (current_target_index + 1) % len(TARGETS)
    else:
        left = BASE_SPEED + TURN_COEFFICIENT * beta
        right = BASE_SPEED - TURN_COEFFICIENT * beta
        left = max(-MAX_SPEED, min(MAX_SPEED, left))
        right = max(-MAX_SPEED, min(MAX_SPEED, right))
    set_speed(left_motor, right_motor, left, right)


def main() -> None:
    robot = Robot()
    print("wheels path following started")
    robot.step(1000)

    left_motor = robot.getDevice("wheel_motor_left")
    right_motor = robot.getDevice("wheel_motor_right")
    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))

    gps = robot.getDevice("gps")
    gps.enable(TIME_STEP)
    compass = robot.getDevice("compass")
    compass.enable(TIME_STEP)

    while robot.step(TIME_STEP) != -1:
        run_autopilot(left_motor, right_motor, gps, compass)


if __name__ == "__main__":
    main()
