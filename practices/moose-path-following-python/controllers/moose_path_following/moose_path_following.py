# Copyright 1996-2026 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Changed: Python port of the Cyberbotics moose_path_following.c controller.
"""Webots controller: GPS/compass waypoint autopilot for the moose, with keyboard override."""

import math

from controller import GPS, Compass, Keyboard, Motor, Robot

TIME_STEP = 16  # ms; multiple of basicTimeStep 4 in worlds/moose_demo.wbt
MAX_SPEED = 7.0  # rad/s
DISTANCE_TOLERANCE = 1.5  # m
TURN_COEFFICIENT = 4.0
KEY_P = ord("P")
KEY_A = ord("A")
MOTOR_NAMES = [
    "left motor 1",
    "left motor 2",
    "left motor 3",
    "left motor 4",
    "right motor 1",
    "right motor 2",
    "right motor 3",
    "right motor 4",
]
TARGETS: list[tuple[float, float]] = [
    (-4.209318, 9.147717),
    (0.946812, 9.404304),
    (0.175989, -1.784311),
    (-2.805353, -8.829694),
    (-3.846730, -15.602851),
    (-4.394915, -24.550777),
    (-1.701877, -33.617226),
    (-4.394915, -24.550777),
    (-3.846730, -15.602851),
    (-2.805353, -8.829694),
    (0.175989, -1.784311),
    (0.946812, 9.404304),
    (-7.930821, 6.421292),
]
ORDINAL_SUFFIXES = {0: "st", 1: "nd", 2: "rd"}

current_target_index = 0
autopilot = True
old_autopilot = True
old_key = -1


def modulus_double(a: float, m: float) -> float:
    r = a - int(a / m) * m
    if r < 0.0:
        r += m
    return r


def set_speed(motors: list[Motor], left: float, right: float) -> None:
    for i in range(4):
        motors[i].setVelocity(left)
        motors[i + 4].setVelocity(right)


def check_keyboard(motors: list[Motor], keyboard: Keyboard, gps: GPS) -> None:
    global autopilot, old_autopilot, old_key
    left = 0.0
    right = 0.0
    key = keyboard.getKey()
    if key >= 0:
        if key == Keyboard.UP:
            left, right = MAX_SPEED, MAX_SPEED
            autopilot = False
        elif key == Keyboard.DOWN:
            left, right = -MAX_SPEED, -MAX_SPEED
            autopilot = False
        elif key == Keyboard.RIGHT:
            left, right = MAX_SPEED, -MAX_SPEED
            autopilot = False
        elif key == Keyboard.LEFT:
            left, right = -MAX_SPEED, MAX_SPEED
            autopilot = False
        elif key == KEY_P and key != old_key:
            x, y, _ = gps.getValues()
            print(f"position: {{{x:f}, {y:f}}}")
        elif key == KEY_A and key != old_key:
            autopilot = not autopilot
    if autopilot != old_autopilot:
        old_autopilot = autopilot
        print("auto control" if autopilot else "manual control")
    set_speed(motors, left, right)
    old_key = key


def run_autopilot(motors: list[Motor], gps: GPS, compass: Compass) -> None:
    global current_target_index
    left = 0.0
    right = 0.0
    x, y, _ = gps.getValues()
    north_x, north_y, _ = compass.getValues()
    target_x, target_y = TARGETS[current_target_index]
    dx = target_x - x
    dy = target_y - y
    distance = math.sqrt(dx * dx + dy * dy)
    robot_angle = math.atan2(north_x, north_y)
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
        left = MAX_SPEED - math.pi + TURN_COEFFICIENT * beta
        right = MAX_SPEED - math.pi - TURN_COEFFICIENT * beta
    set_speed(motors, left, right)


def main() -> None:
    robot = Robot()
    print("You can drive this robot:")
    print("Select the 3D window and use cursor keys:")
    print("Press 'A' to return to the autopilot mode")
    print("Press 'P' to get the robot position")
    print()
    robot.step(1000)

    motors = [robot.getMotor(name) for name in MOTOR_NAMES]
    for motor in motors:
        motor.setPosition(float("inf"))

    gps = robot.getGPS("gps")
    gps.enable(TIME_STEP)
    compass = robot.getCompass("compass")
    compass.enable(TIME_STEP)
    keyboard = robot.getKeyboard()
    keyboard.enable(TIME_STEP)

    set_speed(motors, MAX_SPEED, MAX_SPEED)

    while robot.step(TIME_STEP) != -1:
        check_keyboard(motors, keyboard, gps)
        if autopilot:
            run_autopilot(motors, gps, compass)


if __name__ == "__main__":
    main()
