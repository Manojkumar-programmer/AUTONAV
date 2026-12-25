import sys
import math
from pathlib import Path

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "src")
)

from robot import DifferentialDriveRobot


def test_straight_motion():

    robot = DifferentialDriveRobot(100, 100)

    robot.set_wheel_velocities(50, 50)

    robot.update(1.0)

    assert math.isclose(robot.x, 150)
    assert math.isclose(robot.y, 100)


def test_rotation():

    robot = DifferentialDriveRobot(100, 100)

    robot.set_wheel_velocities(-50, 50)

    robot.update(0.1)
    assert robot.angular_velocity > 0
    assert robot.theta > 0


def test_stationary_robot():

    robot = DifferentialDriveRobot(100, 100)

    robot.update(1.0)

    assert robot.x == 100
    assert robot.y == 100


def test_velocity_limit():

    robot = DifferentialDriveRobot(100, 100)

    robot.set_wheel_velocities(200, 200)

    assert robot.left_velocity == 90
    assert robot.right_velocity == 90


def test_stop():

    robot = DifferentialDriveRobot(100, 100)

    robot.set_wheel_velocities(50, 50)

    robot.stop()

    assert robot.left_velocity == 0
    assert robot.right_velocity == 0
