import sys
import math
from pathlib import Path

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "src")
)

from robot import DifferentialDriveRobot
from navigation import NavigationController


def create_navigation():

    robot = DifferentialDriveRobot(75, 75)

    controller = NavigationController(robot)

    return robot, controller


def test_grid_to_world():

    robot, controller = create_navigation()

    x, y = controller.grid_to_world((2, 2))

    assert x == 75
    assert y == 75


def test_navigation_starts():

    robot, controller = create_navigation()

    controller.set_path([
        (2, 2),
        (2, 3),
        (2, 4)
    ])

    assert controller.start() is True
    assert controller.active is True


def test_navigation_completes():

    robot, controller = create_navigation()

    controller.set_path([
        (2, 2),
        (2, 3),
        (2, 4)
    ])

    controller.start()

    for _ in range(1200):

        controller.update(1 / 60)

        if controller.completed:
            break

    assert controller.completed is True
    assert controller.active is False

    assert math.hypot(
        robot.x - 135,
        robot.y - 75
    ) <= controller.goal_tolerance


def test_navigation_without_path():

    robot, controller = create_navigation()

    assert controller.start() is False
    assert controller.active is False
