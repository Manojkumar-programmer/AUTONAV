import sys
from pathlib import Path

SRC_DIR = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC_DIR))

from robot import DifferentialDriveRobot
from navigation import NavigationController


def create_navigator():
    robot = DifferentialDriveRobot(75, 75)
    return NavigationController(robot, 30)


def test_path_distance():

    navigator = create_navigator()

    path = [
        (2, 2),
        (2, 3),
        (2, 4),
        (3, 4)
    ]

    assert navigator.calculate_path_distance(path) == 90


def test_empty_path_distance():

    navigator = create_navigator()

    assert navigator.calculate_path_distance([]) == 0


def test_initial_planned_distance():

    navigator = create_navigator()

    path = [
        (2, 2),
        (2, 3),
        (2, 4)
    ]

    navigator.set_path(path)

    assert navigator.planned_distance == 60


def test_replanning_count():

    navigator = create_navigator()

    navigator.set_path([
        (2, 2),
        (2, 3),
        (2, 4)
    ])

    navigator.set_path(
        [(2, 2), (3, 2), (3, 3)],
        is_replan=True
    )

    assert navigator.replanning_count == 1


def test_actual_distance():

    navigator = create_navigator()

    navigator.robot.set_wheel_velocities(30, 30)
    navigator.safe_robot_update(0.1)

    assert navigator.actual_distance > 0


def test_efficiency():

    navigator = create_navigator()

    navigator.planned_distance = 100
    navigator.actual_distance = 125

    assert navigator.efficiency == 80


def test_efficiency_never_exceeds_100():

    navigator = create_navigator()

    navigator.planned_distance = 150
    navigator.actual_distance = 100

    assert navigator.efficiency == 100


def test_remaining_distance():

    navigator = create_navigator()

    navigator.planned_distance = 200
    navigator.actual_distance = 75

    assert navigator.remaining_distance_estimate == 125


def test_remaining_distance_never_negative():

    navigator = create_navigator()

    navigator.planned_distance = 100
    navigator.actual_distance = 150

    assert navigator.remaining_distance_estimate == 0


def test_distance_overrun():

    navigator = create_navigator()

    navigator.planned_distance = 100
    navigator.actual_distance = 125

    assert navigator.distance_overrun == 25


def test_average_speed():

    navigator = create_navigator()

    navigator.elapsed_time = 10
    navigator.actual_distance = 200

    assert navigator.average_speed == 20


def test_average_speed_with_zero_time():

    navigator = create_navigator()

    assert navigator.average_speed == 0


def test_reset_metrics():

    navigator = create_navigator()

    navigator.elapsed_time = 10
    navigator.actual_distance = 200
    navigator.planned_distance = 250
    navigator.replanning_count = 3

    navigator.reset_metrics()

    assert navigator.elapsed_time == 0
    assert navigator.actual_distance == 0
    assert navigator.planned_distance == 0
    assert navigator.replanning_count == 0

