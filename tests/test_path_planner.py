import sys
from pathlib import Path

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "src")
)

from path_planner import AStarPlanner


def test_basic_path():

    planner = AStarPlanner(20, 25)

    path = planner.find_path((2, 2), (5, 5), set())

    assert path is not None
    assert path[0] == (2, 2)
    assert path[-1] == (5, 5)
    assert len(path) == 7


def test_obstacle_avoidance():

    planner = AStarPlanner(10, 10)

    obstacles = {
        (2, 3),
        (3, 3),
        (4, 3)
    }

    path = planner.find_path((3, 2), (3, 4), obstacles)

    assert path is not None

    for cell in path:
        assert cell not in obstacles


def test_unreachable_goal():

    planner = AStarPlanner(5, 5)

    obstacles = {
        (0, 1),
        (1, 0),
        (1, 2),
        (2, 1)
    }

    path = planner.find_path((1, 1), (4, 4), obstacles)

    assert path is None


def test_start_equals_goal():

    planner = AStarPlanner(5, 5)

    path = planner.find_path((2, 2), (2, 2), set())

    assert path == [(2, 2)]


def test_invalid_position():

    planner = AStarPlanner(5, 5)

    path = planner.find_path((-1, 0), (4, 4), set())

    assert path is None


# Robot footprint tests

def test_unsafe_start_position():

    planner = AStarPlanner(
        10, 10,
        robot_radius=13,
        cell_size=25
    )

    obstacles = {(2, 3)}

    path = planner.find_path(
        (2, 2),
        (5, 5),
        obstacles
    )

    assert path is None


def test_unsafe_goal_position():

    planner = AStarPlanner(
        10, 10,
        robot_radius=13,
        cell_size=25
    )

    obstacles = {(2, 3)}

    path = planner.find_path(
        (5, 5),
        (2, 4),
        obstacles
    )

    assert path is None


def test_narrow_passage_rejected():

    planner = AStarPlanner(
        7, 7,
        robot_radius=13,
        cell_size=25
    )

    obstacles = {
        (2, col) for col in range(7)
    } | {
        (4, col) for col in range(7)
    }

    path = planner.find_path(
        (3, 1),
        (3, 5),
        obstacles
    )

    assert path is None


def test_environment_boundary_clearance():

    planner = AStarPlanner(
        5, 5,
        robot_radius=13,
        cell_size=25
    )

    path = planner.find_path(
        (0, 2),
        (3, 3),
        set()
    )

    assert path is None


def test_safe_path_respects_robot_footprint():

    planner = AStarPlanner(
        10, 10,
        robot_radius=13,
        cell_size=25
    )

    obstacles = {
        (3, 4),
        (4, 4),
        (5, 4)
    }

    path = planner.find_path(
        (2, 2),
        (7, 7),
        obstacles
    )

    assert path is not None

    for cell in path:
        assert planner.cell_is_safe(cell, obstacles)


def test_replanning_after_obstacle_insertion():

    planner = AStarPlanner(10, 10)

    start = (3, 2)
    goal = (3, 4)

    original_path = planner.find_path(
        start,
        goal,
        set()
    )

    assert original_path is not None

    new_obstacles = {
        (3, 3)
    }

    updated_path = planner.find_path(
        start,
        goal,
        new_obstacles
    )

    assert updated_path is not None
    assert updated_path != original_path

    for cell in updated_path:
        assert cell not in new_obstacles
