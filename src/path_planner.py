import heapq
import math
import random


class AStarPlanner:

    def __init__(self, rows, cols, robot_radius=11.0, cell_size=25.0):
        self.rows = rows
        self.cols = cols
        self.robot_radius = float(robot_radius)
        self.cell_size = float(cell_size)
        self.safety_margin = 1.0
        self.search_number = 0

    def heuristic(self, current, goal):
        return (
            abs(current[0] - goal[0])
            + abs(current[1] - goal[1])
        )

    def cell_is_safe(self, cell, obstacles):

        row, col = cell

        center_x = (col + 0.5) * self.cell_size
        center_y = (row + 0.5) * self.cell_size

        radius = self.robot_radius + self.safety_margin

        if (
            center_x - radius < 0
            or center_y - radius < 0
            or center_x + radius > self.cols * self.cell_size
            or center_y + radius > self.rows * self.cell_size
        ):
            return False

        for obstacle_row, obstacle_col in obstacles:

            left = obstacle_col * self.cell_size
            right = left + self.cell_size
            top = obstacle_row * self.cell_size
            bottom = top + self.cell_size

            closest_x = max(left, min(center_x, right))
            closest_y = max(top, min(center_y, bottom))

            distance = math.hypot(
                center_x - closest_x,
                center_y - closest_y
            )

            if distance < radius:
                return False

        return True

    def get_neighbors(self, node, obstacles):

        row, col = node

        directions = [
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1)
        ]

        neighbors = []

        for dr, dc in directions:

            neighbor = (row + dr, col + dc)

            nr, nc = neighbor

            if not (0 <= nr < self.rows):
                continue

            if not (0 <= nc < self.cols):
                continue

            if not self.cell_is_safe(neighbor, obstacles):
                continue

            neighbors.append(neighbor)

        return neighbors

    def find_path(self, start, goal, obstacles):

        obstacles = set(obstacles)
        rng = random.Random(self.search_number)
        self.search_number += 1

        for position in (start, goal):

            row, col = position

            if not (
                0 <= row < self.rows
                and 0 <= col < self.cols
            ):
                return None

        if not self.cell_is_safe(start, obstacles):
            return None

        if not self.cell_is_safe(goal, obstacles):
            return None

        if start == goal:
            return [start]

        open_set = []

        heapq.heappush(
            open_set,
            (self.heuristic(start, goal), rng.random(), start)
        )

        came_from = {}
        g_score = {start: 0}

        while open_set:

            _, _, current = heapq.heappop(open_set)

            if current == goal:

                path = [current]

                while current in came_from:
                    current = came_from[current]
                    path.append(current)

                return path[::-1]

            for neighbor in self.get_neighbors(current, obstacles):

                tentative_g = g_score[current] + 1

                if tentative_g < g_score.get(
                    neighbor,
                    float("inf")
                ):

                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g

                    f_score = (
                        tentative_g
                        + self.heuristic(neighbor, goal)
                    )

                    heapq.heappush(
                        open_set,
                        (f_score, rng.random(), neighbor)
                    )

        return None
