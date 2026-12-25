import math
import pygame

ROWS = 20
COLS = 25
CELL_SIZE = 25

WIDTH = 1280
HEIGHT = 700

MAP_X = 105
MAP_Y = 150

MAP_WIDTH = COLS * CELL_SIZE
MAP_HEIGHT = ROWS * CELL_SIZE

# Light modern theme
BACKGROUND = (242, 246, 251)
PANEL_COLOR = (255, 255, 255)
PANEL_BORDER = (224, 231, 240)
WHITE = (255, 255, 255)
GRID_BACKGROUND = (250, 252, 255)
GRID_COLOR = (222, 230, 239)

OBSTACLE_COLOR = (232, 83, 88)
ROBOT_COLOR = (40, 125, 230)
GOAL_COLOR = (35, 190, 125)
PATH_COLOR = (245, 174, 45)

TEXT_COLOR = (37, 52, 73)
MUTED_COLOR = (125, 140, 160)
ACCENT_COLOR = (40, 125, 230)


class Environment:

    def __init__(self):

        self.obstacles = set()
        self.robot_start = (2, 2)
        self.goal = (17, 22)

    def grid_to_screen(self, row, col):

        x = MAP_X + col * CELL_SIZE + CELL_SIZE // 2
        y = MAP_Y + row * CELL_SIZE + CELL_SIZE // 2

        return x, y

    def screen_to_grid(self, x, y):

        col = (x - MAP_X) // CELL_SIZE
        row = (y - MAP_Y) // CELL_SIZE

        return int(row), int(col)

    def draw(self, screen, path=None, robot=None):

        map_rect = pygame.Rect(
            MAP_X,
            MAP_Y,
            MAP_WIDTH,
            MAP_HEIGHT
        )

        pygame.draw.rect(
            screen,
            GRID_BACKGROUND,
            map_rect
        )

        # Grid lines

        for col in range(COLS + 1):

            x = MAP_X + col * CELL_SIZE

            pygame.draw.line(
                screen,
                GRID_COLOR,
                (x, MAP_Y),
                (x, MAP_Y + MAP_HEIGHT),
                1
            )

        for row in range(ROWS + 1):

            y = MAP_Y + row * CELL_SIZE

            pygame.draw.line(
                screen,
                GRID_COLOR,
                (MAP_X, y),
                (MAP_X + MAP_WIDTH, y),
                1
            )

        # Obstacles

        for row, col in self.obstacles:

            rect = pygame.Rect(
                MAP_X + col * CELL_SIZE + 3,
                MAP_Y + row * CELL_SIZE + 3,
                CELL_SIZE - 6,
                CELL_SIZE - 6
            )

            pygame.draw.rect(
                screen,
                OBSTACLE_COLOR,
                rect,
                border_radius=5
            )

            pygame.draw.rect(
                screen,
                (205, 57, 65),
                rect,
                1,
                border_radius=5
            )

        # Navigation path

        if path:

            points = [
                self.grid_to_screen(row, col)
                for row, col in path
            ]

            if len(points) > 1:

                pygame.draw.lines(
                    screen,
                    (255, 231, 184),
                    False,
                    points,
                    7
                )

                pygame.draw.lines(
                    screen,
                    PATH_COLOR,
                    False,
                    points,
                    3
                )

            for point in points[1:-1]:

                pygame.draw.circle(
                    screen,
                    (255, 255, 255),
                    point,
                    4
                )

                pygame.draw.circle(
                    screen,
                    PATH_COLOR,
                    point,
                    3,
                    1
                )

        # Destination

        goal_x, goal_y = self.grid_to_screen(
            self.goal[0],
            self.goal[1]
        )

        pygame.draw.circle(
            screen,
            (210, 247, 230),
            (goal_x, goal_y),
            12
        )

        pygame.draw.circle(
            screen,
            GOAL_COLOR,
            (goal_x, goal_y),
            8
        )

        pygame.draw.circle(
            screen,
            WHITE,
            (goal_x, goal_y),
            3
        )

        # Robot

        if robot is not None:

            x = MAP_X + robot.x
            y = MAP_Y + robot.y

            center = (int(x), int(y))

            # Shadow

            pygame.draw.circle(
                screen,
                (205, 214, 225),
                (center[0] + 2, center[1] + 3),
                robot.radius + 2
            )

            # Robot body

            pygame.draw.circle(
                screen,
                ROBOT_COLOR,
                center,
                robot.radius
            )

            pygame.draw.circle(
                screen,
                (20, 85, 170),
                center,
                robot.radius,
                2
            )

            # Direction indicator

            end_x = x + robot.radius * math.cos(robot.theta)
            end_y = y + robot.radius * math.sin(robot.theta)

            pygame.draw.line(
                screen,
                WHITE,
                center,
                (int(end_x), int(end_y)),
                3
            )

            pygame.draw.circle(
                screen,
                WHITE,
                center,
                3
            )

        # Map border

        pygame.draw.rect(
            screen,
            PANEL_BORDER,
            map_rect,
            1
        )
