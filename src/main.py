import pygame

from environment import (
    Environment,
    WIDTH,
    HEIGHT,
    CELL_SIZE,
    ROWS,
    COLS,
    MAP_X,
    MAP_Y,
    MAP_WIDTH,
    MAP_HEIGHT,
    BACKGROUND,
    PANEL_COLOR,
    PANEL_BORDER,
    TEXT_COLOR,
    MUTED_COLOR,
    ACCENT_COLOR
)

from path_planner import AStarPlanner
from robot import DifferentialDriveRobot
from navigation import NavigationController


pygame.init()

# Fonts

FONT = pygame.font.SysFont("Arial", 15)
SMALL_FONT = pygame.font.SysFont("Arial", 12)
TITLE_FONT = pygame.font.SysFont("Arial", 26, bold=True)
VALUE_FONT = pygame.font.SysFont("Arial", 23, bold=True)

# Colours

WHITE = (255, 255, 255)
GREEN = (30, 175, 105)
RED = (215, 65, 65)
BLUE = (40, 125, 225)
ORANGE = (225, 145, 30)
LIGHT_BLUE = (235, 244, 255)


# ==========================================
# ROBOT FUNCTIONS
# ==========================================

def create_robot(environment):

    row, col = environment.robot_start

    x = col * CELL_SIZE + CELL_SIZE / 2
    y = row * CELL_SIZE + CELL_SIZE / 2

    return DifferentialDriveRobot(x, y)


def world_to_grid(x, y):

    col = int(x // CELL_SIZE)
    row = int(y // CELL_SIZE)

    return row, col


def calculate_path(environment, planner, robot):

    start = world_to_grid(robot.x, robot.y)

    return planner.find_path(
        start,
        environment.goal,
        environment.obstacles
    )


# ==========================================
# UI HELPERS
# ==========================================

def draw_text(screen, text, x, y, font=FONT, color=TEXT_COLOR):

    surface = font.render(
        str(text),
        True,
        color
    )

    screen.blit(surface, (x, y))


def draw_panel(screen, rect):

    shadow = rect.move(0, 3)

    pygame.draw.rect(
        screen,
        (225, 231, 239),
        shadow,
        border_radius=12
    )

    pygame.draw.rect(
        screen,
        PANEL_COLOR,
        rect,
        border_radius=12
    )

    pygame.draw.rect(
        screen,
        PANEL_BORDER,
        rect,
        1,
        border_radius=12
    )


def draw_divider(screen, x, y, width):

    pygame.draw.line(
        screen,
        PANEL_BORDER,
        (x, y),
        (x + width, y),
        1
    )


def draw_metric(screen, label, value, x, y, color=TEXT_COLOR):

    draw_text(
        screen,
        label.upper(),
        x,
        y,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        value,
        x,
        y + 20,
        VALUE_FONT,
        color
    )


def draw_button(screen, rect, label, color):

    pygame.draw.rect(
        screen,
        color,
        rect,
        border_radius=7
    )

    pygame.draw.rect(
        screen,
        (255, 255, 255),
        rect,
        1,
        border_radius=7
    )

    text = FONT.render(
        label,
        True,
        WHITE
    )

    screen.blit(
        text,
        (
            rect.centerx - text.get_width() // 2,
            rect.centery - text.get_height() // 2
        )
    )


# ==========================================
# STATUS
# ==========================================

def get_status(navigator, path):

    if navigator.collision_detected:
        return "COLLISION DETECTED", RED

    if not path:
        return "NO VALID PATH", RED

    if navigator.completed:
        return "DESTINATION REACHED", GREEN

    if navigator.active:
        return "AUTONOMOUS NAVIGATION", BLUE

    return "SYSTEM READY", ORANGE


# ==========================================
# DASHBOARD
# ==========================================

def draw_dashboard(
    screen,
    environment,
    robot,
    navigator,
    path,
    buttons
):

    screen.fill(BACKGROUND)

    # Header

    draw_text(
        screen,
        "AUTONAV",
        28,
        18,
        TITLE_FONT,
        ACCENT_COLOR
    )

    draw_text(
        screen,
        "AUTONOMOUS MOBILE ROBOT NAVIGATION SIMULATOR",
        30,
        52,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        "2D GRID NAVIGATION  |  A* PATH PLANNING",
        925,
        34,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_divider(
        screen,
        25,
        82,
        1230
    )

    # ======================================
    # MAP PANEL
    # ======================================

    map_panel = pygame.Rect(
        20,
        100,
        790,
        570
    )

    draw_panel(
        screen,
        map_panel
    )

    draw_text(
        screen,
        "SIMULATION ENVIRONMENT",
        40,
        115,
        FONT
    )

    draw_text(
        screen,
        f"GRID: {ROWS} x {COLS}",
        690,
        117,
        SMALL_FONT,
        MUTED_COLOR
    )

    # Grid

    environment.draw(
        screen,
        path,
        robot
    )

    draw_text(
        screen,
        "Click a cell to add or remove an obstacle",
        40,
        655,
        SMALL_FONT,
        MUTED_COLOR
    )

    # ======================================
    # SIDEBAR
    # ======================================

    panel_x = 830
    panel_width = 425

    sidebar = pygame.Rect(
        panel_x,
        100,
        panel_width,
        570
    )

    draw_panel(
        screen,
        sidebar
    )

    # Robot status

    status, status_color = get_status(
        navigator,
        path
    )

    draw_text(
        screen,
        "ROBOT STATUS",
        panel_x + 24,
        117,
        SMALL_FONT,
        MUTED_COLOR
    )

    pygame.draw.circle(
        screen,
        status_color,
        (panel_x + 31, 155),
        6
    )

    draw_text(
        screen,
        status,
        panel_x + 47,
        144,
        FONT,
        status_color
    )

    draw_divider(
        screen,
        panel_x + 20,
        181,
        panel_width - 40
    )

    # Performance

    draw_text(
        screen,
        "KEY PERFORMANCE METRICS",
        panel_x + 24,
        199,
        FONT
    )

    draw_metric(
        screen,
        "Elapsed time",
        f"{navigator.elapsed_time:.1f} s",
        panel_x + 24,
        238
    )

    draw_metric(
        screen,
        "Actual distance",
        f"{navigator.actual_distance:.1f} px",
        panel_x + 220,
        238
    )

    draw_metric(
        screen,
        "Path efficiency",
        f"{navigator.efficiency:.1f}%",
        panel_x + 24,
        310,
        GREEN
    )

    draw_metric(
        screen,
        "Replanning events",
        navigator.replanning_count,
        panel_x + 220,
        310,
        ORANGE
    )

    draw_divider(
        screen,
        panel_x + 20,
        382,
        panel_width - 40
    )

    # Robot telemetry

    draw_text(
        screen,
        "ROBOT TELEMETRY",
        panel_x + 24,
        400,
        FONT
    )

    draw_text(
        screen,
        f"Position X: {robot.x:.1f} px",
        panel_x + 24,
        435,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        f"Position Y: {robot.y:.1f} px",
        panel_x + 220,
        435,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        f"Heading: {robot.theta * 57.2958:.1f} deg",
        panel_x + 24,
        465,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        f"Velocity: {robot.linear_velocity:.1f} px/s",
        panel_x + 220,
        465,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_divider(
        screen,
        panel_x + 20,
        505,
        panel_width - 40
    )

    # Environment summary

    draw_text(
        screen,
        "ENVIRONMENT",
        panel_x + 24,
        522,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        f"Obstacles: {len(environment.obstacles)}",
        panel_x + 24,
        546,
        FONT
    )

    draw_text(
        screen,
        f"Grid: {ROWS} x {COLS}",
        panel_x + 220,
        546,
        FONT
    )

    # Controls

    draw_button(
        screen,
        buttons["start"],
        "PAUSE" if navigator.active else "START NAVIGATION",
        (35, 145, 105) if navigator.active else BLUE
    )

    draw_button(
        screen,
        buttons["reset"],
        "RESET",
        (100, 120, 145)
    )

    # Footer

    draw_text(
        screen,
        "SPACE: Start / Pause",
        28,
        682,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        "R: Reset",
        225,
        682,
        SMALL_FONT,
        MUTED_COLOR
    )

    draw_text(
        screen,
        "LEFT CLICK: Add / Remove Obstacles",
        330,
        682,
        SMALL_FONT,
        MUTED_COLOR
    )


# ==========================================
# MAIN APPLICATION
# ==========================================

def main():

    # Adapt the window to the available display.

    display_info = pygame.display.Info()

    display_width = min(
        WIDTH,
        display_info.current_w
    )

    display_height = min(
        HEIGHT,
        max(600, display_info.current_h - 80)
    )

    window = pygame.display.set_mode(
        (display_width, display_height)
    )

    pygame.display.set_caption(
        "AUTONAV | Autonomous Robot Navigation"
    )

    # Fixed internal UI canvas.
    # It is scaled to fit the available window.

    canvas = pygame.Surface(
        (WIDTH, HEIGHT)
    )

    clock = pygame.time.Clock()

    environment = Environment()

    planner = AStarPlanner(
        ROWS,
        COLS
    )

    robot = create_robot(environment)

    navigator = NavigationController(
        robot,
        CELL_SIZE
    )

    navigator.set_obstacles(
        environment.obstacles,
        ROWS,
        COLS
    )

    path = calculate_path(
        environment,
        planner,
        robot
    )

    navigator.set_path(path)

    buttons = {
        "start": pygame.Rect(850, 605, 190, 38),
        "reset": pygame.Rect(1055, 605, 175, 38)
    }

    running = True

    while running:

        dt = min(
            clock.tick(60) / 1000,
            0.05
        )

        for event in pygame.event.get():

            if event.type == pygame.QUIT:

                running = False

            elif event.type == pygame.KEYDOWN:

                if event.key == pygame.K_SPACE:

                    if navigator.active:

                        navigator.stop()

                    elif path and not navigator.completed:

                        navigator.start()

                elif event.key == pygame.K_r:

                    robot = create_robot(environment)

                    navigator = NavigationController(
                        robot,
                        CELL_SIZE
                    )

                    navigator.set_obstacles(
                        environment.obstacles,
                        ROWS,
                        COLS
                    )

                    path = calculate_path(
                        environment,
                        planner,
                        robot
                    )

                    navigator.set_path(path)

            elif event.type == pygame.MOUSEBUTTONDOWN:

                if event.button == 1:

                    # Convert physical window coordinates
                    # into internal canvas coordinates.

                    mouse_x = int(
                        event.pos[0] * WIDTH / display_width
                    )

                    mouse_y = int(
                        event.pos[1] * HEIGHT / display_height
                    )

                    mouse_pos = (mouse_x, mouse_y)

                    # Start / Pause

                    if buttons["start"].collidepoint(mouse_pos):

                        if navigator.active:

                            navigator.stop()

                        elif path and not navigator.completed:

                            navigator.start()

                        continue

                    # Reset

                    if buttons["reset"].collidepoint(mouse_pos):

                        robot = create_robot(environment)

                        navigator = NavigationController(
                            robot,
                            CELL_SIZE
                        )

                        navigator.set_obstacles(
                            environment.obstacles,
                            ROWS,
                            COLS
                        )

                        path = calculate_path(
                            environment,
                            planner,
                            robot
                        )

                        navigator.set_path(path)

                        continue

                    # Obstacle placement

                    map_rect = pygame.Rect(
                        MAP_X,
                        MAP_Y,
                        MAP_WIDTH,
                        MAP_HEIGHT
                    )

                    if map_rect.collidepoint(mouse_pos):

                        row, col = environment.screen_to_grid(
                            mouse_x,
                            mouse_y
                        )

                        clicked_cell = (row, col)

                        current_robot_cell = world_to_grid(
                            robot.x,
                            robot.y
                        )

                        if (
                            0 <= row < ROWS
                            and 0 <= col < COLS
                            and clicked_cell != environment.goal
                            and clicked_cell != environment.robot_start
                            and clicked_cell != current_robot_cell
                        ):

                            was_active = navigator.active

                            if clicked_cell in environment.obstacles:

                                environment.obstacles.remove(
                                    clicked_cell
                                )

                            else:

                                if navigator.obstacle_overlaps_robot(clicked_cell):
                                    continue

                                environment.obstacles.add(
                                    clicked_cell
                                )

                            navigator.set_obstacles(
                                environment.obstacles,
                                ROWS,
                                COLS
                            )

                            path = calculate_path(
                                environment,
                                planner,
                                robot
                            )

                            navigator.stop()

                            navigator.set_path(
                                path,
                                is_replan=was_active
                            )

                            if was_active and path:

                                navigator.start()

        # Update navigation

        if navigator.active:

            navigator.update(dt)

        # Draw on internal canvas

        draw_dashboard(
            canvas,
            environment,
            robot,
            navigator,
            path,
            buttons
        )

        # Scale canvas to fit laptop display

        scaled_canvas = pygame.transform.smoothscale(
            canvas,
            (display_width, display_height)
        )

        window.blit(
            scaled_canvas,
            (0, 0)
        )

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()
