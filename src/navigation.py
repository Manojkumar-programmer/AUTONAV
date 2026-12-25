import math


class NavigationController:

    def __init__(self, robot, cell_size=30):

        self.robot = robot
        self.cell_size = cell_size

        self.path = []
        self.waypoint_index = 0

        self.waypoint_tolerance = 8.0
        self.goal_tolerance = 10.0

        self.linear_gain = 2.5
        self.angular_gain = 3.0
        self.max_linear_speed = 85.0

        self.active = False
        self.completed = False
        self.collision_detected = False

        self.obstacles = set()
        self.rows = 20
        self.cols = 25

        self.max_step_distance = 3.0

        # Performance metrics
        self.elapsed_time = 0.0
        self.actual_distance = 0.0
        self.planned_distance = 0.0
        self.replanning_count = 0

    def calculate_path_distance(self, path):

        if not path or len(path) < 2:
            return 0.0

        distance = 0.0

        for i in range(1, len(path)):

            row1, col1 = path[i - 1]
            row2, col2 = path[i]

            distance += math.hypot(
                (col2 - col1) * self.cell_size,
                (row2 - row1) * self.cell_size
            )

        return distance

    @property
    def efficiency(self):
        """
        Estimated path efficiency.

        Compares the planned route distance against
        the actual distance travelled.

        This becomes a meaningful final measurement
        when navigation is completed.
        """

        if self.actual_distance <= 0:
            return 0.0

        return min(
            100.0,
            (self.planned_distance / self.actual_distance) * 100
        )

    @property
    def remaining_distance_estimate(self):

        return max(
            0.0,
            self.planned_distance - self.actual_distance
        )

    @property
    def distance_overrun(self):

        return max(
            0.0,
            self.actual_distance - self.planned_distance
        )

    @property
    def average_speed(self):

        if self.elapsed_time <= 0:
            return 0.0

        return self.actual_distance / self.elapsed_time

    def reset_metrics(self):

        self.elapsed_time = 0.0
        self.actual_distance = 0.0
        self.planned_distance = 0.0
        self.replanning_count = 0

    def set_path(self, path, is_replan=False):

        self.path = path or []
        self.waypoint_index = 0

        self.active = False
        self.completed = False
        self.collision_detected = False

        route_distance = self.calculate_path_distance(
            self.path
        )

        if is_replan:

            self.replanning_count += 1

            # Preserve distance already travelled
            self.planned_distance = (
                self.actual_distance + route_distance
            )

        else:

            self.planned_distance = route_distance

        self.robot.stop()

    def set_obstacles(self, obstacles, rows=20, cols=25):

        self.obstacles = set(obstacles)
        self.rows = rows
        self.cols = cols

    def grid_to_world(self, cell):

        row, col = cell

        x = col * self.cell_size + self.cell_size / 2
        y = row * self.cell_size + self.cell_size / 2

        return x, y

    def start(self):

        if len(self.path) < 2:
            return False

        self.active = True
        self.completed = False

        self.waypoint_index = 1

        return True

    def stop(self):

        self.active = False
        self.robot.stop()

    @staticmethod
    def normalize_angle(angle):

        return (angle + math.pi) % (2 * math.pi) - math.pi

    def check_collision(self, x, y):

        radius = self.robot.radius

        if (
            x - radius < 0
            or y - radius < 0
            or x + radius > self.cols * self.cell_size
            or y + radius > self.rows * self.cell_size
        ):
            return True

        for row, col in self.obstacles:

            left = col * self.cell_size
            right = left + self.cell_size

            top = row * self.cell_size
            bottom = top + self.cell_size

            closest_x = max(left, min(x, right))
            closest_y = max(top, min(y, bottom))

            distance = math.hypot(
                x - closest_x,
                y - closest_y
            )

            if distance < radius:
                return True

        return False

    def obstacle_overlaps_robot(self, cell, extra_clearance=1.0):
        row, col = cell

        left = col * self.cell_size
        right = left + self.cell_size
        top = row * self.cell_size
        bottom = top + self.cell_size

        closest_x = max(left, min(self.robot.x, right))
        closest_y = max(top, min(self.robot.y, bottom))

        distance = math.hypot(
            self.robot.x - closest_x,
            self.robot.y - closest_y
        )

        return distance < self.robot.radius + extra_clearance

    def safe_robot_update(self, dt):

        if dt <= 0:
            return True

        estimated_distance = (
            abs(self.robot.linear_velocity) * dt
        )

        steps = max(
            1,
            math.ceil(
                estimated_distance / self.max_step_distance
            )
        )

        step_dt = dt / steps

        for _ in range(steps):

            old_x = self.robot.x
            old_y = self.robot.y
            old_theta = self.robot.theta

            self.robot.update(step_dt)

            if self.check_collision(
                self.robot.x,
                self.robot.y
            ):

                self.robot.x = old_x
                self.robot.y = old_y
                self.robot.theta = old_theta

                self.robot.stop()

                self.active = False
                self.collision_detected = True

                return False

            movement = math.hypot(
                self.robot.x - old_x,
                self.robot.y - old_y
            )

            self.actual_distance += movement

        return True

    def update(self, dt):

        if not self.active or self.completed:
            self.robot.stop()
            return

        if dt <= 0:
            return

        self.elapsed_time += dt

        if not self.path or self.waypoint_index >= len(self.path):

            self.robot.stop()
            self.active = False

            return

        goal_x, goal_y = self.grid_to_world(
            self.path[-1]
        )

        goal_distance = math.hypot(
            goal_x - self.robot.x,
            goal_y - self.robot.y
        )

        if goal_distance <= self.goal_tolerance:

            self.robot.stop()
            self.active = False
            self.completed = True

            return

        target = self.path[self.waypoint_index]

        target_x, target_y = self.grid_to_world(target)

        dx = target_x - self.robot.x
        dy = target_y - self.robot.y

        distance = math.hypot(dx, dy)

        if distance <= self.waypoint_tolerance:

            self.waypoint_index += 1

            if self.waypoint_index >= len(self.path):

                self.robot.stop()
                self.active = False
                self.completed = True

            return

        desired_heading = math.atan2(dy, dx)

        heading_error = self.normalize_angle(
            desired_heading - self.robot.theta
        )

        angular_command = (
            self.angular_gain * heading_error
        )

        if abs(heading_error) > math.pi / 2:

            linear_command = 0.0

        else:

            linear_command = min(
                self.linear_gain * distance,
                self.max_linear_speed
            )

            linear_command *= max(
                0.0,
                math.cos(heading_error)
            )

        half_base = self.robot.wheel_base / 2

        left_velocity = (
            linear_command - angular_command * half_base
        )

        right_velocity = (
            linear_command + angular_command * half_base
        )

        max_wheel = self.robot.max_velocity

        scale = max(
            1.0,
            abs(left_velocity) / max_wheel,
            abs(right_velocity) / max_wheel
        )

        self.robot.set_wheel_velocities(
            left_velocity / scale,
            right_velocity / scale
        )

        self.safe_robot_update(dt)
