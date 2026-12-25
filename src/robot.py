import math
import pygame


class DifferentialDriveRobot:

    def __init__(self, x, y):

        self.x = float(x)
        self.y = float(y)

        self.theta = 0.0

        self.left_velocity = 0.0
        self.right_velocity = 0.0

        self.wheel_base = 24.0

        self.radius = 11

        self.max_velocity = 90.0

        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

    def set_wheel_velocities(self, left, right):

        self.left_velocity = max(
            -self.max_velocity,
            min(left, self.max_velocity)
        )

        self.right_velocity = max(
            -self.max_velocity,
            min(right, self.max_velocity)
        )

    def update(self, dt):

        vl = self.left_velocity
        vr = self.right_velocity

        # Differential-drive kinematics
        self.linear_velocity = (vr + vl) / 2

        self.angular_velocity = (
            vr - vl
        ) / self.wheel_base

        # Update position
        self.x += (
            self.linear_velocity
            * math.cos(self.theta)
            * dt
        )

        self.y += (
            self.linear_velocity
            * math.sin(self.theta)
            * dt
        )

        # Update orientation
        self.theta += self.angular_velocity * dt

        # Normalize angle
        self.theta = (
            self.theta + math.pi
        ) % (2 * math.pi) - math.pi

    def stop(self):

        self.set_wheel_velocities(0, 0)

    def draw(self, screen):

        center = (int(self.x), int(self.y))

        pygame.draw.circle(
            screen,
            (50, 150, 255),
            center,
            self.radius
        )

        # Direction indicator
        end_x = self.x + self.radius * math.cos(self.theta)
        end_y = self.y + self.radius * math.sin(self.theta)

        pygame.draw.line(
            screen,
            (255, 255, 255),
            center,
            (int(end_x), int(end_y)),
            3
        )
