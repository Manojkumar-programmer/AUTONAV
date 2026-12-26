# AUTONAV – Autonomous Mobile Robot Navigation Simulator

AUTONAV is a Python-based 2D simulation of an autonomous mobile robot navigating through a grid-based environment. It demonstrates path planning, differential-drive robot motion, obstacle avoidance, collision detection and dynamic path replanning.

The simulator allows users to create obstacles interactively and observe how the robot calculates and follows an updated route to reach its destination.

## Project Overview

The project simulates a differential-drive mobile robot operating in a 2D grid environment.

The robot starts from a predefined position and navigates towards a target location using the A* path-planning algorithm. During navigation, users can add or remove obstacles, allowing the navigation controller to calculate a new route.

**Environment configuration:**
- Grid size: 20 × 25
- Cell size: 25 pixels
- Robot model: Differential-drive mobile robot
- Path-planning algorithm: A*
- Navigation: Autonomous waypoint following
- Simulation framework: Pygame

## Key Features

### 1. A* Path Planning
- Calculates a route between the robot's starting position and destination.
- Uses Manhattan distance as its heuristic.
- Uses four-directional grid movement.
- Considers obstacles and robot footprint clearance when planning paths.

### 2. Differential-Drive Robot Simulation
- Simulates a two-wheel differential-drive robot.
- Calculates linear and angular velocity from wheel velocities.
- Updates robot position and orientation using differential-drive kinematics.
- Applies wheel velocity limits.

### 3. Autonomous Navigation
- Follows the planned route through successive waypoints.
- Adjusts robot heading towards the next waypoint.
- Controls linear and angular motion.
- Stops when the destination is reached.

### 4. Dynamic Obstacle Handling
- Add or remove obstacles using the mouse.
- Recalculate the route when the environment changes.
- Resume navigation using the updated route when possible.

### 5. Collision Detection
- Checks the robot's footprint against obstacles.
- Checks collisions with environment boundaries.
- Uses smaller movement integration steps to reduce the chance of passing through obstacles.
- Stops the robot when a collision is detected.

### 6. Performance Monitoring

The dashboard displays:
- Elapsed navigation time
- Actual distance travelled
- Estimated path efficiency
- Number of replanning events
- Robot position and heading
- Linear velocity
- Number of obstacles

## Technologies Used

| Technology | Purpose |
|---|---|
| Python | Application development |
| Pygame | 2D simulation and graphical interface |
| A* Algorithm | Grid-based path planning |
| Differential-drive kinematics | Robot motion modelling |
| Pytest | Automated testing |
| Git and GitHub | Version control and project hosting |

## Project Architecture

```text
AUTONAV/
│
├── src/
│   ├── main.py
│   ├── environment.py
│   ├── navigation.py
│   ├── path_planner.py
│   └── robot.py
│
├── tests/
│   ├── test_metrics.py
│   ├── test_navigation.py
│   ├── test_path_planner.py
│   └── test_robot.py
│
├── screenshots/
│   ├── system_ready.png
│   ├── autonomous_navigation.png
│   └── collision_detected.png
│
├── demo/
│   └── autonav_demo.webm
│
├── README.md
├── requirements.txt
└── .gitignore
```

### Main Modules

| File | Responsibility |
|---|---|
| `main.py` | Main application, simulation loop, dashboard and user interactions |
| `environment.py` | Grid environment, obstacles, destination and rendering |
| `path_planner.py` | A* path-planning algorithm |
| `robot.py` | Differential-drive robot model and motion calculations |
| `navigation.py` | Waypoint navigation, collision checking, replanning and performance metrics |

## Installation and Setup

### Prerequisites

- Python 3.10 or later
- pip
- Git

### 1. Clone the repository

```bash
git clone https://github.com/Manojkumar-programmer/AUTONAV.git
cd AUTONAV
```

### 2. Create a virtual environment

```bash
python3 -m venv venv
```

### 3. Activate the virtual environment

Linux / Ubuntu:

```bash
source venv/bin/activate
```

### 4. Install dependencies

```bash
pip install pygame pytest
```

## Running the Simulator

Run:

```bash
python src/main.py
```

The AUTONAV simulation dashboard will open.

## Simulation Controls

| Control | Action |
|---|---|
| `SPACE` | Start or pause autonomous navigation |
| `R` | Reset the robot and navigation controller |
| Left mouse click on a grid cell | Add or remove an obstacle |
| Start Navigation button | Start or pause navigation |
| Reset button | Reset the simulation |

Obstacles can also be added or removed while the robot is navigating. The simulator recalculates the route when the environment changes.

## Automated Testing

The project includes automated tests covering:

- A* path planning
- Obstacle avoidance
- Unreachable destinations
- Robot footprint clearance
- Differential-drive motion
- Navigation start and completion
- Collision handling
- Path replanning
- Navigation performance metrics

Run the tests using:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest -v
```

The current test suite contains 33 tests.

## Project Screenshots

### 1. System Ready

![AUTONAV System Ready](screenshots/system_ready.png)

### 2. Autonomous Navigation

![AUTONAV Autonomous Navigation](screenshots/autonomous_navigation.png)

### 3. Collision Detected

![AUTONAV Collision Detected](screenshots/collision_detected.png)

## Project Demonstration

A 40-second demonstration of the simulator:

[Watch or download the AUTONAV demonstration video](demo/autonav_demo.webm)

## Current Limitations

- This is a 2D software simulation, not a physical mobile robot implementation.
- The environment uses a predefined grid rather than real-world sensor mapping.
- Obstacle positions are entered manually by the user.
- The simulator does not currently implement SLAM, ROS 2 or physical robot hardware integration.
- The navigation and collision behaviour are evaluated within the simulated environment.

## Future Scope

- Integrate the navigation system with ROS 2.
- Implement the simulation in Gazebo.
- Introduce simulated range sensors for obstacle detection.
- Explore real-time mapping and localization.
- Test navigation algorithms on a physical differential-drive robot.

## Author

**Manojkumar M**

Mechatronics Engineer

GitHub: [Manojkumar-programmer](https://github.com/Manojkumar-programmer)

---

*AUTONAV – Exploring autonomous mobile robot navigation through simulation.*
