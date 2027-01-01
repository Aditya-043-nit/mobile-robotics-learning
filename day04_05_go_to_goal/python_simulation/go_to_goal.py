import math
from robot import Robot
from go_to_goal_controller.controller import GoToGoalController
from visualization import plot_trajectory

# 1. Robot and Goal Configuration

# Initial robot pose
x = 0.0
y = 0.0
theta = 0.0

# Target position
goal_x = 5.0
goal_y = 4.0


# 2. Error Calculations

def calculate_errors(x, y, theta, goal_x, goal_y):

    # Distance between robot and goal
    e_d = math.sqrt(
        (goal_x - x)**2 + (goal_y - y)**2
    )

    # Desired heading towards goal
    theta_d = math.atan2(
        goal_y - y,
        goal_x - x
    )

    # Heading error
    e_theta = theta_d - theta

    # Normalize heading error to [-pi, pi]
    e_theta = math.atan2(
        math.sin(e_theta),
        math.cos(e_theta)
    )

    return e_d, e_theta

# 3. Proportional Controller

def calculate_velocity(e_d, e_theta):

    # Controller gains
    K_theta = 2.0
    K_d = 0.5

    # Maximum velocities
    max_omega = 1.0
    max_v = 0.5

    # Calculate velocity commands
    omega = K_theta * e_theta
    v = K_d * e_d * math.cos(e_theta)

    # Apply velocity limits
    v = max(-max_v, min(v, max_v))
    omega = max(-max_omega, min(omega, max_omega))

    return v, omega

# 4. Main Program

def main():

    robot = Robot()
    controller = GoToGoalController()
    trajectory_x = []
    trajectory_y = []

    goal_x = -3.0
    goal_y = 4.0

    dt = 0.05
    tolerance = 0.0005
    step = 0
    total_step =10000

    while step < total_step:
        x,y,theta = robot.get_pose()

        # Calculate errors
        e_d, e_theta = calculate_errors(
            x, y, theta, goal_x, goal_y
        )

        if e_d < tolerance:
            print("Goal reached")
            break

        v, omega = controller.compute_velocity(x,y,theta,goal_x,goal_y)

        robot.update(v,omega,dt)

        trajectory_x.append(robot.x)
        trajectory_y.append(robot.y)

        step +=1

    x,y,theta = robot.get_pose()

    print("\n----- Final Robot State -----")
    print(f"Position: ({x:.3f}, {y:.3f})")
    print(f"Orientation: {theta:.3f} rad")
    print(f"Distance to goal: {e_d:.4f} m")
    print(f"Total steps: {step}")
    plot_trajectory(
    trajectory_x,
    trajectory_y,
    goal_x,
    goal_y
    )


if __name__ == "__main__":
    main()
