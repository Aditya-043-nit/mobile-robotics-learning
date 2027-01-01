
import matplotlib.pyplot as plt


def plot_trajectory(trajectory_x, trajectory_y, goal_x, goal_y):

    # 1. Plot robot trajectory
    plt.plot(
        trajectory_x,
        trajectory_y,
        label="Robot trajectory",
        linewidth=2
    )

    # 2. Mark starting position
    plt.scatter(
        trajectory_x[0],
        trajectory_y[0],
        color="green",
        marker="o",
        s=100,
        label="Start"
    )

    # 3. Mark goal position
    plt.scatter(
        goal_x,
        goal_y,
        color="red",
        marker="*",
        s=200,
        label="Goal"
    )

    # 4. Mark final robot position
    plt.scatter(
        trajectory_x[-1],
        trajectory_y[-1],
        color="blue",
        marker="x",
        s=100,
        label="Final position"
    )

    # 5. Add plot details
    plt.xlabel("X Position (m)")
    plt.ylabel("Y Position (m)")
    plt.title("Go-To-Goal Robot Trajectory")

    plt.grid(True)
    plt.legend()
    plt.axis("equal")

    plt.show()
