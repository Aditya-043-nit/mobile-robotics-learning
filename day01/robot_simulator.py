import math
import matplotlib.pyplot as plt

def forward_kinematics(v_left, v_right, L):
    v = (v_right+v_left)/2
    w = (v_right-v_left)/L
    return v , w

def update_pose(x, y, theta, v, omega, dt):
    x = x + v*math.cos(theta)*dt
    y = y + v*math.sin(theta)*dt
    theta = theta + omega*dt
    return x, y, theta

def limit_wheel_velocities(v_left, v_right, max_speed):
    if (v_left==v_right==0):
        return 0.0, 0.0
    s = min(1, max_speed/max(abs(v_left),abs(v_right)))
    v_left = s * v_left
    v_right = s * v_right
    return v_left , v_right

def simulate_robot():
    x = 0.0
    y = 0.0
    theta = 0.0
    v_left = 0.1
    v_right = 0.2
    sep = 0.3
    dt = 0.05
    step = 200
    v_max = 0.5

    x_history = [x]
    y_history = [y]

    for i in range(step):
        v_left , v_right = limit_wheel_velocities(v_left,v_right,v_max)
        v,w = forward_kinematics(v_left,v_right,sep)
        x,y,theta = update_pose(x,y,theta,v,w,dt)
        x_history.append(x)
        y_history.append(y)

    print("Final robot pose:")
    print(f"x = {x:.4f} m")
    print(f"y = {y:.4f} m")
    print(f"theta = {theta:.4f} rad")

    print("Trajectory points:", len(x_history))

    return x_history , y_history

if __name__ == "__main__":
    x_history,y_history = simulate_robot()
    plt.figure(figsize=(8, 8))

    plt.plot(x_history, y_history, label="Robot trajectory")

    plt.scatter(x_history[0], y_history[0], label="Start")
    plt.scatter(x_history[-1], y_history[-1], label="End")

    plt.xlabel("X position (m)")
    plt.ylabel("Y position (m)")
    plt.title("Differential Drive Robot Trajectory")

    plt.axis("equal")
    plt.grid()
    plt.legend()
    plt.show()
