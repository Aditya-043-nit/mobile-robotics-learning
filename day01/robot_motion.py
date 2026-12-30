import math

# parameters related to motion
v = 0.5
w = 0.2
dt = 0.1
steps = 10

#initial pose
x = 0.0
y = 0.0
theta = 0.0


for i in range(steps):
    x = x + v*math.cos(theta)*dt
    y = y + v*math.sin(theta)*dt
    theta = theta + w*dt
    print(f"x: {x}, y: {y}, theta: {theta}")
    



