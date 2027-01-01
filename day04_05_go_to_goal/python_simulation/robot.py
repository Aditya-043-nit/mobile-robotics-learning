
import math


class Robot:

    def __init__(self, x=0.0, y=0.0, theta=math.radians(0)):

        # Initialize robot pose
        self.x = x
        self.y = y
        self.theta = theta

    def update(self, v, omega, dt):

        # TODO 1: Update x position
        self.x += v*math.cos(self.theta)*dt

        # TODO 2: Update y position
        self.y += v*math.sin(self.theta)*dt

        # TODO 3: Update orientation
        self.theta += omega*dt

        # TODO 4: Normalize orientation
        self.theta = math.atan2(math.sin(self.theta),math.cos(self.theta))

    def get_pose(self):

        return self.x, self.y, self.theta


robot = Robot()

robot.update(v=1.0, omega=0.5, dt=0.1)

print(robot.get_pose())
