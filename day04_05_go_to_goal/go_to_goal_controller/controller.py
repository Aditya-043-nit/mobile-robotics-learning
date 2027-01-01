import math

class GoToGoalController:

    def __init__(self):
        self.K_d = 0.5
        self.K_theta = 2.0
        self.max_v = 0.5
        self.max_omega = 1.0

    
    def compute_velocity(self, x, y, theta, goal_x, goal_y):

        # 1. Calculate distance error
        e_d = math.sqrt(
            (goal_x - x)**2 + (goal_y - y)**2
        )

        # 2. Calculate desired heading
        theta_d = math.atan2(
            goal_y - y,
            goal_x - x
        )

        # 3. Calculate and normalize heading error
        e_theta = theta_d - theta

        e_theta = math.atan2(
            math.sin(e_theta),
            math.cos(e_theta)
        )

        # 4. Calculate velocity commands
        # v = self.K_d * e_d * math.cos(e_theta)
        omega = self.K_theta * e_theta

        # Rotate in place if target is behind the robot
        if abs(e_theta) > math.pi / 2:
            v = 0.0
        else:
            v = self.K_d * e_d * math.cos(e_theta)


        # 5. Apply velocity limits
        v = max(-self.max_v, min(v, self.max_v))
        omega = max(-self.max_omega, min(omega, self.max_omega))

        return v, omega

controller = GoToGoalController()

v, omega = controller.compute_velocity(
    0, 0, 0,
    5, 4
)

print("Linear velocity:", v)
print("Angular velocity:", omega)
