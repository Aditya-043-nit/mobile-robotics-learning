def forwward_kinematics(v_left,v_right,wheel_separation):
    v = (v_right + v_left)/2
    w = (v_right - v_left)/wheel_separation
    return v, w


def inverse_kinematics(v,w,wheel_separation):
    v_right = v + w*wheel_separation/2
    v_left = v - w*wheel_separation/2
    return v_left , v_right


def wheel_angular_velocity(linear_velocity, radius):
    w = linear_velocity/radius
    return w

v_left = -0.2
v_right = -0.1
wheel_separation = 0.30
v = 0.075
w = 0.1666667



print(forwward_kinematics(v_left,v_right,wheel_separation))
print(inverse_kinematics(v,w,wheel_separation))
print(wheel_angular_velocity(v,0.05))