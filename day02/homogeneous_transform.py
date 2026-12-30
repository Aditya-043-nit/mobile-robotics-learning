import numpy as np
import math

def transformation_matrix(x, y, theta):

    T = [[math.cos(theta), -math.sin(theta), x], [math.sin(theta), math.cos(theta), y], [0, 0, 1]]

    return np.array(T, dtype=float)


def transform_point(T, x_local, y_local):

    x_world, y_world,z = T @ np.transpose([x_local, y_local, 1])
    return x_world, y_world

def compose_transforms(T1, T2):
    T = T1 @ T2
    return T

T = transformation_matrix(2, 3, math.pi/2)

print(T)
print(transform_point(T, 2, 0))

T_map_base = transformation_matrix(2, 3, math.pi/2)

T_base_laser = transformation_matrix(0.2, 0.1, 0)

T_map_laser = compose_transforms(T_map_base, T_base_laser)

print(T_map_laser)

obstacle_world = transform_point(T_map_laser, 2, 0)

print("Obstacle in world:", obstacle_world)