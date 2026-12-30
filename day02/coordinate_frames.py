import math

def rotate_point(x,y,theta):
    x_new = x*math.cos(theta) - y*math.sin(theta)
    y_new = x*math.sin(theta) + y*math.cos(theta)
    return x_new , y_new

def local_to_world(x_robot, y_robot, theta,
                   x_local, y_local):

    x_world = x_robot + x_local*math.cos(theta) - y_local*math.sin(theta)
    y_world = y_robot + x_local*math.sin(theta) + y_local*math.cos(theta)

    return x_world, y_world

def world_to_local(x_robot, y_robot, theta,
                   x_world, y_world):

    x_local = (x_world - x_robot) * math.cos(theta) + (y_world - y_robot) * math.sin(theta)
    y_local = -(x_world - x_robot) * math.sin(theta) + (y_world - y_robot) * math.cos(theta)

    return x_local, y_local

x_robot = 2
y_robot = 3
theta = math.pi/2

x_local = 2
y_local = 0

print(world_to_local(2,3,math.pi/2,2,5))
print(local_to_world(x_robot,y_robot,theta,x_local,y_local))
print(rotate_point(2, 0, math.pi/2))