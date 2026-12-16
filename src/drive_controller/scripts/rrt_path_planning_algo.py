# 1. We know start as some you know coordinate in 3 dimensions probably
# 2. We know the goal as the region so we take the centre of the goal and the radius 
# 3. We want the robot to travel by rrt algorithm from starting to finish right.
# 4. We can clearly say that if the point is inside the goal region that means robot has successfully reached the goal, the goal region is circle so we use the equation: (x1 - xc)^2 + (y1 - yc)^2 - radius *2 is equal to zero or not where x1,y1 is the point's coordinates and xc,yc is the centre of the circle
# 5. For RRT Algorithm i have to define the eta, the parameter p which is between of course less than one, we will take 0.2 let's say and then we have the max iterations right we can say let's say uh i don't know 100, so in 100 iterations if the robot doesn't reaches the goal region that means the algo will say no path found

import random

start = (0,0)
#obstacle_region
x1 = 1
y1 = 1
x2 = 5
y2 = 1
x3 = 5
y3 = 5
x4 = 1
y4 = 5
obstacle_region = [(x1,y1), (x2,y2), (x3,y3),(x4,y4)]

def steer(q_near, eta, q_rand, d):
    x = q_near[0] + eta * (q_rand[0] - q_near[0]) / d
    y = q_near[1] + eta * (q_rand[1] - q_near[1]) / d    

    q_new = (x,y)
    return q_new

def obstacle_hit_check(boundary, point):
    if (((point[0] >= boundary[0][0]) and (point[0] <= boundary[1][0])) and ((point[1] >= boundary[0][1]) and (point[1] <= boundary[2][1]))):
        return 1

    else:
        return 0

def goal_hit(xc, yc, r, x, y):
    if ((x - xc)**2 + (y - yc)**2 <= r**2):
        return 1
    else:
        return 0


def rrt_algo(eta, iterations, xc, yc, r, goal_bias):
    
    path = [start]
    parent = [None]
    
    for i in range(iterations-1):
    
        dice  = random.random()
    
        if (dice > goal_bias):
    
            # q_random = uniformly sampled point from the coordinate grid
            x = random.randint(0,10)
            y = random.randint(0,10)

            q_random = (x,y)

            # Loop through each of the coordinates in the path list and find the euclidean distance of q_random to each of them right
            distance = []
            for p in path:
                d = ((p[0] - q_random[0])**2 + (p[1] - q_random[1])**2)**0.5
                distance.append(d)

            # Select the minimum distance and call that specific point from which you found that distance as q_near right

            index = distance.index(min(distance))

            # We name that distance we found in the above step as d.
            d = min(distance)

            # If d is greater than eta then we steer otherwise q_rand is our q_new
            if (d > eta):
                q_new = steer(path[index], eta, q_random, d)
            else:
                q_new = q_random

            # We now have q_new

            # now we check the coordinates of q_new to that of any obstacle using conditions that like if it's x coordinate is greater than or minim than the any respective obstacle region

            if (obstacle_hit_check(obstacle_region, q_new) == 1):
                continue

            # Only if it's not in any obstacle region we proceed otherwise we repeat the above process to find another q_new
            else:
                path.append(q_new)
                parent.append(index)   

            # Now we add q_new to path list, and proceed with the next iteration until the last iteration is there

        else:
            q_random = (xc, yc)

            # Loop through each of the coordinates in the path list and find the euclidean distance of q_random to each of them right
            distance = []
            for p in path:
                d = ((p[0] - q_random[0])**2 + (p[1] - q_random[1])**2)**0.5
                distance.append(d)

            # Select the minimum distance and call that specific point from which you found that distance as q_near right

            index = distance.index(min(distance))

            # We name that distance we found in the above step as d.
            d = min(distance)

            # If d is greater than eta then we steer otherwise q_rand is our q_new
            if (d > eta):
                q_new = steer(path[index], eta, q_random, d)
            else:
                q_new = q_random

            # We now have q_new

            # now we check the coordinates of q_new to that of any obstacle using conditions that like if it's x coordinate is greater than or minim than the any respective obstacle region

            if (obstacle_hit_check(obstacle_region, q_new) == 1):
                continue

            # Only if it's not in any obstacle region we proceed otherwise we repeat the above process to find another q_new
            else:
                path.append(q_new)
                parent.append(index)   

            # Now we add q_new to path list, and proceed with the next iteration until the last iteration is there

        if goal_hit(xc, yc, r, path[-1][0], path[-1][1]) == 1:
            return path, parent

    return path, None

import matplotlib.pyplot as plt
import matplotlib.patches as patches

def extract_path(path, parent):
    route, k = [], len(path) - 1
    while k is not None:
        route.append(path[k])
        k = parent[k]
    return route[::-1]

def animate(path, parent, xc, yc, r):
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.set_aspect('equal')
    ax.add_patch(patches.Rectangle((1, 1), 4, 4, color='gray', alpha=0.7, label='obstacle'))
    ax.add_patch(patches.Circle((xc, yc), r, color='green', alpha=0.3, label='goal'))
    ax.plot(*start, 'bo', markersize=8, label='start')
    ax.legend(loc='upper left')

    for k in range(1, len(path)):
        p = path[parent[k]]
        ax.plot([p[0], path[k][0]], [p[1], path[k][1]], 'c-', linewidth=0.8)
        ax.plot(*path[k], 'k.', markersize=3)
        ax.set_title(f"RRT: {k} nodes")
        plt.pause(0.01)

    route = extract_path(path, parent)
    ax.plot([q[0] for q in route], [q[1] for q in route], 'r-', linewidth=2.5, label='path')
    ax.legend(loc='upper left')
    plt.grid(True)
    plt.show()


path, parent = rrt_algo(0.5, 500, 8, 8, 0.5, 0.2)
if parent:
    animate(path, parent, 8, 8, 0.5)
else:
    print("No path found")
