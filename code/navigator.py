#!/usr/bin/env python

import rospy
import numpy as np
import heapq
import math
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Twist
from gazebo_msgs.srv import GetModelState

# Global map storage
map_data = None
map_info = None

def inflate_obstacles(grid, radius_cells=8):
    # Make obstacles bigger so robot stays away from walls
    inflated = np.copy(grid)
    height, width = grid.shape
    for y in range(height):
        for x in range(width):
            if grid[y, x] == 100:
                for dy in range(-radius_cells, radius_cells+1):
                    for dx in range(-radius_cells, radius_cells+1):
                        ny, nx = y+dy, x+dx
                        if 0 <= ny < height and 0 <= nx < width:
                            inflated[ny, nx] = 100
    return inflated

def map_callback(msg):
    global map_data, map_info
    raw = np.array(msg.data).reshape((msg.info.height, msg.info.width))
    map_data = inflate_obstacles(raw, radius_cells=8)
    map_info = msg.info
    rospy.loginfo("Map received and inflated.")

def get_robot_position():
    # Use Gazebo state service to get exact robot position
    rospy.wait_for_service('/gazebo/get_model_state')
    try:
        get_state = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        state = get_state('mobile_base', 'world')
        x = state.pose.position.x
        y = state.pose.position.y
        q = state.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        return x, y, yaw
    except rospy.ServiceException as e:
        rospy.logerr("Failed to get robot state: %s" % e)
        return 0.0, 0.0, 0.0

def world_to_cell(wx, wy):
    # Convert world coordinates to grid cell
    x = int((wx - map_info.origin.position.x) / map_info.resolution)
    y = int((wy - map_info.origin.position.y) / map_info.resolution)
    return x, y

def cell_to_world(cx, cy):
    # Convert grid cell to world coordinates
    wx = map_info.origin.position.x + (cx + 0.5) * map_info.resolution
    wy = map_info.origin.position.y + (cy + 0.5) * map_info.resolution
    return wx, wy

def is_free(x, y):
    # Check if a cell is free
    height, width = map_data.shape
    if x < 0 or x >= width or y < 0 or y >= height:
        return False
    return map_data[y, x] == 0

def heuristic(a, b):
    # Euclidean distance
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)

def astar(start_cell, goal_cell):
    # A* on the occupancy grid
    open_list = []
    heapq.heappush(open_list, (0, start_cell))
    came_from = {}
    g_score = {start_cell: 0}

    while open_list:
        current = heapq.heappop(open_list)[1]

        if current == goal_cell:
            # Reconstruct path
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start_cell)
            path.reverse()
            return path

        # Check 8 neighbors
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0:
                    continue
                nx, ny = current[0]+dx, current[1]+dy
                neighbor = (nx, ny)

                if not is_free(nx, ny):
                    continue

                move_cost = 1.414 if dx != 0 and dy != 0 else 1.0
                tentative_g = g_score[current] + move_cost

                if neighbor not in g_score or tentative_g < g_score[neighbor]:
                    g_score[neighbor] = tentative_g
                    f = tentative_g + heuristic(neighbor, goal_cell)
                    heapq.heappush(open_list, (f, neighbor))
                    came_from[neighbor] = current

    return None

def follow_path(path, pub):
    # Simple proportional controller to follow A* path
    rate = rospy.Rate(10)
    cmd = Twist()

    for cell in path[::3]:  # skip every 3 cells to smooth path
        wx, wy = cell_to_world(cell[0], cell[1])

        while not rospy.is_shutdown():
            rx, ry, ryaw = get_robot_position()

            dx = wx - rx
            dy = wy - ry
            dist = math.sqrt(dx**2 + dy**2)

            if dist < 0.2:
                break

            angle_to_goal = math.atan2(dy, dx)
            angle_error = angle_to_goal - ryaw

            # Normalize angle to [-pi, pi]
            while angle_error > math.pi:
                angle_error -= 2*math.pi
            while angle_error < -math.pi:
                angle_error += 2*math.pi

            # Slow down if turning sharply
            if abs(angle_error) > 0.5:
                cmd.linear.x = 0.1
            else:
                cmd.linear.x = min(0.3, 0.5 * dist)

            cmd.angular.z = 1.0 * angle_error
            pub.publish(cmd)
            rate.sleep()

    # Stop robot
    cmd.linear.x = 0.0
    cmd.angular.z = 0.0
    pub.publish(cmd)

def main():
    rospy.init_node('navigator')
    rospy.Subscriber('/map', OccupancyGrid, map_callback)
    pub = rospy.Publisher('/cmd_vel_mux/input/navi', Twist, queue_size=10)

    rospy.loginfo("Waiting for map...")
    while map_data is None and not rospy.is_shutdown():
        rospy.sleep(0.5)
    rospy.loginfo("Map received. Ready.")

    while not rospy.is_shutdown():
        try:
            coords = raw_input("Enter x y: ")
            gx, gy = map(float, coords.strip().split())

            rx, ry, _ = get_robot_position()
            rospy.loginfo("Robot at (%.2f, %.2f)" % (rx, ry))

            start_cell = world_to_cell(rx, ry)
            goal_cell = world_to_cell(gx, gy)

            rospy.loginfo("Planning path from %s to %s" % (str(start_cell), str(goal_cell)))

            path = astar(start_cell, goal_cell)

            if path is None:
                rospy.loginfo("No path found to (%.2f, %.2f)" % (gx, gy))
                continue

            rospy.loginfo("Path found with %d steps. Following..." % len(path))
            follow_path(path, pub)
            rospy.loginfo("Goal reached!")

        except ValueError:
            rospy.loginfo("Invalid input. Enter two numbers e.g: 1.5 2.0")
        except EOFError:
            break

if __name__ == '__main__':
    main()
