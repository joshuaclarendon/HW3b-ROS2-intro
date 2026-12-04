#!/usr/bin/env python3


from __future__ import annotations

import argparse
import math
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from homework_demo.nodes import run_control
from homework_demo.nodes import run_path_pub
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
import csv
import numpy as np


# ---------------------------------------------------------------------------
# Message / field configuration
# ---------------------------------------------------------------------------


# ---------------------------------------------------------------------------
# Overall node class
# ---------------------------------------------------------------------------
class Vehicle:
    def __init__(self, safety_radius: int, turn_radius: int, waypoint_radius: int):
        self.safety_radius = safety_radius
        self.turn_radius = turn_radius
        self.waypoint_radius = waypoint_radius

class PlannerNode:
    def __init__(self, x: float, y: float, cost: float, parent: int, heur_cost: float,
                 ) -> None:
        """Defines new class that contains information on the location of 
        each square in the location grid as well as how to get to each one.

        Args:
            x (float): Node easterly position (m).
            y (float): Node northerly position (m).
            cost (float): Cost to get to node (m).
            parent (int): Parent node id.
        """
        self.x = x
        self.y = y
        self.parent = parent
        self.cost = cost
        self.heur_cost = heur_cost

# ---------------------------------------------------------------------------
# Necessary node functions
# ---------------------------------------------------------------------------
class GridSpace:
    def __init__(self, max_x: int, max_y: int, min_x: int, min_y: int, step_size: int,
                 obstacles, quadcopter) -> None:
        self.step_size = step_size
        self.quadcopter = quadcopter
        self.max_x = max_x 
        self.max_y = max_y
        self.min_x = min_x
        self.min_y = min_y
        self.inflated_max_x = max_x + quadcopter.safety_radius
        self.inflated_max_y = max_y + quadcopter.safety_radius
        self.inflated_min_x = min_x - quadcopter.safety_radius
        self.inflated_min_y = min_y - quadcopter.safety_radius
        self.obstacles = obstacles
        self.visited_nodes = dict()
        self.unvisited_nodes = dict()

    def node_index(self, x, y):
        """Calculates the unique index number for a node using the nodes position 
        and grid boundaries.

        Args:
            x (float): Node easterly position (m).
            y (float): Node northerly position (m).
            step_size (float): Grid square size (m).
            min_x (float): Most west grid position (m).
            min_y (float): Most south grid position (m).
            max_x (float): Most east grid position (m).

        Returns:
            (int): Node index number.
        """
        return int((x - self.min_x + self.step_size) / self.step_size) + int((y - self.min_y)*(self.max_x-self.min_x)/(self.step_size**2))

class AStar:
    def __init__(self, grid: GridSpace, start, goal, desAlt):
        self.grid = grid
        self.goal = goal
        self.start = start
        self.desAlt = desAlt

    def find_dist(self, x1, y1, x2, y2):
            """Finds the Euclidean distance between two points.
    
            Args:
                x1 (float): Eastward position 1.
                y1 (float): Northward position 1.
                x2 (float): Eastward position 2.
                y2 (float): Northward position 2.
    
            Returns:
                (float): Euclidean distance between points.
                
            All units depndent on the units of the inputs.
            """
            return ((x1-x2)**2 + (y1-y2)**2)**0.5
    
    def heading(self, x1, x2, y1, y2):
            """Finds the heading of the path between two points.
            
                Args:
                    x1 (float): Eastward position 1.
                    y1 (float): Northward position 1.
                    x2 (float): Eastward position 2.
                    y2 (float): Northward position 2.
            
                Returns:
                    (float): Path heading (rad).
                """
            return math.atan2(y1-y2,x1-x2)
    
    def find_min_goal(self, x, y):
        min_heur_cost = 1e9
        min_id = -1
        for goal_node in self.goal_dict:
            temp_heur_cost = self.find_dist(x1=x, y1=y, x2=self.goal_dict[goal_node].x, y2=self.goal_dict[goal_node].y)
            if temp_heur_cost <= min_heur_cost:
                min_heur_cost = temp_heur_cost
                min_id = self.grid.node_index(self.goal_dict[goal_node].x, self.goal_dict[goal_node].y)
        return min_id
    
    def straight_line(self,x1,y1,x2,y2,step_size):
        """Constructs a straight line between 2 points for ray tracing.

        Args:
            x1 (float): Eastward position 1.
            y1 (float): Northward position 1.
            x2 (float): Eastward position 2.
            y2 (float): Northward position 2.
            step_size (float, optional): Ray tracing resolution (m). Defaults to STEP_SIZE.

        Returns:
            x_line (list): List of x-coordinates for line.
            y_line (list): List of y-coordinates for line.
        """
        
        # If the line is not straight up and down, line coordinates are
        # generated using the slope-intercept formula.
        if x2-x1 != 0:
            # Calculate slope.
            slope = (y2-y1)/(x2-x1)
            # Calculate y-intercept
            y_intercept = y1-slope*x1
            min_x = min([x1,x2])
            max_x = max([x1,x2])
            x_line = [min_x]
            curr_x = min_x
            # Creates list of x-coordinates.
            while(curr_x <= max_x):
                curr_x = curr_x + step_size
                x_line.append(curr_x)
            # Uses x-coordinates, slope, and y-intercept to calculate 
            # y-coordinates.
            y_line =  [round((x * slope + y_intercept)/step_size)*step_size for x in x_line]
        # If the line is straight up and down, line coordinates are generated using the formula
        # b = y, where b is some constant.
        if x2-x1 == 0:
            min_y = min([y1,y2])
            max_y = max([y1,y2])
            y_line = [min_y]
            curr_y = min_y
            # Creates list of y-coordinates.
            while(curr_y <= max_y):
                curr_y = curr_y + step_size
                y_line.append(curr_y)
            # Creates list of x-cordinates.
            x_line = [x1 for x in range(0,len(y_line))]
        return x_line, y_line 
    
    def find_min_id(self, node_dict, function='cost'):
        """Finds the node in a dictionary with the lowest cost.

        Args:
            node_dict (dictionary): Dictionary of nodes.
            step_size (float): Grid square size (m).
            min_x (float): Most west grid position (m).
            min_y (float): Most south grid position (m).
            max_x (float): Most east grid position (m).

        Returns:
            min_id (float): Index of node in the node dictionary with the lowest cost.
        """
        # Initialize loop variables.
        min_cost = 1e9
        min_id = -1
        # Iterates over every node in the provided node dictionary.
        for node_id in node_dict:
            node = node_dict[node_id]
            # If the current node cost is lower than the minimum node cost, update
            # the minimum cost and the minimum index.
            if function == 'heuristic':
                cost = node.heur_cost
            else:
                cost = node.cost
            if cost < min_cost:
                min_cost = node.heur_cost
                min_id = self.grid.node_index(node.x, node.y)
        return min_id

    def smooth_waypoints(self):
        """Smooth waypoints simplifies planned path to remove any redundant points under
        the assumption that robot is holonomic, and can freely move at any heading.

        Args:
            x_waypoints (list): List of waypoints eastward coordinates.
            y_waypoints (list): List of waypoints northward coordinates.
            min_x (float): Most west grid position w/ inflation (m).
            min_y (float): Most south grid position w/ inflation (m).
            max_x (float): Most east grid position w/ inflation (m).
            max_y (float): Most north grid position w/ inflation (m).
            obstacle_min_x (list): List of most West position of obstacles.
            obstacle_max_x (list): List of most East position of obstacles.
            obstacle_min_y (list): List of most South position of obstacles.
            obstacle_max_y (list): List of most North position of obstacles.
            vehicle_radius (float): Radius of UAV (m).
            step_size (float): Grid resolution (m).

        Returns:
            x_smooth (list): List of smoothed waypoints eastward coordinates.
            y_smooth (list): List of smoothed waypoints northward coordinates.
            cost (m): Cost of smoothed path.
        """
        
        # Initialize loop variables.
        x_prev = self.x_waypoints[0]
        y_prev = self.y_waypoints[0]
        x_smooth = [x_prev]
        y_smooth = [y_prev]
        cost = 0
        # Loop over each path waypoint.
        for i in range(1,len(self.x_waypoints)):
            # Tests the next waypoint in line.
            x_temp = self.x_waypoints[i]
            y_temp = self.y_waypoints[i]
            # Creates a line between the previous necessary waypoint and the current
            # temporary waypoint.
            x_line, y_line = self.straight_line(x_prev,y_prev,x_temp,y_temp, self.grid.step_size/4)
            j = 0
            no_obst = True
            # Does ray tracing on the current line segment. If the ray intersects
            # no objects then the current waypoint might be unnecessary. If the ray
            # does intersect an object then the previous waypointis deemed necessary
            # and it is added to the smoothed waypoint list.
            while j < len(x_line) and no_obst:
                x_test = x_line[j]
                y_test = y_line[j]
                if not self.collision_check(x_test,y_test):
                    no_obst = False
                j = j+1
            if not no_obst:
                x_smooth.append(self.x_waypoints[i-1])
                y_smooth.append(self.y_waypoints[i-1])
                # Updates smoothed path cost.
                cost = cost + self.find_dist(x_prev,y_prev,self.x_waypoints[i-1],self.y_waypoints[i-1])
                x_prev = self.x_waypoints[i-1]
                y_prev = self.y_waypoints[i-1]
        # Adds final waypoint to smoothed waypoint list and costs.
        #x_smooth.append(self.x_waypoints[len(self.x_waypoints)-1])
        #y_smooth.append(self.y_waypoints[len(self.y_waypoints)-1])
        x_line, y_line = self.straight_line(x_prev,y_prev,self.x_waypoints[-1],self.x_waypoints[-1], self.grid.step_size/4)
        j = 0
        no_obst = True
        # Does ray tracing on the current line segment. If the ray intersects
        # no objects then the current waypoint might be unnecessary. If the ray
        # does intersect an object then the previous waypointis deemed necessary
        # and it is added to the smoothed waypoint list.
        while j < len(x_line) and no_obst:
            x_test = x_line[j]
            y_test = y_line[j]
            if not self.collision_check(x_test,y_test):
                no_obst = False
            j = j+1
        if no_obst:
            x_smooth.pop(-1)
            y_smooth.pop(-1)
        x_smooth.append(self.x_waypoints[-1])
        y_smooth.append(self.y_waypoints[-1])
        cost = cost + self.find_dist(x_prev,y_prev,self.x_waypoints[len(self.x_waypoints)-1],self.y_waypoints[len(self.y_waypoints)-1])
        x_smooth.reverse()
        y_smooth.reverse()
        self.x_final = x_smooth
        self.y_final = y_smooth
        self.final_cost = cost
    
    def goal_dict_init(self):
        """Finds the node of each acceptable goal waypoint using the primary goal 
        position and the waypoint radius.

        Args:
            goal_x (float): Goal waypoint easterly position (m).
            goal_y (float): Goal waypoint northerly position (m).
            waypoint_radius (float): Radius the waypoint extends to (m).
            step_size (float): Grid square size (m).
            min_x (float): Most west grid position (m).
            min_y (float): Most south grid position (m).
            max_x (float): Most east grid position (m).

        Returns:
            goal (dict): Dictionary of all acceptable goal waypoints' nodes.
            goal_x_path (list): List of all goal waypoint easterly positions (m).
            goal_y_path (list): List of all goal waypoint northerly positions (m).
        """
        # Creates a list of all the acceptable positions of the final goal waypoint 
        # using the waypoint radius.
        goal_x_range = list(range(math.ceil((self.goal[0] - self.grid.quadcopter.waypoint_radius)/self.grid.step_size)*self.grid.step_size, 
                                  math.floor((self.goal[0] + self.grid.quadcopter.waypoint_radius)/self.grid.step_size)*self.grid.step_size, self.grid.step_size))
        goal_y_range = list(range(math.ceil((self.goal[1] - self.grid.quadcopter.waypoint_radius)/self.grid.step_size)*self.grid.step_size, 
                                  math.floor((self.goal[1] + self.grid.quadcopter.waypoint_radius)/self.grid.step_size)*self.grid.step_size, self.grid.step_size))
        # Initialize final value variables.
        goal = dict()
        goal_x_path = []
        goal_y_path = []
        # Iterates over every acceptable goal waypoint.
        for x in goal_x_range:
            for y in goal_y_range:
                # If the goal waypoint is within the waypoint radius, add the goal 
                # to the dictionary and its position to the two lists.
                if ((x-self.goal[0])**2 + (y-self.goal[1])**2)**0.5 <= self.grid.quadcopter.waypoint_radius:
                    goal_x_path.append(x)
                    goal_y_path.append(y)
                    goal_id = self.grid.node_index(x, y)
                    goal[goal_id] = PlannerNode(x, y, 1e9, 0, 1e9)
        self.goal_dict = goal
    
    def collision_check(self, node_x, node_y):
        """Checks if the vehicle will collide with an obstacle or grid boundaries
        at the current position.

        Args:
            
            node_x (float): Easterward position of UAV (m).
            node_y (float): Northward position of UAV (m).
            min_x (float): Most west grid position w/ inflation (m).
            min_y (float): Most south grid position w/ inflation (m).
            max_x (float): Most east grid position w/ inflation (m).
            max_y (float): Most north grid position w/ inflation (m).
            obstacle_min_x (list): List of most West position of obstacles.
            obstacle_max_x (list): List of most East position of obstacles.
            obstacle_min_y (list): List of most South position of obstacles.
            obstacle_max_y (list): List of most North position of obstacles.
            vehicle_radius (float): Radius of UAV (m).

        Returns:
            no_collision (Boolean): Boolean which shows if the vehicle has collided 
            with an obstacle or grid boundaries.
        """
        no_collision = True
        i = 0
        # While loop checks if the current x and y intersects any obstacle.
        if node_x <= self.grid.inflated_min_x or node_x >= self.grid.inflated_max_x or node_y >= self.grid.inflated_max_y or node_y <= self.grid.inflated_min_y:
            no_collision = False
        obstacle_min_x = self.grid.obstacles[0]
        obstacle_max_x = self.grid.obstacles[1]
        obstacle_min_y = self.grid.obstacles[2]
        obstacle_max_y = self.grid.obstacles[3]
        while(no_collision and i < len(obstacle_min_x)):
            obstacle_west = obstacle_min_x[i] - self.grid.quadcopter.safety_radius - self.grid.step_size
            obstacle_north = obstacle_max_y[i] + self.grid.quadcopter.safety_radius + self.grid.step_size
            obstacle_east = obstacle_max_x[i] + self.grid.quadcopter.safety_radius + self.grid.step_size
            obstacle_south = obstacle_min_y[i] - self.grid.quadcopter.safety_radius - self.grid.step_size
            if node_x >= obstacle_west and node_x <= obstacle_east and node_y <= obstacle_north and node_y >= obstacle_south:
                no_collision = False
            i = i + 1
        # Check if the UAV x and y exceeds the boundaries of the system.
        return no_collision
    
    def actual_waypoints(self):
        actual_x = [(x-1) * self.grid.step_size for x in self.x_final]
        actual_y = [(y-1) * self.grid.step_size for y in self.y_final]
        actual_z = [-self.desAlt] * len(actual_x)
        self.actual = [actual_x, actual_y, actual_z]
        run_path_pub(self.actual)
        
    
    def solver(self):
        # First develop the obstacle and goal dictionaries, as well as their East and 
        # North coordinates to plot later.
        #self.goal_dict_init()
        # Initialize visited and unvisited nodes dictionaries.
        goal_dict = dict()
        goal_id = self.grid.node_index(self.goal[0], self.goal[1])
        goal_dict[goal_id] = PlannerNode(self.goal[0], self.goal[1], 1e9, 0, 1e9)
        self.goal_dict = goal_dict
        visited = dict()
        unvisited = dict()
        # Find heuristic cost to closest goal node.
        goal_node = self.goal_dict[self.find_min_goal(self.start[0], self.start[1])]
        start_heur_cost = self.find_dist(goal_node.x, goal_node.y, self.start[0], self.start[1])
        # Find starting point node and add it to the unvisited dictionary.
        first_node = PlannerNode(self.start[0], self.start[1], 0, -1, start_heur_cost)
        first_node_id = self.grid.node_index(first_node.x, first_node.y)
        unvisited[first_node_id] = first_node
        z=0
        # Main Dijkstra loop.
        while self.find_min_id(self.goal_dict, 'cost') == -1:
            z = z+1
            # Finds the node in the unvisited dictionay with the lowest cost to test.
            current_node_id = self.find_min_id(unvisited, 'heuristic')
            current_node = unvisited[current_node_id]
            # Adds the node to the visited dictionary and removes it from unvisited.
            visited[current_node_id] = current_node
            del unvisited[current_node_id]
            # Iterates over every 8-connected neighbor to the current node, 
            # only if the node is not a goal node.
            if current_node_id not in self.goal_dict:
                neighbors = [-1,0,1]
                neighbors_step = [neighbor * self.grid.step_size for neighbor in neighbors]
                for i in neighbors_step:
                    for j in neighbors_step:
                        # Initializes values for the temporary "neighbor" node.
                        temp_x = current_node.x + i
                        temp_y = current_node.y + j
                        temp_goal_node = self.find_min_goal(temp_x, temp_y)
                        temp_id = self.grid.node_index(temp_x, temp_y)
                        temp_dist = self.find_dist(temp_x, temp_y, current_node.x, current_node.y)
                        temp_cost = current_node.cost + temp_dist
                        heur_cost = temp_cost + self.find_dist(temp_x, temp_y, self.goal_dict[temp_goal_node].x, 
                                                               self.goal_dict[temp_goal_node].y)
                        temp_node = PlannerNode(temp_x, temp_y, temp_cost, current_node_id,heur_cost)
                        # If the tested temporary node is not the current node, has not
                        # already been visited, is within the bounds of the grid, and
                        # is not in conflict with an obstacle, the loop does further
                        # testing on the temporary node.
                        if ((temp_dist == self.grid.step_size) and temp_id not in visited and self.collision_check(temp_x, temp_y)):
                            # If the node is in the unvisited dictionary already but 
                            # has a lower cost than the node in unvisited, or the
                            # node is simply not in the unvisited dictionar, add the
                            # temporary node to unvisited.
                            if temp_id in unvisited:
                                if temp_node.cost < unvisited[temp_id].cost:
                                    unvisited[temp_id] = temp_node
                            if temp_id not in unvisited:
                                unvisited[temp_id] = temp_node
                            # If the node is in the goal dictionary and has a lower cost 
                            # than the node in the goal dictionary, then it updates the
                            # node's information in the goal dictionary.
                            if temp_id in self.goal_dict:
                                if temp_node.cost < self.goal_dict[temp_id].cost:
                                    self.goal_dict[temp_id] = temp_node
        
        # Finds the goal waypoint with the minimum cost.
        min_goal_id = self.find_min_id(self.goal_dict, 'cost')
        goal_node = self.goal_dict[min_goal_id]
        # Initialize path finder loop variables.
        path_id = goal_node.parent
        path_x = [goal_node.x]
        path_y = [goal_node.y]
        # Iterates over every node in the Dijkstra path and adds it to the path_x
        # and path_y lists to plot.
        while visited[path_id].parent != -1:
            path_x.append(visited[path_id].x)
            path_y.append(visited[path_id].y)
            path_id = visited[path_id].parent
        path_x.append(self.start[0])
        path_y.append(self.start[1])
        # Removes additional redundant waypoints. This final simplification modifies
        # the path so the UAV can fly in any direction. Should be the shortest possible
        # path.
        self.x_waypoints = path_x
        self.y_waypoints = path_y
        self.smooth_waypoints()
        self.actual_waypoints()
        
    def plot(self):
        with open("flight_log_20261204_201457.csv", mode="r", newline="", encoding="utf-8") as file:
            reader = csv.reader(file)
            next(reader, None)  # Skips the first row
            data = list(reader)
        fig, ax = plt.subplots()
        transposed_data = [list(col) for col in zip(*data)]
        actual_x = np.array(transposed_data[1])
        actual_y = np.array(transposed_data[2])
        actual_z = np.array(transposed_data[3])
        speed = np.array([float(speed_i) for speed_i in transposed_data[4][1:]])
        elev = np.array([float(z) for z in actual_z])
        max_speed = np.max(speed)
        max_elev = np.round(np.max(elev),3)
        min_elev = np.round(np.min(elev),3)
        print("Max speed is " + str(np.round(max_speed,2)) + " m/s")
        speed = speed[speed != max_speed]
        second_max_speed = np.max(speed)
        print("2nd highest speed is " + str(np.round(second_max_speed,2)) + " m/s")
        print("Max elevation is " + str(max_elev) + " m")
        print("Min elevation is " + str(min_elev) + " m")
        figurative_x = [(float(x_l) - float(actual_x[0]))*2 + 1 for x_l in actual_x]
        figurative_y = [(float(y_l) - float(actual_y[0]))*2 + 1 for y_l in actual_y]
        plt.title("A* Post Disaster Path Finder 2D Plot") # Plot labels.
        plt.xlabel("East Position (m)")
        plt.ylabel("North Position (m)")
        dot_rad = 0.5 **2 * np.pi
        # Plot outer boundary.
        boundary = patches.Rectangle(xy=(self.grid.min_x, self.grid.min_y), width=self.grid.max_x-self.grid.min_x, height=self.grid.max_y-self.grid.min_y, 
                                    facecolor='blue', alpha=0.25)
        ax.add_patch(boundary)
        # Plot costs.
        plt.text(1, 1, 'Smoothed path is ' + str(round(self.final_cost,2)) + 'm') # Path text.
        # Plot obstacles.
        for h in range(0,len(self.grid.obstacles[0])):
            obstacle_west = self.grid.obstacles[0][h] - self.grid.step_size
            obstacle_north = self.grid.obstacles[3][h] + self.grid.step_size
            obstacle_east = self.grid.obstacles[1][h] + self.grid.step_size
            obstacle_south = self.grid.obstacles[2][h] - self.grid.step_size
            obstacle = patches.Rectangle(xy=(obstacle_east, obstacle_south), width=obstacle_west-obstacle_east, height=obstacle_north-obstacle_south, 
                                facecolor='black', alpha=1)
            ax.add_patch(obstacle)
        # Plot goal waypoint.
        # Plot paths.
        ax.plot(self.x_final, self.y_final, color='orange', label='Smooth Final Path')
        for h in range(0,len(self.x_final)):
            if h == 0:
                obstacle = patches.Circle(xy=(self.x_final[h], self.y_final[h]), radius = 0.5, facecolor='orange', label = "Waypoint Acceptance Radius")
            else:
                obstacle = patches.Circle(xy=(self.x_final[h], self.y_final[h]), radius = 0.5, facecolor='orange')
            ax.add_patch(obstacle)
        goal = patches.Rectangle(xy=(self.goal[0]-self.grid.step_size/2,self.goal[1]-self.grid.step_size/2),width=self.grid.step_size,height=self.grid.step_size,facecolor='green',label="Goal Waypoint")
        ax.add_patch(goal)
        ax.plot(figurative_x, figurative_y, color='blue', label='Actual Path')
        ax.scatter(self.start[0], self.start[0], color='red', label='Start Position')
        ax.set_box_aspect(1)
        ax.legend()
        plt.show()
        

   
# ---------------------------------------------------------------------------
# Main Dijkstra script
# ---------------------------------------------------------------------------

