#!/usr/bin/env python3
from homework_demo.A_star import Vehicle, GridSpace, AStar
from homework_demo.vehicle_adapter import run_vehicle_adapter


if __name__ == "__main__":
    obstacle_min_x = [3, 3]
    obstacle_max_x = [3, 5]
    obstacle_min_y = [1, 5]
    obstacle_max_y = [4, 5]
    obstacles = [obstacle_min_x, obstacle_max_x, obstacle_min_y, obstacle_max_y]
    quadcopter = Vehicle(safety_radius=0, turn_radius=0, waypoint_radius=0)
    grid = GridSpace(max_x=7,max_y=7,min_x=0,min_y=0,step_size=0.5,obstacles=obstacles,quadcopter=quadcopter)
    path_planner = AStar(grid=grid,start=[1,1], goal=[6,6], desAlt=2)
    path_planner.solver()
    path_planner.plot()
    #run_vehicle_adapter()
    #