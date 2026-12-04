#!/usr/bin/env python3
from homework_demo.A_star import Vehicle, GridSpace, AStar
#from homework_demo.vehicle_adapter import run_vehicle_adapter
from homework_demo.PID_controller import run_PID_pub
#from homework_demo.nodes import run_velo_command

if __name__ == "__main__":
    run_PID_pub(stopping_dist = 0.25, P = 0.05, dt = 0.1, vel_max = 0.7)
    