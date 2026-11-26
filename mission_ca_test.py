#!/usr/bin/env python3
"""CA trajectory coordination test.

Step 1: drone1 (0,-4)→(0,0)  ||  drone0 (-4,-2)→(4,-2)   CA yields at (0,-2)
Step 2: drone1 (0,0)→(0,4)   ||  drone2 (-4,3)→(4,3)     CA yields at (0,3)

Launch:
  ./launch_as2.bash -w config/world_collision_test.yaml -n drone0,drone1,drone2
  python3 mission_ca_test.py -s
"""

import argparse
import sys
import threading

import rclpy
from as2_python_api.drone_interface import DroneInterface
from as2_python_api.modules.collision_avoidance_module import CollisionAvoidanceModule

HEIGHT = 1.5
SPEED = 0.8
DRONE1_SPEED = 0.4
SAFETY_DIST = 1.5


class CaDrone(DroneInterface):
    def __init__(self, drone_id, verbose=False, use_sim_time=False):
        super().__init__(drone_id, verbose=verbose, use_sim_time=use_sim_time)
        self.collision_avoidance = CollisionAvoidanceModule(drone=self)


def arm_and_takeoff(drone):
    drone.arm()
    drone.offboard()
    drone.takeoff(height=HEIGHT, speed=0.7)


def run_parallel(*fns):
    """Run each fn() in its own thread and wait for all to finish."""
    threads = [threading.Thread(target=fn) for fn in fns]
    for t in threads: t.start()
    for t in threads: t.join()


def main():
    parser = argparse.ArgumentParser(description='CA trajectory coordination test')
    parser.add_argument('-v', '--verbose', action='store_true', default=False)
    parser.add_argument('-s', '--use_sim_time', action='store_true', default=False)
    args = parser.parse_args()

    rclpy.init()

    drone0 = CaDrone('drone0', verbose=args.verbose, use_sim_time=args.use_sim_time)
    drone1 = CaDrone('drone1', verbose=args.verbose, use_sim_time=args.use_sim_time)
    drone2 = CaDrone('drone2', verbose=args.verbose, use_sim_time=args.use_sim_time)

    run_parallel(
        lambda: arm_and_takeoff(drone0),
        lambda: arm_and_takeoff(drone1),
        lambda: arm_and_takeoff(drone2),
    )

    input("\n[Step 1] drone1 → (0,0)  |  drone0 → (4,-2).  Press Enter to start...")
    run_parallel(
        lambda: drone1.collision_avoidance(0.0,  0.0, HEIGHT, DRONE1_SPEED, SAFETY_DIST),
        lambda: drone0.collision_avoidance(4.0, -2.0, HEIGHT, SPEED,        SAFETY_DIST),
    )

    input("\n[Step 2] drone1 → (0,4)  |  drone2 → (4,3).   Press Enter to start...")
    run_parallel(
        lambda: drone1.collision_avoidance(0.0, 4.0, HEIGHT, DRONE1_SPEED, SAFETY_DIST),
        lambda: drone2.collision_avoidance(4.0, 3.0, HEIGHT, SPEED,        SAFETY_DIST),
    )

    run_parallel(
        lambda: drone0.land(speed=0.4),
        lambda: drone1.land(speed=0.4),
        lambda: drone2.land(speed=0.4),
    )

    drone0.shutdown()
    drone1.shutdown()
    drone2.shutdown()
    rclpy.shutdown()
    sys.exit(0)


if __name__ == '__main__':
    main()
