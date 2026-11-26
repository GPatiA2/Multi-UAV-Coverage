#!/usr/bin/env python3

# Copyright 2024 Universidad Politécnica de Madrid
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Simple mission for a single drone."""

__authors__ = 'Rafael Perez-Segui'
__copyright__ = 'Copyright (c) 2024 Universidad Politécnica de Madrid'
__license__ = 'BSD-3-Clause'

import argparse
from time import sleep

from as2_python_api.drone_interface import DroneInterface
import rclpy

TAKE_OFF_HEIGHT = 1.0  # Height in meters
TAKE_OFF_SPEED = 1.0  # Max speed in m/s
SLEEP_TIME = 0.5  # Sleep time between behaviors in seconds
SPEED = 1.0  # Max speed in m/s
HEIGHT = 1.0  # Height in meters
DIM = 2.0
PATH = [
    [-DIM, DIM, HEIGHT],
    [-DIM, -DIM, HEIGHT],
    [DIM, -DIM, HEIGHT],
    [DIM, DIM, HEIGHT]
]
LAND_SPEED = 0.5  # Max speed in m/s


def drone_start(drone_interface: DroneInterface) -> bool:
    """
    Take off the drone.

    :param drone_interface: DroneInterface object
    :return: Bool indicating if the take off was successful
    """
    print('Start mission')

    # Arm
    print('Arm')
    success = drone_interface.arm()
    print(f'Arm success: {success}')

    # Offboard
    print('Offboard')
    success = drone_interface.offboard()
    print(f'Offboard success: {success}')

    # Take Off
    print('Take Off')
    success = drone_interface.takeoff(height=TAKE_OFF_HEIGHT, speed=TAKE_OFF_SPEED)
    print(f'Take Off success: {success}')

    return success


def drone_run(drone_interface: DroneInterface) -> bool:
    """
    Run the mission for a single drone.

    :param drone_interface: DroneInterface object
    :return: Bool indicating if the mission was successful
    """
    print('Run mission')

    goal = [0.0, 0.0, 1.0]
    success = drone_interface.go_to.go_to_point(goal, speed=SPEED)
    if drone_interface.drone_id == "drone0":
        goal = [0.0, 3.0, 1.0]
    elif drone_interface.drone_id == "drone1":
        goal = [-1.0, 0.0, 1.0]
    else:
        goal = [0.0, -1.0, 1.0]

    success = drone_interface.go_to.go_to_point(goal, speed=SPEED)

    return success

def drone_square(drone_interface: DroneInterface) -> bool:
    print("Run mission")
    _ = input("Press enter")

    drone_interface.go_to.go_to_point([1.0, 2.0, 1.5], speed=SPEED)
    _ = input("Press enter")

    drone_interface.go_to.go_to_point([-3.0, 2.0, 1.5], speed=SPEED)
    _ = input("Press enter")
 
    drone_interface.go_to.go_to_point([-3.0, -2.0, 1.5], speed=SPEED)
    _ = input("Press enter")

    drone_interface.go_to.go_to_point([2, -3.0, 1.5], speed=SPEED)
    _ = input("Press enter")

    drone_interface.go_to.go_to_point([0.0, 0.0, 1.5], speed=SPEED)
    _ = input("Press enter")

    return True

def drone_end(drone_interface: DroneInterface) -> bool:
    """
    End the mission for a single drone.

    :param drone_interface: DroneInterface object
    :return: Bool indicating if the land was successful
    """
    print('End mission')

    # Land
    print('Land')
    success = drone_interface.land(speed=LAND_SPEED)
    print(f'Land success: {success}')
    if not success:
        return success

    # Manual
    print('Manual')
    success = drone_interface.manual()
    print(f'Manual success: {success}')

    return success


if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description='Single drone mission')

    parser.add_argument('-n', '--namespace',
                        type=str,
                        default='drone0',
                        help='ID of the drone to be used in the mission')
    parser.add_argument('-v', '--verbose',
                        action='store_true',
                        default=False,
                        help='Enable verbose output')
    parser.add_argument('-s', '--use_sim_time',
                        action='store_true',
                        default=False,
                        help='Use simulation time')

    args = parser.parse_args()
    drone_namespace = args.namespace
    verbosity = args.verbose
    use_sim_time = args.use_sim_time

    print(f'Running mission for drone {drone_namespace}')

    rclpy.init()

    uav0 = DroneInterface(
        drone_id="drone0",
        use_sim_time=use_sim_time,
        verbose=verbosity)

#    uav1 = DroneInterface(
#        drone_id="drone1",
#        use_sim_time=use_sim_time,
#        verbose=verbosity)

#    uav2 = DroneInterface(
#        drone_id="drone2",
#        use_sim_time=use_sim_time,
#        verbose=verbosity)

    success = drone_start(uav0)
#    success = success and drone_start(uav1)
#    success = success and drone_start(uav2)

    if success:
        _ = input("Press to run") 
        success = drone_square(uav0)
#        success = success and drone_run(uav1)
#        success = success and drone_run(uav2)

    success = drone_end(uav0)
#    success = success and drone_end(uav1)
#    success = success and drone_end(uav2)

    uav0.shutdown()

#    uav1.shutdown()
    
#    uav2.shutdown()
    rclpy.shutdown()
    print('Clean exit')
    exit(0)
