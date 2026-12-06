#!/usr/bin/env python3
# our baseline with no learning. it uses the hw3 waypoint controller to drive straight to
# each stop and spin. it can't go around furniture, so it skips the legs where it gets blocked

import math

import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions

from hw3_waypoint.action import DriveToPose
from house_env import FRONT_DOOR, TOUR_STOPS, HouseEnv


def drive_to(env, controller, x, y):
    goal = DriveToPose.Goal()
    goal.x = float(x)
    goal.y = float(y)
    # face the driving direction so it doesn't turn around at the stop
    robot = env.odom.pose.pose.position
    goal.theta = math.atan2(y - robot.y, x - robot.x)

    future = controller.send_goal_async(goal)
    rclpy.spin_until_future_complete(env, future)
    result_future = future.result().get_result_async()
    rclpy.spin_until_future_complete(env, result_future)
    return result_future.result().result.code # 'OK', 'BLOCKED', 'TIMEOUT', ...


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO) # so ctrl+c still stops the robot
    env = HouseEnv() # for odom and the spin
    controller = ActionClient(env, DriveToPose, '/drive_to_pose')
    controller.wait_for_server()

    try:
        env.teleport(FRONT_DOOR[0], FRONT_DOOR[1], 0.0) # start at the front door
        env.wait(0.5)
        start = env.sim_time()
        reached = 0
        for name, x, y in TOUR_STOPS:
            print(f'going to {name}')
            leg_start = env.sim_time()
            # controller times out after 90 real s and gazebo is slow, so resend on TIMEOUT
            code = drive_to(env, controller, x, y)
            for _ in range(10):
                if code != 'TIMEOUT':
                    break
                code = drive_to(env, controller, x, y)

            print(f'  {code} after {env.sim_time() - leg_start:.0f} s')
            if code == 'OK':
                env.spin_360()
                reached += 1
        print(f'reached {reached}/{len(TOUR_STOPS)} stops in {env.sim_time() - start:.0f} s')
    except KeyboardInterrupt:
        pass
    finally:
        env.drive(0, 0)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
