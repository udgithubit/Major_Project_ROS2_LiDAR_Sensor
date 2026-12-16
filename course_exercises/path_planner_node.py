#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from create_plan_msgs.srv import CreatePlan
from nav2_simple_commander.robot_navigator import BasicNavigator


class PathPlannerNode(Node):

    def __init__(self):
        super().__init__("path_planner_node")
        # self.basic_navigator = BasicNavigator()  # Can be uncommented to get Global Costmap in create_plan_cb

        # Creating a new service "create_plan", which is called by our Nav2 C++ planner plugin
        # to receive a plan from us.
        self.srv = self.create_service(CreatePlan, 'create_plan', self.create_plan_cb)

    def create_plan_cb(self, request, response):
        # Getting all the information to plan the path
        goal_pose = request.goal
        start_pose = request.start
        time_now = self.get_clock().now().to_msg()
        # global_costmap = self.basic_navigator.getGlobalCostmap()  # Can be uncommented to get Global CostMap

        print("----")
        print(f"Starting pose: ({start_pose.pose.position.x}, {start_pose.pose.position.y})")
        print(f"Goal pose: ({goal_pose.pose.position.x}, {goal_pose.pose.position.y})")

        response.path = create_straight_plan(start_pose, goal_pose, time_now)
        return response


def create_straight_plan(start, goal, time_now):
    """
    Creates a straight plan between start and goal points.
    Does not use the global costmap to plan around obstacles, as normal planners would.
    """
    path = Path()

    # 1) Path header: frame from the goal, stamp = current time
    path.header.frame_id = goal.header.frame_id
    path.header.stamp = time_now

    # 2) Points every 0.1 m on the straight line from start to goal
    interpolated_coordinates = interpolate_coordinates(
        (start.pose.position.x, start.pose.position.y),
        (goal.pose.position.x, goal.pose.position.y),
    )

    # 3) One PoseStamped per point, added to the path
    for x, y in interpolated_coordinates:
        pose = PoseStamped()
        pose.header.frame_id = goal.header.frame_id
        pose.header.stamp = time_now
        pose.pose.position.x = x
        pose.pose.position.y = y
        path.poses.append(pose)

    return path


def interpolate_coordinates(start, end, increment=0.1):
    """
    Interpolate coordinates between two points with a fixed increment.

    Args:
        start (tuple): Starting coordinate (x1, y1).
        end (tuple): Ending coordinate (x2, y2).
        increment (float): Distance between interpolated points.

    Returns:
        list: List of interpolated points as (x, y) tuples.
    """
    x1, y1 = start
    x2, y2 = end

    dx = x2 - x1
    dy = y2 - y1
    distance = (dx ** 2 + dy ** 2) ** 0.5

    # At least one step, so a goal closer than 0.1 m does not divide by zero
    num_steps = max(int(distance / increment), 1)

    points = []
    for i in range(num_steps + 1):  # +1 to include the end point
        t = i / num_steps
        points.append((x1 + t * dx, y1 + t * dy))

    return points


def main(args=None):
    rclpy.init(args=args)
    path_planner_node = PathPlannerNode()

    try:
        rclpy.spin(path_planner_node)
    except KeyboardInterrupt:
        pass

    path_planner_node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
