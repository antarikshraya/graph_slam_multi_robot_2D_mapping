import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
import tf2_ros

from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker

import numpy as np
import math
from collections import deque
import subprocess
import time
import os

# imports from utils.py
from frontier_explorer.utils import (
    find_frontiers,
    cluster_frontiers,
    frontier_centroid,
    compute_information_gain,
    compute_motion_cost,
    compute_utility,
    map_to_world,
    world_to_map,
)

class MultiRobotFrontier(Node):
    def __init__(self):
        super().__init__('mr_frontier_explorer')

        """PARAMETERS"""

        # Add test mode parameter
        self.declare_parameter('test_mode', False)  # Set to True to skip Nav2
        self._test_mode = self.get_parameter('test_mode').value

        # parameter to visualize the frontier goals
        self._marker_pub = self.create_publisher(Marker, 'frontier_goal', 10)
        
        self.declare_parameter('min_frontier_size', 5)
        self.declare_parameter('revisit_radius',    0.3)
        self.declare_parameter('poll_period',       1.5)
        self.declare_parameter('map_topic',         '/map')
        self.declare_parameter('action_name',       'navigate_to_pose')
        self.declare_parameter('goal_frame',        'map')
        # self.declare_parameter('base_frame',        'base_link')
        self.declare_parameter('min_goal_distance', 0.50)
        self.declare_parameter('map_save_path',     '')

        self.declare_parameter('sensor_range', 2.0)  # meters
        self._sensor_range = self.get_parameter('sensor_range').value

        self._min_size      = self.get_parameter('min_frontier_size').value
        self._revisit_r     = self.get_parameter('revisit_radius').value
        self._goal_frame    = self.get_parameter('goal_frame').value
        # self._base_frame    = self.get_parameter('base_frame').value
        self._base_frames = [
            'TT_robot0/base_link',
            'TT_robot1/base_link',
            'TT_robot2/base_link',
        ]  # multi robot case
        self._min_goal_dist = self.get_parameter('min_goal_distance').value
        self._map_save_path = self.get_parameter('map_save_path').value.strip()
        map_topic           = self.get_parameter('map_topic').value
        action_name         = self.get_parameter('action_name').value
        poll_period         = self.get_parameter('poll_period').value

        """TF BUFFER"""
        self._tf_buffer   = tf2_ros.Buffer(node=self)
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        """STATE VARIABLES"""
        self._map: OccupancyGrid | None = None
        # self._navigating = False
        self._visited: list[tuple[float, float]] = []
        # self._current_goal: tuple[float, float] | None = None
        # self._goal_sent_time: float = 0.0
        self._iteration = 0
        self._map_saved = False

        self._navigating = {
            0: False,
            1: False,
            2: False,
        }

        self._current_goal = {
            0: None,
            1: None,
            2: None,
        }

        self._goal_sent_time = {
            0: 0.0,
            1: 0.0,
            2: 0.0,
        }

        # makes it so that if a robot is already given a goal, no frontier should be assigned to it 
        self._reserved_goals = {
            0: None,
            1: None,
            2: None,
        }

        """set up action clients for all 3 robots"""
        self._nav_clients = {
            0: ActionClient(self, NavigateToPose, "/TT_robot0/navigate_to_pose"),
            1: ActionClient(self, NavigateToPose, "/TT_robot1/navigate_to_pose"),
            2: ActionClient(self, NavigateToPose, "/TT_robot2/navigate_to_pose"),
        }

        # subscribe to shared topic, which will be /map
        self._map_sub = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self._map_callback,
            1
        )

        if not self._test_mode:
            self.get_logger().info("Waiting for Navigation action servers")

            for robot_id, client in self._nav_clients.items():
                self.get_logger().info(
                    f"Waitinf for robot {robot_id}'s navigation server"
                )

                client.wait_for_server()

                self.get_logger().info(
                    f"Robot {robot_id} navigation server ready"
                )

            self.get_logger().info(
                "All navigation servers ready"
            )

        else:
            self.get_logger().info(
                "TEST MODE: skippping navigation servers. Logging goals instead"
            )

        self.create_timer(
            poll_period,
            self._explore
        )

    """RVIZ GOAL"""
    # function might not be needed once we pair with navigation script
    # but still could visualize frontier targets for better understanding

    def _publish_goal_marker(self, robot_id: int, x: float, y: float):
        marker = Marker()
        marker.header.frame_id = self._goal_frame
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'frontier_goal'

        # Different marker for each robot
        marker.id = robot_id

        marker.type = Marker.SPHERE
        marker.action = Marker.ADD

        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3

        # Default alpha
        marker.color.a = 1.0

        # TT_robot0: red marker
        if robot_id == 0:
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0

        # TT_robot1: green marker
        elif robot_id == 1:
            marker.color.r = 0.0
            marker.color.g = 1.0
            marker.color.b = 0.0

        # TT_robot2: blue marker
        elif robot_id == 2:
            marker.color.r = 0.0
            marker.color.g = 0.0
            marker.color.b = 1.0

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        self._marker_pub.publish(marker)


    def _publish_robot_marker(self, robot_id):
        pose = self._robot_position(robot_id)

        if pose is None:
            return

        marker = Marker()
        marker.header.frame_id = self._goal_frame
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.ns = 'robot_pose'
        marker.id = robot_id

        marker.type = Marker.ARROW
        marker.action = Marker.ADD

        marker.pose.position.x = pose[0]
        marker.pose.position.y = pose[1]
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0

        marker.scale.x = 0.4
        marker.scale.y = 0.4
        marker.scale.z = 0.2

        marker.color.a = 1.0

        if robot_id == 0:
            marker.color.r = 1.0
        elif robot_id == 1:
            marker.color.g = 1.0
        elif robot_id == 2:
            marker.color.b = 1.0

        self._marker_pub.publish(marker)


    def _map_callback(self, msg: OccupancyGrid):
        self._map = msg


    def _explore(self):
        if self._map is None:
            return

        available_robots = [
            robot_id for robot_id in range(3) if not self._navigating[robot_id]
        ]

        if not available_robots:
            return
        
        self.get_logger().info(
            f'Map origin: {self._map.info.origin.position.x:.2f}, '
            f'{self._map.info.origin.position.y:.2f}, '
            f'resolution: {self._map.info.resolution}'
        )

        frontiers = self._find_frontiers()
        if not frontiers:
            if not any(self._navigating.values()):
                self.get_logger().info(
                    'No frontiers — exploration complete.'
                )
                self._finish_exploration()

            return

        assignments = self._assign_frontiers(
            frontiers,
            available_robots
        )

        if not assignments:

            tf_ready = any(
                self._robot_position(robot_id) is not None
                for robot_id in available_robots
            )

            if not tf_ready:
                self.get_logger().debug(
                    'Robot TFs not ready yet, retrying...'
                )
                return

            self.get_logger().debug(
                'No currently assignable frontiers.'
            )
            return

        self._iteration += 1

        if self._map_save_path and self._iteration % 10 == 0:

            self.get_logger().info(
                f'Progressively auto-saving map to '
                f'{self._map_save_path} ...'
            )

            subprocess.Popen(
                [
                    'ros2',
                    'run',
                    'nav2_map_server',
                    'map_saver_cli',
                    '-f',
                    self._map_save_path
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL
            )

        for robot_id, goal, utility in assignments:

            self.get_logger().info(
                f'Robot {robot_id} navigating to frontier '
                f'({goal[0]:.2f}, {goal[1]:.2f}), '
                f'utility={utility:.2f}'
            )

            self._current_goal[robot_id] = goal
            self._reserved_goals[robot_id] = goal

            # show current robot goals
            self._publish_goal_marker(
                robot_id,
                goal[0],
                goal[1]
            )

            # Show current robot position
            self._publish_robot_marker(robot_id)

            self._send_goal(
                robot_id,
                goal[0],
                goal[1]
            )


    def _finish_exploration(self):
        if self._map_save_path:
            self.get_logger().info(f'Final map save to {self._map_save_path} ...')
            try:
                subprocess.run(
                    ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', self._map_save_path],
                    check=True
                )
                self.get_logger().info('Map saved successfully.')
            except subprocess.CalledProcessError as e:
                self.get_logger().error(f'Failed to save map: {e}')
        else:
            self.get_logger().info('No map_save_path provided. Skipping auto-save.')
            
        self.get_logger().info('Shutting down explorer.')
        raise SystemExit(0)
    

    def _find_frontiers(self) -> list[tuple[float, float]]:
        msg = self._map
        width, height = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        data = np.array(msg.data, dtype=np.int8).reshape((height, width))
        self.get_logger().info(
            f'Map corners: TL={data[0,0]} TR={data[0,-1]} BL={data[-1,0]} BR={data[-1,-1]}'
        )

        frontier_cells = find_frontiers(data)

        if len(frontier_cells) == 0:
            return []

        # Cluster them
        clusters = cluster_frontiers(frontier_cells, cluster_size=self._min_size)
        if not clusters:
            return []
        
        # Convert cluster centroids from map coordinates to world coordinates
        centroids = []
        for cluster in clusters:
            cell_centroid = frontier_centroid(cluster)
            cy, cx = int(cell_centroid[0]), int(cell_centroid[1])  # extract here
            world_pos = map_to_world(cell_centroid, (ox, oy), res)
            self.get_logger().info(
                f'cell ({cy},{cx}) val={data[cy, cx]} '
                f'neighbours: up={data[cy-1, cx]} down={data[cy+1, cx]} '
                f'left={data[cy, cx-1]} right={data[cy, cx+1]}'
            )
            self.get_logger().info(f'world_pos: {world_pos}')
            centroids.append(world_pos)
        
        return centroids


    def _assign_frontiers(self, frontiers, available_robots):
        """compute combinations of robot-frontier assignments

        Args:
            frontiers (_type_): list of frontier targets (x,y)
            available_robots (_type_): list of robot ids of available robots
                                       example: [0, 2] if only robot_0 and robot_2
                                       are available

        Returns:
            _type_: _description_
        """

        # get current robot poses for all robots

        # point to note: in case TF is not available for any robot
        # then, self._robot_position returns None
        robot_poses = {}

        for robot_id in available_robots:
            robot_poses[robot_id] = self._robot_position(robot_id)

        # create empty valid frontier list
        valid_frontiers = []

        # only add frontiers if they are not already visited
        # or are not already reserved
        for frontier in frontiers:
            if not self._already_visited(frontier[0], frontier[1]):
                if not self._already_reserved(frontier[0], frontier[1]):
                    valid_frontiers.append(frontier)

        # compute information gains for all valid frontiers
        data = np.array(
            self._map.data,
            dtype=np.int8
        ).reshape((self._map.info.height, self._map.info.width))

        sensor_range_cells = int(
            self._sensor_range / self._map.info.resolution
        )

        frontier_info = []  #list to store pairs of frontier and info gain values

        for frontier in valid_frontiers:

            frontier_cell = world_to_map(
                frontier,
                (
                    self._map.info.origin.position.x,
                    self._map.info.origin.position.y
                ),
                self._map.info.resolution
            )

            info_gains = compute_information_gain(
                data,
                np.array([frontier_cell]),
                sensor_range_cells
            )

            info_gain = info_gains[tuple(frontier_cell)]
            frontier_info.append((frontier, info_gain))

        #  compute utility for each robot-frontier pair
        utilities = {}
        for robot, pose in robot_poses.items():
            if pose is None:
                continue
            robot_utility = []
            for frontier, info_gain in frontier_info:

                motion_cost = compute_motion_cost(
                    pose,
                    frontier
                )

                robot_utility.append((frontier, -1 *  motion_cost))

            utilities[robot] = robot_utility

        """Assignment-START"""
        # assign frontier targets based on utilities
        all_pairs = []

        for robot, robot_utility in utilities.items():
            for frontier, utility in robot_utility:
                all_pairs.append(
                    (utility, robot, frontier)
                )

        # highest utility first
        all_pairs.sort(
            key=lambda pair: pair[0],
            reverse=True
        )

        assigned_robots = set()
        assigned_frontiers = set()
        assignments = []

        for utility, robot, frontier in all_pairs:

            # robot already has a target
            if robot in assigned_robots:
                continue

            # frontier already given to another robot
            if frontier in assigned_frontiers:
                continue

            assignments.append(
                (robot, frontier, utility)
            )

            assigned_robots.add(robot)
            assigned_frontiers.add(frontier)

            # no need to continue once every available robot is assigned
            if len(assigned_robots) == len(utilities):
                break
        """Assignment-END"""
        return assignments

    def _already_visited(self, fx, fy):
        return any(
            math.hypot(fx - vx, fy - vy) < self._revisit_r
            for vx, vy in self._visited
        )

    def _robot_position(self, robot_id):
        base_frame  = self._base_frames[robot_id]

        try:
            tf = self._tf_buffer.lookup_transform(
                self._goal_frame,
                base_frame,
                rclpy.time.Time()
            )

            return (
                tf.transform.translation.x,
                tf.transform.translation.y,
            )

        except Exception:
            self.get_logger().debug(
                f'Waiting for TF {self._goal_frame} -> {base_frame}'
            )
            return None


    def _save_map_once(self):
        if self._map_saved or not self._map_save_path:
            return

        save_prefix = os.path.expanduser(self._map_save_path)
        save_dir = os.path.dirname(save_prefix)
        if save_dir:
            os.makedirs(save_dir, exist_ok=True)

        self.get_logger().info(f'Auto-saving map to: {save_prefix}')
        try:
            subprocess.run(
                ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', save_prefix],
                check=True,
            )
            self._map_saved = True
            self.get_logger().info('Map saved successfully.')
        except Exception as exc:
            self.get_logger().error(f'Failed to save map: {exc}')


    def _send_goal(self, robot_id:int, x:float, y:float):
        """Mainly just send frontier targets to specified
           robot_id, in terms of (x, y)

        Args:
            robot_id (int): _description_
            x (float): _description_
            y (float): _description_
        """
        # set the robot as navigating, so as to not assign it further goals
        self._navigating[robot_id] = True

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = self._goal_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = 1.0

        if self._test_mode:
            self.get_logger().info(
                f'[TEST MODE] Robot {robot_id} goal: '
                f'x={x:.2f}, y={y:.2f}, frame={self._goal_frame}'
            )

            # self._publish_goal_marker(robot_id, x, y)

            # In test mode, temporarily treat it as completed
            self._visited.append((x, y))

            self._navigating[robot_id] = False
            self._reserved_goals[robot_id] = None
            self._current_goal[robot_id] = None

        else:
            self._goal_sent_time[robot_id] = time.monotonic()

            future = self._nav_clients[robot_id].send_goal_async(goal_msg)
            future.add_done_callback(lambda future, rid=robot_id:
                                     self._goal_response_cb(future, rid))


    def _goal_response_cb(self, future, robot_id):
        handle = future.result()

        if not handle.accepted:
            self.get_logger().warn(
                f'Robot {robot_id}: goal rejected.'
            )

            self._navigating[robot_id] = False
            self._current_goal[robot_id] = None
            self._reserved_goals[robot_id] = None

            return

        result_future = handle.get_result_async()

        result_future.add_done_callback(
            lambda future, rid=robot_id:
                self._result_cb(future, rid)
        )

    def _result_cb(self, future, robot_id):

        elapsed = (
            time.monotonic()
            - self._goal_sent_time[robot_id]
        )

        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:

            if elapsed < 0.5:
                self.get_logger().warn(
                    f'Robot {robot_id}: spurious success '
                    f'in {elapsed:.2f}s — frontier not counted.'
                )

            else:
                self.get_logger().info(
                    f'Robot {robot_id}: frontier reached. '
                    f'Searching for next target...'
                )

                if self._current_goal[robot_id] is not None:
                    self._visited.append(
                        self._current_goal[robot_id]
                    )

        else:
            self.get_logger().warn(
                f'Robot {robot_id}: navigation failed '
                f'(status={status}).'
            )

        # Robot becomes available for another frontier
        self._navigating[robot_id] = False

        # Free its reservation
        self._reserved_goals[robot_id] = None

        # Clear current target
        self._current_goal[robot_id] = None 


    def _already_reserved(self, fx, fy):
        return any(
            goal is not None
            and math.hypot(
                fx - goal[0],
                fy - goal[1]
            ) < self._revisit_r
            for goal in self._reserved_goals.values()
        )


def main(args=None):
    rclpy.init(args=args)

    node = MultiRobotFrontier()

    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()