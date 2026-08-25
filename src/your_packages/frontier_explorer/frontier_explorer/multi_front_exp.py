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