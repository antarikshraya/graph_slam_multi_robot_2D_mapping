import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Resolves to the installed share dir of teleop_twist_joy —
    # equivalent to /opt/ros/$ROS_DISTRO/share/teleop_twist_joy
    ps3_config = os.path.join(
        get_package_share_directory("teleop_twist_joy"), "config", "ps3.config.yaml"
    )

    joy_node_0 = Node(
        package="joy",
        executable="joy_node",
        name="joy_node_0",
        parameters=[
            {
                "device_id": 0,
                "deadzone": 0.05,
                "autorepeat_rate": 20.0,
            }
        ],
        remappings=[
            ("joy", "/joy0"),
        ],
        output="screen",
    )

    teleop_node_0 = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node_0",
        parameters=[
            ps3_config,
            {
                # "enable_button": 9,# L1
                "enable_button": 4,  # L1
                # "axis_linear.x": 3,  # left stick Y → forward/back
                "axis_linear.x": 4,  # left stick Y → forward/back
                "axis_angular.yaw": 3,  # left stick X → turn
                # "axis_angular.yaw": 2,  # left stick X → turn
                # "scale_linear.x": 0.5,
                # "scale_angular.yaw": 0.4,
            },
            {
                "publish_stamped_twist": True,
                "frame": "TT_robot0",
            },
            # {"require_enable_button": False},
        ],
        remappings=[
            ("joy", "/joy0"),
            ("cmd_vel", "/TT_robot0/cmd_vel"),
        ],
        output="screen",
    )

    joy_node_1 = Node(
        package="joy",
        executable="joy_node",
        name="joy_node_1",
        parameters=[
            {
                "device_id": 1,
                "deadzone": 0.05,
                "autorepeat_rate": 20.0,
            }
        ],
        remappings=[
            ("joy", "/joy1"),
        ],
        output="screen",
    )

    teleop_node_1 = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node_1",
        parameters=[
            ps3_config,
            {
                "enable_button": 9,  # L1
                "axis_linear.x": 3,  # left stick Y → forward/back
                "axis_angular.yaw": 2,  # left stick X → turn
                # "scale_linear.x": 0.5,
                # "scale_angular.yaw": 0.4,
            },
            {
                "publish_stamped_twist": True,
                "frame": "TT_robot1",
            },
            # {"require_enable_button": False},
        ],
        remappings=[
            ("joy", "/joy1"),
            ("cmd_vel", "/TT_robot1/cmd_vel"),
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            joy_node_0,
            teleop_node_0,
            joy_node_1,
            teleop_node_1,
        ]
    )
