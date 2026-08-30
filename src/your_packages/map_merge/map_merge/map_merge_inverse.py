import rclpy
import tf2_ros
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

import numpy as np


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return np.arctan2(siny_cosp, cosy_cosp)


class InverseMapMergeNode(Node):
    def __init__(self):
        super().__init__('inverse_map_merge_node')

        self.declare_parameter('robot_names', ['TT_robot0', 'TT_robot1', 'TT_robot2'])
        self.declare_parameter('global_frame', 'map')

        # set up transform buffer and listener
        self._tf_buffer = tf2_ros.Buffer(node=self)
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._robot_names = self.get_parameter('robot_names').value
        self._global_frame = self.get_parameter('global_frame').value

        self._local_maps = {name: None for name in self._robot_names}

        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('merged_map_topic', '/map')
        self.declare_parameter('publish_rate', 1.0)

        self._resolution = self.get_parameter('resolution').value

        for name in self._robot_names:
            self.create_subscription(
                OccupancyGrid, f'/{name}/map',
                lambda msg, n=name: self._map_callback(n, msg), 1
            )

        self._merged_pub = self.create_publisher(
            OccupancyGrid, self.get_parameter('merged_map_topic').value, 1)

        period = 1.0 / self.get_parameter('publish_rate').value
        self.create_timer(period, self._merge_and_publish)

    def _get_transform(self, robot_name):
        try:
            return self._tf_buffer.lookup_transform(
                self._global_frame, f'{robot_name}/map', rclpy.time.Time())
        except Exception as e:
            self.get_logger().debug(f'TF not ready for {robot_name}: {e}')
            return None

    def _map_callback(self, robot_name, msg):
        self._local_maps[robot_name] = msg

    def _get_global_bounds(self, msg, tf):
        """Transform the four corners of a local map into the global frame."""
        w, h, res = msg.info.width, msg.info.height, msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y

        # this function uses forward mapping to compute bounds of the global map
        x_local = np.array([
            ox,
            ox + w * res,
            ox,
            ox + w * res
        ])

        y_local = np.array([
            oy,
            oy,
            oy + h * res,
            oy + h * res
        ])

        tx = tf.transform.translation.x
        ty = tf.transform.translation.y
        yaw = quaternion_to_yaw(tf.transform.rotation)
        cos_t, sin_t = np.cos(yaw), np.sin(yaw)

        # transform local coordinates to global
        x_global = tx + cos_t * x_local - sin_t * y_local
        y_global = ty + sin_t * x_local + cos_t * y_local

        return x_global.min(), x_global.max(), y_global.min(), y_global.max()


    def _global_xy_to_local_xy(self, x_global, y_global, tf):
        """Convert global coordinates into local map coordinates."""
        tx = tf.transform.translation.x
        ty = tf.transform.translation.y
        yaw = quaternion_to_yaw(tf.transform.rotation)
        cos_t, sin_t = np.cos(yaw), np.sin(yaw)

        dx = x_global - tx
        dy = y_global - ty

        x_local = cos_t * dx + sin_t * dy
        y_local = -sin_t * dx + cos_t * dy

        return x_local, y_local

    def _merge_and_publish(self):
        maps_with_tf = []
        for name, msg in self._local_maps.items():
            if msg is None:
                continue
            tf = self._get_transform(name)
            if tf is None:
                continue
            maps_with_tf.append((msg, tf))

        if not maps_with_tf:
            return

        # compute global bounds
        all_x_min, all_x_max = [], []
        all_y_min, all_y_max = [], []

        for msg, tf in maps_with_tf:
            x_min, x_max, y_min, y_max = self._get_global_bounds(msg, tf)

            all_x_min.append(x_min)
            all_x_max.append(x_max)
            all_y_min.append(y_min)
            all_y_max.append(y_max)

        min_x, max_x = min(all_x_min), max(all_x_max)
        min_y, max_y = min(all_y_min), max(all_y_max)

        gw = int(np.ceil((max_x - min_x) / self._resolution))
        gh = int(np.ceil((max_y - min_y) / self._resolution))

        global_grid = np.full((gh, gw), -1, dtype=np.int8)

        # generate coordinates of global cell centers
        cols = np.arange(gw)
        rows = np.arange(gh)
        col_grid, row_grid = np.meshgrid(cols, rows)

        x_global = min_x + (col_grid + 0.5) * self._resolution
        y_global = min_y + (row_grid + 0.5) * self._resolution

        # sample each local map using inverse mapping
        for msg, tf in maps_with_tf:
            w, h, res = msg.info.width, msg.info.height, msg.info.resolution
            ox, oy = msg.info.origin.position.x, msg.info.origin.position.y

            data = np.array(msg.data, dtype=np.int8).reshape((h, w))

            x_local, y_local = self._global_xy_to_local_xy(
                x_global, y_global, tf)

            local_col = np.floor((x_local - ox) / res).astype(np.int64)
            local_row = np.floor((y_local - oy) / res).astype(np.int64)

            in_bounds = (
                (local_row >= 0) & (local_row < h) &
                (local_col >= 0) & (local_col < w)
            )

            sampled = np.full((gh, gw), -1, dtype=np.int8)

            sampled[in_bounds] = data[
                local_row[in_bounds], local_col[in_bounds]
            ]

            occ_mask = sampled > 0
            free_mask = sampled == 0

            global_grid[occ_mask] = sampled[occ_mask]

            # prevents overwriting areas that are obstacles for one robot, 
            # by the robot for which those areas are free

            # basically, only mark free areas if they are free,
            # or if they are unknown
            still_unknown = free_mask & (global_grid == -1)
            global_grid[still_unknown] = 0

        # publish global map
        out = OccupancyGrid()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._global_frame
        out.info.resolution = self._resolution
        out.info.width = gw
        out.info.height = gh
        out.info.origin.position.x = min_x
        out.info.origin.position.y = min_y
        out.info.origin.orientation.w = 1.0
        out.data = global_grid.flatten().tolist()

        self._merged_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = InverseMapMergeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()