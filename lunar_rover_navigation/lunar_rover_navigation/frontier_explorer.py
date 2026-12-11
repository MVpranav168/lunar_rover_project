import math
import subprocess
import numpy as np
from scipy.ndimage import binary_dilation, label

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')

        self.declare_parameter('min_frontier_cells', 6)
        self.declare_parameter('max_explore_radius', 8.5)
        self.declare_parameter('goal_timeout_sec', 25.0)
        self.declare_parameter('map_save_path', '')

        self.min_cells = self.get_parameter('min_frontier_cells').value
        self.max_radius = self.get_parameter('max_explore_radius').value
        self.goal_timeout = self.get_parameter('goal_timeout_sec').value
        self.map_save_path = self.get_parameter('map_save_path').value

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_cb, map_qos)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_map = None
        self.goal_active = False
        self.goal_handle = None
        self.goal_start_time = None
        self.current_goal_xy = None
        self.blacklist = []
        self.reject_counts = {}
        self.server_ready_time = None
        self.finished = False

        self.timer = self.create_timer(2.0, self.control_loop)
        self.get_logger().info('FrontierExplorer started. Waiting for /map and Nav2...')

    def map_cb(self, msg: OccupancyGrid):
        self.latest_map = msg

    def get_robot_xy(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            return tf.transform.translation.x, tf.transform.translation.y
        except Exception:
            return None

    def is_blacklisted(self, x, y, radius=0.75):
        return any(math.hypot(x - bx, y - by) < radius for bx, by in self.blacklist)

    def find_frontiers(self, grid_msg: OccupancyGrid, rx: float, ry: float):
        w = grid_msg.info.width
        h = grid_msg.info.height
        res = grid_msg.info.resolution
        ox = grid_msg.info.origin.position.x
        oy = grid_msg.info.origin.position.y

        grid = np.array(grid_msg.data, dtype=np.int16).reshape((h, w))

        free = (grid == 0)
        unknown = (grid == -1)
        occupied = (grid >= 65)

        unknown_adj = binary_dilation(unknown, structure=np.ones((3, 3)))
        obstacle_pad = binary_dilation(occupied, structure=np.ones((7, 7)))
        frontier_mask = free & unknown_adj & (~obstacle_pad)

        labeled, num_features = label(frontier_mask, structure=np.ones((3, 3)))
        candidates = []

        for cid in range(1, num_features + 1):
            ys, xs = np.where(labeled == cid)
            n = len(xs)
            if n < self.min_cells:
                continue

            # Split long frontier arcs into sub-waypoints every ~25 cells (~1.25 m)
            num_chunks = max(1, n // 25)
            order = np.argsort(xs + ys)
            xs_sorted, ys_sorted = xs[order], ys[order]

            for chunk_idx in range(num_chunks):
                sl = slice(chunk_idx * n // num_chunks, (chunk_idx + 1) * n // num_chunks)
                cx = float(np.mean(xs_sorted[sl]))
                cy = float(np.mean(ys_sorted[sl]))
                wx = 0.85 * (ox + (cx + 0.5) * res) + 0.15 * rx
                wy = 0.85 * (oy + (cy + 0.5) * res) + 0.15 * ry

                if math.hypot(wx, wy) > self.max_radius:
                    continue
                if self.is_blacklisted(wx, wy):
                    continue

                dist = math.hypot(wx - rx, wy - ry)
                if dist < 0.65:
                    continue

                score = dist - 0.03 * (n / num_chunks)
                candidates.append((score, wx, wy, int(n / num_chunks)))

        candidates.sort(key=lambda item: item[0])
        return candidates

    def control_loop(self):
        if self.finished or self.latest_map is None:
            return

        if not self.nav_client.server_is_ready():
            self.get_logger().info('Waiting for navigate_to_pose action server...', throttle_duration_sec=5.0)
            return

        if self.server_ready_time is None:
            self.server_ready_time = self.get_clock().now()
            return

        # Allow 3s grace period after action server appears so all lifecycle nodes settle
        if (self.get_clock().now() - self.server_ready_time).nanoseconds * 1e-9 < 3.0:
            return

        robot_xy = self.get_robot_xy()
        if robot_xy is None:
            return
        rx, ry = robot_xy

        if self.goal_active:
            elapsed = (self.get_clock().now() - self.goal_start_time).nanoseconds * 1e-9
            if elapsed > self.goal_timeout:
                self.get_logger().warn(f'Goal timed out ({elapsed:.1f}s); blacklisting {self.current_goal_xy}')
                if self.current_goal_xy:
                    self.blacklist.append(self.current_goal_xy)
                if self.goal_handle:
                    self.goal_handle.cancel_goal_async()
                self.goal_active = False
            return

        frontiers = self.find_frontiers(self.latest_map, rx, ry)
        if not frontiers:
            self.get_logger().info('Exploration complete! No reachable frontiers remain inside bounds.')
            self.finished = True
            self.save_map()
            return

        _, gx, gy, size = frontiers[0]
        self.send_goal(gx, gy, rx, ry, size)

    def send_goal(self, gx: float, gy: float, rx: float, ry: float, size: int):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = gx
        goal_msg.pose.pose.position.y = gy

        yaw = math.atan2(gy - ry, gx - rx)
        goal_msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        goal_msg.pose.pose.orientation.w = math.cos(yaw * 0.5)

        self.goal_active = True
        self.goal_start_time = self.get_clock().now()
        self.current_goal_xy = (gx, gy)

        self.get_logger().info(f'Navigating to frontier ({gx:.2f}, {gy:.2f}) [size={size} cells]')
        send_future = self.nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        handle = future.result()
        if not handle or not handle.accepted:
            key = (round(self.current_goal_xy[0], 1), round(self.current_goal_xy[1], 1))
            self.reject_counts[key] = self.reject_counts.get(key, 0) + 1
            self.get_logger().warn(f'Goal rejected by Nav2 ({self.reject_counts[key]}/3): {self.current_goal_xy}')
            if self.reject_counts[key] >= 3 and self.current_goal_xy:
                self.blacklist.append(self.current_goal_xy)
            self.goal_active = False
            return

        self.goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self.goal_result_cb)

    def goal_result_cb(self, future):
        status = future.result().status
        if status != 4 and self.current_goal_xy:
            self.get_logger().warn(f'Goal finished with status {status}; blacklisting {self.current_goal_xy}')
            self.blacklist.append(self.current_goal_xy)
        else:
            self.get_logger().info(f'Reached frontier {self.current_goal_xy}')
        self.goal_active = False

    def save_map(self):
        if not self.map_save_path:
            return
        self.get_logger().info(f'Saving map to {self.map_save_path}...')
        subprocess.run(
            ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', self.map_save_path],
            check=False,
        )


def main(args=None):
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
