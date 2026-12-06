#!/usr/bin/env python3
"""Frontier-based exploration node for a single robot.

Loop:  read /map -> find frontiers -> pick one with a selector -> send a
NavigateToPose goal to Nav2 -> repeat until no frontiers are left.

The goal-selection step is a plain function in the SELECTORS table, so the
single-robot policy can later be replaced by a multi-robot assignment.

Run (inside your nix develop shell, with the sim, SLAM and Nav2 already up):
    python3 frontier_explorer.py --ros-args -p use_sim_time:=true
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from tf2_ros import Buffer, TransformException, TransformListener

FREE_MAX = 50  # occupancy values in [0, FREE_MAX) count as free, -1 is unknown


# --------------------------------------------------------------------------
# Pure logic (no ROS), so it can be tested on its own
# --------------------------------------------------------------------------
@dataclass
class Frontier:
    size: int          # number of frontier cells in the cluster
    centroid_xy: tuple  # world coordinates of the cluster centroid
    goal_xy: tuple     # world coordinates of a free cell inside the cluster
    length_m: float    # approximate cluster length in metres


def find_frontiers(data, resolution, origin_x, origin_y, min_size):
    """data: int8 array (rows=y, cols=x), -1 unknown, 0..100 occupancy.

    A frontier cell is a free cell with at least one unknown 4-neighbour.
    Frontier cells are grouped by 8-connectivity. Clusters smaller than
    min_size cells are dropped as noise.
    """
    unknown = data < 0
    free = (data >= 0) & (data < FREE_MAX)
    pad = np.pad(unknown, 1, constant_values=False)
    nb_unknown = (pad[:-2, 1:-1] | pad[2:, 1:-1] | pad[1:-1, :-2] | pad[1:-1, 2:])
    mask = free & nb_unknown

    rows, cols = np.nonzero(mask)
    remaining = set(zip(rows.tolist(), cols.tolist()))
    frontiers = []
    while remaining:
        seed = remaining.pop()
        comp = [seed]
        queue = deque([seed])
        while queue:
            r, c = queue.popleft()
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    n = (r + dr, c + dc)
                    if n in remaining:
                        remaining.remove(n)
                        queue.append(n)
                        comp.append(n)
        if len(comp) < min_size:
            continue
        arr = np.array(comp, dtype=float)
        cr, cc = arr.mean(axis=0)
        # the goal is the real frontier cell closest to the centroid, so it is
        # guaranteed to be a free cell (a centroid can fall inside a wall)
        d2 = (arr[:, 0] - cr) ** 2 + (arr[:, 1] - cc) ** 2
        gr, gc = arr[int(np.argmin(d2))]
        to_xy = lambda r, c: (origin_x + (c + 0.5) * resolution,
                              origin_y + (r + 0.5) * resolution)
        frontiers.append(Frontier(size=len(comp),
                                  centroid_xy=to_xy(cr, cc),
                                  goal_xy=to_xy(gr, gc),
                                  length_m=len(comp) * resolution))
    return frontiers


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


# Selector interface: (candidates, robot_xy, cfg) -> one Frontier.
# For the swarm, replace this with a function that sees all robots and
# returns an assignment instead of a single choice.
def select_nearest(frontiers, robot_xy, cfg):
    return min(frontiers, key=lambda f: _dist(f.goal_xy, robot_xy))


def select_largest(frontiers, robot_xy, cfg):
    return max(frontiers, key=lambda f: f.size)


def select_scored(frontiers, robot_xy, cfg):
    """Cost-utility: reward big frontiers, penalise distance (both in metres)."""
    return max(frontiers,
               key=lambda f: cfg['size_weight'] * f.length_m
               - cfg['dist_weight'] * _dist(f.goal_xy, robot_xy))


SELECTORS = {
    'nearest': select_nearest,
    'largest': select_largest,
    'scored': select_scored,
}


# --------------------------------------------------------------------------
# ROS node
# --------------------------------------------------------------------------
class FrontierExplorer(Node):
    def __init__(self):
        super().__init__('frontier_explorer')
        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_link')
        self.declare_parameter('selector', 'scored')
        self.declare_parameter('size_weight', 0.5)
        self.declare_parameter('dist_weight', 1.0)
        self.declare_parameter('min_frontier_size', 8)      # cells
        self.declare_parameter('min_goal_distance', 0.6)    # m, skip frontiers this close
        self.declare_parameter('blacklist_radius', 0.5)     # m
        self.declare_parameter('obsolete_radius', 1.0)      # m, goal vanished if no frontier this close
        self.declare_parameter('goal_timeout', 90.0)        # s
        self.declare_parameter('replan_period', 1.0)        # s
        self.declare_parameter('done_cycles', 5)            # empty cycles before finishing

        p = self.get_parameter
        self.global_frame = p('global_frame').value
        self.robot_frame = p('robot_frame').value
        self.selector_name = p('selector').value
        if self.selector_name not in SELECTORS:
            raise ValueError(f'unknown selector {self.selector_name}, '
                             f'choose from {list(SELECTORS)}')
        self.cfg = {'size_weight': p('size_weight').value,
                    'dist_weight': p('dist_weight').value}
        self.min_size = p('min_frontier_size').value
        self.min_goal_dist = p('min_goal_distance').value
        self.blacklist_radius = p('blacklist_radius').value
        self.obsolete_radius = p('obsolete_radius').value
        self.goal_timeout = p('goal_timeout').value
        self.done_cycles = p('done_cycles').value

        # volatile + reliable works with both volatile and transient-local publishers
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        self.map_msg = None
        self.create_subscription(OccupancyGrid, p('map_topic').value,
                                 self.on_map, qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.busy = False            # a goal is pending or active
        self.goal_handle = None
        self.goal_xy = None
        self.goal_sent_at = None
        self.blacklist_on_end = False
        self.blacklist = []
        self.empty_cycles = 0
        self.finished = False

        self.create_timer(p('replan_period').value, self.tick)
        self.get_logger().info(
            f"frontier_explorer started (selector={self.selector_name}, "
            f"robot_frame={self.robot_frame})")

    # ---- inputs ---------------------------------------------------------
    def on_map(self, msg):
        self.map_msg = msg

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_frame, rclpy.time.Time())
        except TransformException as e:
            self.get_logger().warn(f'no robot pose yet: {e}',
                                   throttle_duration_sec=5.0)
            return None
        return (t.transform.translation.x, t.transform.translation.y)

    def current_frontiers(self):
        m = self.map_msg
        data = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        # note: the map origin yaw is assumed to be zero (true for slam_toolbox)
        return find_frontiers(data, m.info.resolution,
                              m.info.origin.position.x, m.info.origin.position.y,
                              self.min_size)

    def is_blacklisted(self, xy):
        return any(_dist(xy, b) < self.blacklist_radius for b in self.blacklist)

    # ---- main loop ------------------------------------------------------
    def tick(self):
        if self.finished:
            return
        if self.map_msg is None:
            self.get_logger().info('waiting for /map ...', throttle_duration_sec=5.0)
            return
        if not self.client.server_is_ready():
            self.get_logger().info('waiting for navigate_to_pose ...',
                                   throttle_duration_sec=5.0)
            return
        robot = self.robot_xy()
        if robot is None:
            return
        frontiers = self.current_frontiers()

        if self.busy:
            self.check_active_goal(frontiers)
            return

        candidates = [f for f in frontiers
                      if not self.is_blacklisted(f.goal_xy)
                      and _dist(f.goal_xy, robot) >= self.min_goal_dist]
        if not candidates:
            self.empty_cycles += 1
            if self.empty_cycles >= self.done_cycles:
                self.get_logger().info(
                    f'Exploration finished: no reachable frontiers left '
                    f'({len(self.blacklist)} goals blacklisted).')
                self.finished = True
            return
        self.empty_cycles = 0
        choice = SELECTORS[self.selector_name](candidates, robot, self.cfg)
        self.get_logger().info(
            f'{len(candidates)} candidate frontiers, going to '
            f'({choice.goal_xy[0]:.2f}, {choice.goal_xy[1]:.2f}) '
            f'size={choice.size} dist={_dist(choice.goal_xy, robot):.2f} m')
        self.send_goal(choice.goal_xy, robot)

    # ---- goal handling --------------------------------------------------
    def send_goal(self, goal_xy, robot_xy):
        yaw = math.atan2(goal_xy[1] - robot_xy[1], goal_xy[0] - robot_xy[0])
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.global_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(goal_xy[0])
        goal.pose.pose.position.y = float(goal_xy[1])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.busy = True
        self.goal_xy = goal_xy
        self.goal_handle = None
        self.goal_sent_at = self.get_clock().now()
        self.blacklist_on_end = False
        self.client.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('goal rejected, blacklisting it')
            self.blacklist.append(self.goal_xy)
            self.busy = False
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('reached frontier')
        else:
            self.get_logger().info(f'goal ended with status {status}')
            if status != GoalStatus.STATUS_CANCELED or self.blacklist_on_end:
                self.blacklist.append(self.goal_xy)
        self.busy = False
        self.goal_handle = None

    def check_active_goal(self, frontiers):
        if self.goal_handle is None:   # still waiting for the accept/reject reply
            return
        age = (self.get_clock().now() - self.goal_sent_at).nanoseconds * 1e-9
        if age > self.goal_timeout:
            self.get_logger().warn('goal timed out, cancelling and blacklisting')
            self.blacklist_on_end = True
            self.goal_handle.cancel_goal_async()
            return
        if not any(_dist(f.goal_xy, self.goal_xy) < self.obsolete_radius
                   for f in frontiers):
            self.get_logger().info('frontier already explored, replanning')
            self.goal_handle.cancel_goal_async()   # not blacklisted


def main():
    rclpy.init()
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
