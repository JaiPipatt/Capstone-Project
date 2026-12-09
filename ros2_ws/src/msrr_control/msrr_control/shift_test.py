"""
Simulation test: move the docked structure mid-assembly and check the rest still dock.

    ros2 launch msrr_control shift_test.launch.py angle:=20 dx:=0.05 dy:=-0.04

Watches algo_node's log. When round `after_round` is done, it moves the root and
every module docked so far as one rigid body in Gazebo (rotate by `angle` deg about
the root, then shift by (dx, dy) m), using the /world/<world>/set_pose service.
When the assembly finishes it prints every module's pose relative to the root and
compares it with the target slot.

Gazebo only (needs the `ign` command line tool). Sim time.
"""
import math
import re
import subprocess

from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
import rclpy
from rclpy.node import Node

from msrr_control.algo_node import parse_connection, yaw_from_quaternion
from msrr_control.topology import coordinates_to_frame, find_root, Topology, unfold


class ShiftTest(Node):

    def __init__(self):
        super().__init__('shift_test')
        self.declare_parameter('num_modules', 3)
        self.declare_parameter('angle', 20.0)          # deg, rotation about the root
        self.declare_parameter('dx', 0.05)             # m, shift after the rotation
        self.declare_parameter('dy', -0.04)            # m
        self.declare_parameter('after_round', 1)       # move once this round is done
        self.declare_parameter('world', 'empty')       # Gazebo world name
        self.declare_parameter('module_width', 0.107)
        self.declare_parameter('connections', ['1,B,0,T', '2,B,0,L'])

        n = self.get_parameter('num_modules').value
        self.angle = math.radians(self.get_parameter('angle').value)
        self.dx = self.get_parameter('dx').value
        self.dy = self.get_parameter('dy').value
        self.after_round = self.get_parameter('after_round').value
        self.world = self.get_parameter('world').value
        shape = Topology(n, [parse_connection(c)
                             for c in self.get_parameter('connections').value])
        root, _ = find_root(shape)
        self.slots = unfold(shape, root, self.get_parameter('module_width').value)
        self.root_slot = root

        self.poses, self.z = {}, {}
        for i in range(1, n + 1):
            m = f'module_{i}'
            self.create_subscription(Odometry, f'/{m}/ground_truth/odom',
                                     lambda msg, m=m: self.on_pose(m, msg), 10)
        self.create_subscription(Log, '/rosout', self.on_log, 100)

        self.slot_of = {}      # module -> slot, from algo_node's mapping line
        self.m_root = None
        self.docked = []       # modules docked so far, in order
        self.shifted = False
        self.get_logger().info(
            f'waiting for round {self.after_round} to finish, then moving the structure by '
            f'{math.degrees(self.angle):.1f} deg and ({self.dx}, {self.dy}) m')

    def on_pose(self, m, msg):
        p = msg.pose.pose
        self.poses[m] = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        self.z[m] = p.position.z

    def on_log(self, msg):
        if msg.name != 'algo_node':
            return
        text = msg.msg
        mapping = re.match(r'root slot (\d+) -> (module_\d+); mapping (.*)', text)
        if mapping:
            self.m_root = mapping.group(2)
            for s, m in re.findall(r'(\d+)->(module_\d+)', mapping.group(3)):
                self.slot_of[m] = int(s)
        docked = re.match(r'(module_\d+) docked', text)
        if docked:
            self.docked.append(docked.group(1))
        if text == f'round {self.after_round} done' and not self.shifted:
            self.shifted = True
            self.move_structure()
        if text == 'assembly finished':
            self.report()

    def move_structure(self):
        group = [self.m_root] + self.docked
        rx, ry, _ = self.poses[self.m_root]
        c, s = math.cos(self.angle), math.sin(self.angle)
        log = self.get_logger()
        for m in group:
            x, y, th = self.poses[m]
            ox, oy = x - rx, y - ry
            nx, ny = rx + c * ox - s * oy + self.dx, ry + s * ox + c * oy + self.dy
            nth = th + self.angle
            req = (f'name: "{m}", position: {{x: {nx}, y: {ny}, z: {self.z[m] + 0.001}}}, '
                   f'orientation: {{x: 0, y: 0, z: {math.sin(nth / 2)}, '
                   f'w: {math.cos(nth / 2)}}}')
            out = subprocess.run(
                ['ign', 'service', '-s', f'/world/{self.world}/set_pose',
                 '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
                 '--timeout', '3000', '--req', req], capture_output=True, text=True)
            ok = 'true' in out.stdout
            (log.info if ok else log.error)(
                f'moved {m} to ({nx:.3f}, {ny:.3f}, {math.degrees(nth):.1f} deg)'
                + ('' if ok else f': set_pose failed {out.stdout} {out.stderr}'))
        log.warn(f'MOVED {", ".join(group)}: {math.degrees(self.angle):.1f} deg about '
                 f'{self.m_root}, then ({self.dx}, {self.dy}) m')

    def report(self):
        log = self.get_logger()
        root_pose = self.poses[self.m_root]
        root_slot = self.slots[self.root_slot]
        log.info('final poses relative to the root (x, y [m], heading [deg]), target slot:')
        for m in sorted(self.slot_of):
            if m == self.m_root:
                continue
            x, y, th = coordinates_to_frame(root_pose, self.poses[m])
            gx, gy, gth = coordinates_to_frame(root_slot, self.slots[self.slot_of[m]])
            log.info(f'  {m}: ({x:+.4f}, {y:+.4f}, {math.degrees(th):+6.1f})   '
                     f'target ({gx:+.4f}, {gy:+.4f}, {math.degrees(gth):+6.1f})   '
                     f'error {math.hypot(x - gx, y - gy) * 1000:.1f} mm')


def main(args=None):
    rclpy.init(args=args)
    node = ShiftTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
