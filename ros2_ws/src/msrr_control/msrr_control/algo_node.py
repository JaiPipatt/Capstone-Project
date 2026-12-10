"""
Central controller for N MSRR modules.

Reads each module's pose and sends it a velocity command, at a fixed rate.

Inputs  : /module_i/<pose_topic>                     nav_msgs/Odometry
          (sim: ground_truth/odom; real: tag/odom from msrr_localization)
          /module_i/joint_states                     sensor_msgs/JointState
Outputs : /module_i/diff_drive_controller/cmd_vel_unstamped   geometry_msgs/Twist
          /algo/markers                              visualization_msgs/MarkerArray
          (RViz: the plan, and every module as the controller sees it)

Once every module has reported a pose, the self-assembly plan is computed
(root, slot assignment, rounds, grid routes). Rounds then run one after the
other; inside a round every moving module goes through
  navigate  follow its grid route to the pre-dock point
  adjust    turn in place to the goal heading
  approach  drive straight along its own x axis onto the goal
For an L/R (wheel-face) docking, after navigate:
  wheel_dock  pivot -> straight -> pivot -> straight (wheel_dock_plan.py,
              wheel_dock.py)
A module whose pose is older than pose_timeout is stopped until it is seen again.
A navigating module that makes no progress for stuck_timeout, or drifts more
than offtrack_distance off its route (wheel slip), gets a new grid route from
where it is (replan.py); after max_replans / max_offtrack_replans it is failed.
Goals and pre-dock points are kept in the root's frame. At the start of each round
that frame (the anchor) is fitted to where the root and the modules docked so far
really are, and the round's routes are planned from the modules' current poses. If
the structure moves more than reanchor_distance / reanchor_angle during a round,
goals and routes are redone and moving modules navigate again.
Collisions: a module driving forward in navigate with another module closer than
collision_distance in front of it (within collision_cone of its heading) has hit
it. It goes to
  backoff   reverse for backoff_time, then replan (reason 'collision'), while the
            module it hit pauses if that one was navigating. If it touches a module
            in the direction it is backing off, it flips direction (at most
            max_backoff_flips times); boxed in front and back, it replans at once.
Moving modules do not otherwise avoid each other.
"""
from collections import deque
import math
import statistics

from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

from msrr_control.assembly import assign_modules_to_slots, docking_tasks
from msrr_control.navigation import make_grid, neighbours, route_to
from msrr_control.replan import off_track, Replanner, StuckDetector
from msrr_control.topology import (
    check_topology, coordinates_from_frame, coordinates_to_frame, find_root, fit_anchor,
    Topology, unfold, wrap_angle)
from msrr_control.wheel_dock import WheelDocker

PHASE_COLOR = {
    'wait': (0.6, 0.6, 0.6),
    'navigate': (1.0, 0.6, 0.0),
    'adjust': (1.0, 0.6, 0.0),
    'approach': (1.0, 0.85, 0.0),
    'wheel_dock': (0.8, 0.3, 1.0),
    'backoff': (0.0, 0.8, 1.0),
    'paused': (0.4, 0.4, 1.0),
    'done': (0.2, 0.8, 0.2),
    'failed': (1.0, 0.1, 0.1),
    'stale': (1.0, 0.1, 0.1),
}
ROUND_COLOR = [(0.2, 0.6, 1.0), (1.0, 0.5, 0.2), (0.4, 0.9, 0.4),
               (0.9, 0.3, 0.9), (0.9, 0.9, 0.2), (0.3, 0.9, 0.9)]


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def parse_connection(text):
    # '1,B,0,T' -> (1, 'B', 0, 'T')
    u, cu, v, cv = (s.strip() for s in text.split(','))
    return int(u), cu, int(v), cv


class AlgoNode(Node):

    def __init__(self):
        super().__init__('algo_node')

        self.declare_parameter('num_modules', 3)
        self.declare_parameter('pose_topic', 'ground_truth/odom')
        self.declare_parameter('rate', 10.0)                # Hz
        self.declare_parameter('max_linear', 0.049)         # m/s, real top speed (50 RPM / 5.333)
        self.declare_parameter('max_angular', 1.0)          # rad/s
        self.declare_parameter('min_angular', 0.0)          # rad/s, slowest turn in place that
        #                                                     still moves the wheels (real motors)
        self.declare_parameter('min_linear', 0.0)           # m/s, slowest drive that still moves
        self.declare_parameter('has_wheel_encoder', True)   # False: no joint_states yet (real
        #                                                     hardware without encoders); wheel_dock
        #                                                     then only has to turn a whole multiple
        #                                                     of pi/2, not match an absolute angle
        self.declare_parameter('goal_tolerance', 0.01)      # m, pre-dock and dock positions
        self.declare_parameter('dock_tolerance', 0.002)     # m, how far short of the slot an
        #                                                     end (T/B) docking may stop
        self.declare_parameter('dock_overshoot', 0.01)      # m past the slot that counts as
        #                                                     overshooting (a bad dock)
        self.declare_parameter('dock_lateral_tolerance', 0.01)  # m sideways off the slot
        self.declare_parameter('dock_heading_tolerance', 0.1)   # rad off the slot heading
        #                                                     an end dock may finish with
        self.declare_parameter('max_dock_retries', 2)       # bad end docks backed out of and
        #                                                     retried, then the module is failed
        self.declare_parameter('approach_lookahead', 0.05)  # m, steering out sideways error
        #                                                     while backing in; smaller = harder
        self.declare_parameter('waypoint_tolerance', 0.02)  # m, intermediate grid nodes
        self.declare_parameter('heading_tolerance', 0.05)   # rad
        self.declare_parameter('module_width', 0.107)       # m, centre-to-centre when docked
        self.declare_parameter('grid', 0.107)               # m, navigation cell size
        self.declare_parameter('pose_timeout', 0.0)         # s, stop a module not seen; 0 = off
        self.declare_parameter('world_frame', 'world')      # frame of the poses, for RViz
        self.declare_parameter('stuck_timeout', 5.0)        # s without progress; 0 = off
        self.declare_parameter('stuck_distance', 0.01)      # m of travel that counts as progress
        self.declare_parameter('stuck_turn', 0.1)           # rad of turning that counts
        self.declare_parameter('max_replans', 3)            # per module, then it is failed
        self.declare_parameter('offtrack_distance', 0.03)   # m sideways off the route; 0 = off
        self.declare_parameter('max_offtrack_replans', 10)  # per module, then it is failed
        self.declare_parameter('collision_distance', 0.12)  # m centre-to-centre = a hit
        #                                                     (docked: module_width); 0 = off
        self.declare_parameter('collision_cone', 0.785)     # rad either side of the driving
        #                                                     direction looked at for a hit
        self.declare_parameter('backoff_time', 1.0)         # s driven away after a hit
        self.declare_parameter('max_backoff_flips', 2)      # direction flips per backoff
        self.declare_parameter('max_collision_replans', 5)  # per module, then it is failed
        self.declare_parameter('reanchor_distance', 0.02)   # m the assembled structure may move
        self.declare_parameter('reanchor_angle', 0.1)       # rad  before goals and routes are
        #                                                     redone mid-round; 0 = off
        self.declare_parameter('reanchor_window', 1.0)      # s of structure pose the move is
        #                                                     judged on (median, so one bad tag
        #                                                     reading cannot trigger); 0 = off
        # Target shape, one 'u,cu,v,cv' string per connection (slot u face cu -> slot v face cv)
        self.declare_parameter('connections', ['1,B,0,T', '2,B,0,L'])

        n = self.get_parameter('num_modules').value
        pose_topic = self.get_parameter('pose_topic').value
        self.max_linear = self.get_parameter('max_linear').value
        self.max_angular = self.get_parameter('max_angular').value
        self.min_angular = self.get_parameter('min_angular').value
        self.min_linear = self.get_parameter('min_linear').value
        self.has_wheel_encoder = self.get_parameter('has_wheel_encoder').value
        self.tolerance = self.get_parameter('goal_tolerance').value
        self.dock_tolerance = self.get_parameter('dock_tolerance').value
        self.dock_overshoot = self.get_parameter('dock_overshoot').value
        self.dock_lateral_tolerance = self.get_parameter('dock_lateral_tolerance').value
        self.dock_heading_tolerance = self.get_parameter('dock_heading_tolerance').value
        self.max_dock_retries = self.get_parameter('max_dock_retries').value
        self.approach_lookahead = self.get_parameter('approach_lookahead').value
        self.wp_tolerance = self.get_parameter('waypoint_tolerance').value
        self.heading_tolerance = self.get_parameter('heading_tolerance').value
        self.width = self.get_parameter('module_width').value
        self.grid = self.get_parameter('grid').value
        self.pose_timeout = self.get_parameter('pose_timeout').value
        self.world_frame = self.get_parameter('world_frame').value
        stuck_timeout = self.get_parameter('stuck_timeout').value
        self.stuck = StuckDetector(
            stuck_timeout, self.get_parameter('stuck_distance').value,
            self.get_parameter('stuck_turn').value) if stuck_timeout > 0.0 else None
        self.max_replans = self.get_parameter('max_replans').value
        self.offtrack_distance = self.get_parameter('offtrack_distance').value
        self.max_offtrack_replans = self.get_parameter('max_offtrack_replans').value
        self.collision_distance = self.get_parameter('collision_distance').value
        self.collision_cone = self.get_parameter('collision_cone').value
        self.backoff_time = self.get_parameter('backoff_time').value
        self.max_backoff_flips = self.get_parameter('max_backoff_flips').value
        self.max_collision_replans = self.get_parameter('max_collision_replans').value
        self.reanchor_distance = self.get_parameter('reanchor_distance').value
        self.reanchor_angle = self.get_parameter('reanchor_angle').value
        self.reanchor_window = self.get_parameter('reanchor_window').value
        self.replanner = None    # made with the plan
        connections = [parse_connection(c) for c in self.get_parameter('connections').value]

        self.modules = [f'module_{i}' for i in range(n)]
        self.shape = Topology(n, connections)
        check_topology(self.shape, self.width)

        self.poses = {}      # module -> (x, y, yaw)
        self.pose_time = {}  # module -> time the pose arrived (s, node clock)
        self.joints = {}     # module -> {joint name: (position, velocity)}
        self.rounds = None   # list of rounds, each a list of DockingTask
        self.routes = {}     # module -> world waypoints
        self.round_idx = 0
        self.started_round = -1   # round whose routes have been planned
        self.anchor = None        # world pose of the root frame the goals are placed in
        self.anchor_samples = deque()   # (time, measured anchor) since the last anchor
        self.state = {}      # module -> {'phase': ..., 'wp': index}
        self.nav_grid = None     # navigation.Grid, for drawing
        self.slot_world = {}     # slot -> world pose of the target slot
        self.slot_round = {}     # slot -> round index (-1 for the root)

        self.cmd_pubs = {}
        for m in self.modules:
            self.create_subscription(
                Odometry, f'/{m}/{pose_topic}', lambda msg, m=m: self.on_pose(m, msg), 10)
            self.create_subscription(
                JointState, f'/{m}/joint_states', lambda msg, m=m: self.on_joints(m, msg), 50)
            self.cmd_pubs[m] = self.create_publisher(
                Twist, f'/{m}/diff_drive_controller/cmd_vel_unstamped', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/algo/markers', 10)

        self.create_timer(1.0 / self.get_parameter('rate').value, self.step)
        self.get_logger().info(f'controlling {n} modules, pose from /module_i/{pose_topic}')

    def on_pose(self, module, msg):
        p = msg.pose.pose
        self.poses[module] = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation))
        self.pose_time[module] = self.now()

    def on_joints(self, module, msg):
        vel = list(msg.velocity) + [0.0] * (len(msg.name) - len(msg.velocity))
        self.joints[module] = {n: (q, v) for n, q, v in zip(msg.name, msg.position, vel)}

    def make_plan(self):
        modules = {m: self.poses[m] for m in self.modules}
        root, _ = find_root(self.shape)
        slots = unfold(self.shape, root, self.width)
        f, m_root = assign_modules_to_slots(slots, root, modules)
        self.rounds = docking_tasks(self.shape, root, f, slots, modules, m_root, self.grid)
        # wheel-face docking pivots about a wheel, so it needs 2 cells of room, not 1
        for tasks in self.rounds:
            for t in tasks:
                if t.action[1] in ('L', 'R'):
                    gx, gy, _ = t.goal
                    t.pre_dock = (2 * t.pre_dock[0] - gx, 2 * t.pre_dock[1] - gy, t.pre_dock[2])
        self.root, self.m_root = root, m_root
        self.slots = slots
        self.slot_of = {m: s for s, m in f.items()}
        # goals and pre-dock points live in the root frame; world copies follow the anchor
        self.local = {t.action[0]: (slots[self.slot_of[t.action[0]]],
                                    coordinates_to_frame(modules[m_root], t.pre_dock))
                      for tasks in self.rounds for t in tasks}
        self.apply_anchor(modules[m_root])
        self.replanner = Replanner(self.nav_grid, slots, self.max_replans,
                                   self.max_offtrack_replans, self.max_collision_replans)

        self.slot_round = {root: -1}
        for i, tasks in enumerate(self.rounds):
            for t in tasks:
                self.slot_round[self.slot_of[t.action[0]]] = i

        log = self.get_logger()
        log.info(f'root slot {root} -> {m_root}; mapping '
                 + ', '.join(f'{s}->{m}' for s, m in sorted(f.items())))
        for i, tasks in enumerate(self.rounds, 1):
            log.info(f'round {i}: ' + ', '.join(str(t.action) for t in tasks))
            for t in tasks:
                self.state[t.action[0]] = {'phase': 'navigate', 'wp': 0}

    # ------------------------------------------------------------ anchor (structure pose)
    def assembled(self):
        """Modules already in place: the root and every module docked so far."""
        return [self.m_root] + [t.action[0] for tasks in self.rounds[:self.round_idx]
                                for t in tasks if self.state[t.action[0]]['phase'] == 'done']

    def measured_anchor(self):
        """World pose of the root frame, fitted to where the assembled modules are now."""
        ms = self.assembled()
        return fit_anchor([self.slots[self.slot_of.get(m, self.root)] for m in ms],
                          [self.poses[m] for m in ms], self.width / 2)

    def apply_anchor(self, anchor):
        """Move every slot goal, pre-dock point and the grid to the root frame at `anchor`."""
        self.anchor = anchor
        self.slot_world = {s: coordinates_from_frame(anchor, p) for s, p in self.slots.items()}
        for tasks in self.rounds:
            for t in tasks:
                goal, pre = self.local[t.action[0]]
                t.goal = coordinates_from_frame(anchor, goal)
                t.pre_dock = coordinates_from_frame(anchor, pre)
        self.nav_grid = make_grid(anchor, self.grid,
                                  [p[:2] for p in self.poses.values()]
                                  + [t.pre_dock[:2] for tasks in self.rounds for t in tasks])
        if self.replanner is not None:
            self.replanner.grid = self.nav_grid

    def route(self, m, pre_dock):
        """Grid route from m's current pose.

        Assembled slots are blocked; the cells touching them and the cells of idle
        modules are avoided unless there is no other way.
        """
        filled = {self.replanner.slot_node[self.slot_of.get(a, self.root)]
                  for a in self.assembled()}
        moving = {t.action[0] for t in self.rounds[self.round_idx]}
        idle = {self.nav_grid.to_node(p) for o, p in self.poses.items()
                if o not in moving and o not in self.assembled()}
        return route_to(self.nav_grid, self.poses[m], pre_dock, filled,
                        neighbours(filled), idle)

    def start_round(self, tasks, reason, anchor=None):
        """(Re)anchor to the structure (`anchor`, or as measured now), route `tasks`."""
        self.apply_anchor(anchor if anchor is not None else self.measured_anchor())
        self.anchor_samples.clear()
        x, y, th = self.anchor
        self.get_logger().info(f'round {self.round_idx + 1}: {reason}, structure at '
                               f'({x:.3f}, {y:.3f}, {math.degrees(th):.1f} deg)')
        for t in tasks:
            m = t.action[0]
            st = self.state[m]
            if st['phase'] in ('done', 'failed'):
                continue
            route = self.route(m, t.pre_dock)
            if route is None:
                st['phase'] = 'failed'
                self.get_logger().error(f'{m}: no grid route to its pre-dock point: failed')
                continue
            self.routes[m] = route
            st.update(phase='navigate', wp=0)
            st.pop('docker', None)
            if self.stuck is not None:
                self.stuck.reset(m)

    def structure_moved(self):
        """(distance, angle, new anchor) if the structure moved over the limits.

        Judged on the median of the anchors measured over the last reanchor_window s,
        and only once a whole window has been seen since the last anchor: a flickering
        or jumping tag reading has to hold for most of the window to count.
        """
        if self.reanchor_distance <= 0.0 and self.reanchor_angle <= 0.0:
            return None
        now = self.now()
        m = self.measured_anchor()
        # heading relative to the current anchor, so the median does not split at +-pi
        self.anchor_samples.append(
            (now, (m[0], m[1], self.anchor[2] + wrap_angle(m[2] - self.anchor[2]))))
        if self.reanchor_window > 0.0:
            if now - self.anchor_samples[0][0] < self.reanchor_window:
                return None                        # not a whole window yet
            while now - self.anchor_samples[0][0] > self.reanchor_window:
                self.anchor_samples.popleft()
        new = tuple(statistics.median_low(a[i] for _, a in self.anchor_samples) for i in range(3))
        new = (new[0], new[1], wrap_angle(new[2]))
        dist = math.hypot(new[0] - self.anchor[0], new[1] - self.anchor[1])
        turn = abs(wrap_angle(new[2] - self.anchor[2]))
        if ((self.reanchor_distance > 0.0 and dist > self.reanchor_distance)
                or (self.reanchor_angle > 0.0 and turn > self.reanchor_angle)):
            return dist, turn, new
        return None

    def step(self):
        commands = {m: Twist() for m in self.modules}

        if self.rounds is None and len(self.poses) == len(self.modules):
            self.make_plan()

        stale = self.stale_modules()
        if stale:
            self.get_logger().warn(f'no recent pose for {sorted(stale)}: stopped',
                                   throttle_duration_sec=2.0)
            if self.stuck is not None:
                for m in stale:
                    self.stuck.reset(m)   # a pause while unseen is not being stuck

        if self.rounds is not None and self.round_idx < len(self.rounds):
            tasks = self.rounds[self.round_idx]
            assembled_stale = stale & set(self.assembled())
            if self.started_round != self.round_idx:
                if not assembled_stale:
                    self.started_round = self.round_idx
                    self.start_round(tasks, 'start')
                tasks = []        # wait for a fresh pose of the structure
            elif not assembled_stale:
                moved = self.structure_moved()
                if moved is not None:
                    self.get_logger().warn(
                        f'structure moved {moved[0]:.3f} m / {math.degrees(moved[1]):.1f} deg:'
                        ' re-anchoring goals and routes')
                    self.start_round(tasks, 're-anchor', moved[2])
            for t in tasks:
                if t.action[0] not in stale:
                    commands[t.action[0]] = self.task_command(t)
            if tasks and all(self.state[t.action[0]]['phase'] == 'done' for t in tasks):
                self.round_idx += 1
                self.get_logger().info(f'round {self.round_idx} done')
                if self.round_idx == len(self.rounds):
                    self.get_logger().info('assembly finished')

        for m, cmd in commands.items():
            self.cmd_pubs[m].publish(cmd)
        self.publish_markers(stale)

    def stale_modules(self):
        if self.pose_timeout <= 0.0:
            return set()
        now = self.now()
        return {m for m, t in self.pose_time.items() if now - t > self.pose_timeout}

    def task_command(self, task):
        m = task.action[0]
        st = self.state[m]
        pose = self.poses[m]
        cmd = Twist()

        if m in self.paused():
            if self.stuck is not None:
                self.stuck.reset(m)   # waiting for the module that hit it is not being stuck
            return cmd

        if st['phase'] == 'navigate':
            route = self.routes[m]
            last = st['wp'] == len(route) - 1
            target = route[st['wp']]
            if math.hypot(target[0] - pose[0], target[1] - pose[1]) < (
                    self.tolerance if last else self.wp_tolerance):
                if last:
                    if task.action[1] in ('L', 'R'):
                        return self.wheel_dock_start(task, st)
                    st['phase'] = 'adjust'
                else:
                    st['wp'] += 1
                return cmd
            if self.stuck is not None and self.stuck.update(m, pose, self.now()):
                self.replan(task, st, target, 'stuck')
                return cmd
            if self.offtrack_distance > 0.0 and st['wp'] > 0:
                offset = off_track(pose, route[st['wp'] - 1], target, self.offtrack_distance)
                if offset is not None:
                    self.replan(task, st, None, 'off_track', offset)
                    return cmd
            cmd = self.drive_to(pose, target, slow_down=last)
            hit = self.contact(m, pose, +1.0) if cmd.linear.x > 0.0 else None
            if hit is not None:
                return self.backoff_start(task, st, hit)
            return cmd

        if st['phase'] == 'backoff':
            return self.backoff_step(task, st)

        if st['phase'] == 'adjust':
            err = wrap_angle(task.goal[2] - pose[2])
            if abs(err) < self.heading_tolerance:
                st['phase'] = 'approach'
                if self.stuck is not None:
                    self.stuck.reset(m)
                ex, ey, eth = coordinates_to_frame(task.goal, pose)
                self.get_logger().info(f'{m} approach from goal frame ({ex:+.4f}, {ey:+.4f}, '
                                       f'{math.degrees(eth):+.1f} deg)')
                return cmd
            w = self.clamp(2.0 * err, self.max_angular)
            # near the goal heading 2*err is too slow to move the real motors
            cmd.angular.z = math.copysign(max(abs(w), self.min_angular), w)
            return cmd

        if st['phase'] == 'approach':
            # error in the goal's frame. The goal's +x (T face) points at the parent when
            # docking with T, away from it when docking with B, and the pre-dock point is
            # one cell out from the parent: a B dock backs in from ex > 0, a T dock drives
            # in forward from ex < 0. `remaining` is the distance still to go either way.
            ex, ey, eth = coordinates_to_frame(task.goal, pose)
            sign = -1.0 if task.action[1] == 'T' else 1.0
            remaining = sign * ex
            if remaining < -self.dock_overshoot:
                return self.dock_retry(task, st, ex, ey, eth, 'overshot the slot')
            pressed = (self.stuck is not None and remaining < self.tolerance
                       and self.stuck.update(m, pose, self.now()))   # touching, cannot close
            if remaining < self.dock_tolerance or pressed:
                if (abs(ey) > self.dock_lateral_tolerance
                        or abs(eth) > self.dock_heading_tolerance):
                    return self.dock_retry(task, st, ex, ey, eth, 'misaligned at the slot')
                st['phase'] = 'done'
                self.get_logger().info(f'{m} docked')
                self.get_logger().info(f'{m} dock error in goal frame ({ex:+.4f}, {ey:+.4f}, '
                                       f'{math.degrees(eth):+.1f} deg)')
                return cmd
            v = self.clamp(-0.5 * ex, self.max_linear)  # B: negative, back in; T: forward
            cmd.linear.x = math.copysign(max(abs(v), self.min_linear), v)
            # toward a point approach_lookahead out on the goal's x axis, on the side the
            # module comes from (the sign flips with the driving direction)
            heading = sign * math.atan2(ey, self.approach_lookahead)
            cmd.angular.z = self.clamp(-2.0 * wrap_angle(eth - heading), self.max_angular)
            return cmd

        if st['phase'] == 'wheel_dock':
            return self.wheel_dock_step(task, st)

        return cmd  # done or failed

    def dock_retry(self, task, st, ex, ey, eth, why):
        """Bad end dock: back out to the pre-dock point and try again, or fail."""
        m = task.action[0]
        st['dock_retries'] = st.get('dock_retries', 0) + 1
        err = f'({ex:+.4f}, {ey:+.4f}, {math.degrees(eth):+.1f} deg)'
        route = (self.route(m, task.pre_dock)
                 if st['dock_retries'] <= self.max_dock_retries else None)
        if route is None:
            st['phase'] = 'failed'
            self.get_logger().error(f'{m} {why}, error in goal frame {err}: '
                                    'no dock retry left: failed')
            return Twist()
        self.routes[m] = route
        st.update(phase='navigate', wp=0)
        if self.stuck is not None:
            self.stuck.reset(m)
        self.get_logger().warn(f'{m} {why}, error in goal frame {err}: backing out to retry '
                               f'({st["dock_retries"]}/{self.max_dock_retries})')
        return Twist()

    # ------------------------------------------------------------ collision -> backoff
    def contact(self, m, pose, direction):
        """Closest other module touching m in front (direction +1) or behind (-1), or None."""
        if self.collision_distance <= 0.0:
            return None
        x, y, yaw = pose
        facing = yaw if direction > 0.0 else yaw + math.pi
        best = None
        for o, (ox, oy, _) in self.poses.items():
            d = math.hypot(ox - x, oy - y)
            if o == m or d >= self.collision_distance:
                continue
            if abs(wrap_angle(math.atan2(oy - y, ox - x) - facing)) > self.collision_cone:
                continue
            if best is None or d < best[1]:
                best = (o, d)
        return None if best is None else best[0]

    def paused(self):
        """Navigating modules hit by a module that is backing off: they wait for it."""
        return {st['blocker'] for st in self.state.values()
                if st['phase'] == 'backoff'
                and self.state.get(st['blocker'], {}).get('phase') in ('navigate', 'adjust')}

    def backoff_start(self, task, st, hit):
        m = task.action[0]
        st.update(phase='backoff', backoff_dir=-1.0, blocker=hit, flips=0,
                  backoff_until=self.now() + self.backoff_time)
        self.get_logger().warn(f'{m} hit {hit}: backing off')
        return Twist()

    def backoff_step(self, task, st):
        """Drive away from the module hit; flip if that runs into another one."""
        m = task.action[0]
        pose = self.poses[m]
        d = st['backoff_dir']
        ahead = self.contact(m, pose, d)         # in the direction it is backing off
        if ahead is not None:
            if self.contact(m, pose, -d) is not None:
                return self.backoff_end(task, st, 'boxed in front and back')
            if st['flips'] >= self.max_backoff_flips:
                return self.backoff_end(task, st, 'too many direction flips')
            st.update(backoff_dir=-d, blocker=ahead, flips=st['flips'] + 1,
                      backoff_until=self.now() + self.backoff_time)
            self.get_logger().warn(f'{m} hit {ahead} while backing off: going '
                                   f'{"forward" if -d > 0.0 else "backward"}')
            return Twist()
        if self.now() >= st['backoff_until']:
            return self.backoff_end(task, st, 'backed off')
        cmd = Twist()
        cmd.linear.x = d * self.max_linear
        return cmd

    def backoff_end(self, task, st, why):
        st['phase'] = 'navigate'
        self.replan(task, st, None, 'collision', why=why)
        return Twist()

    # ------------------------------------------------------------ stuck -> replan
    def replan(self, task, st, stuck_target, reason, offset=0.0, why=''):
        """Reason 'stuck' (stuck_target: waypoint not reached), 'off_track' or 'collision'."""
        m = task.action[0]
        filled = {self.root} | {self.slot_of[t.action[0]]
                                for tasks in self.rounds[:self.round_idx] for t in tasks}
        others = [p for o, p in self.poses.items() if o != m]
        route = self.replanner.replan(m, self.poses[m], task.pre_dock, stuck_target,
                                      filled, others, reason)
        if self.stuck is not None:
            self.stuck.reset(m)
        if reason == 'stuck':
            what = f'stuck near {tuple(round(c, 3) for c in stuck_target)}'
        elif reason == 'collision':
            what = f'collision with {st.get("blocker")} ({why})'
        else:
            what = f'off track by {offset:.3f} m'
        if route is None:
            st['phase'] = 'failed'
            self.get_logger().error(f'{m} {what} and no {reason} replan left: failed')
            return
        self.routes[m] = route
        st['wp'] = 0
        limit = self.replanner.limit[reason]
        self.get_logger().warn(f'{m} {what}: replanned '
                               f'({self.replanner.used(m, reason)}/{limit}), '
                               f'{len(route)} waypoints')

    # ------------------------------------------------------------ wheel-face docking
    def wheel_angle(self, module, face):
        if not self.has_wheel_encoder:
            # no encoder yet (hardware marked with tape instead): treat the wheel angle
            # as a fixed reference so the plan only has to turn it a whole multiple of
            # pi/2 (the face's 4-fold symmetry) -- the tape mark ends up back where it
            # started instead of at some absolute angle we have no way to measure.
            return 0.0
        joint = 'left_wheel_joint' if face == 'L' else 'right_wheel_joint'
        return self.joints[module][joint][0]

    def wheel_dock_start(self, task, st):
        m, face, parent, _ = task.action
        if self.has_wheel_encoder and (m not in self.joints or parent not in self.joints):
            self.get_logger().warn(f'{m}: waiting for joint_states of {m} and {parent} '
                                   'for wheel-face docking', throttle_duration_sec=5.0)
            return Twist()
        st['docker'] = WheelDocker(face, task.goal, self.max_linear)
        st['phase'] = 'wheel_dock'
        return Twist()

    def wheel_dock_step(self, task, st):
        m, face, parent, parent_face = task.action
        docker = st['docker']
        v, omega = docker.update(
            self.poses[m], self.wheel_angle(m, face),
            self.poses[parent], self.wheel_angle(parent, parent_face))
        if docker.failed:
            st['phase'] = 'failed'
            self.get_logger().error(f'{m} wheel dock failed: {docker.message}')
        elif docker.done:
            st['phase'] = 'done'
            self.get_logger().info(f'{m} {docker.message}')
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, omega
        return cmd

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def drive_to(self, pose, target, slow_down=True):
        """Turn toward the point, drive forward once roughly facing it.

        slow_down: brake toward the point (the route's last waypoint). Intermediate grid
        waypoints are passed at full speed, otherwise the module stops at every node.
        Speeds never drop below min_linear / min_angular, which the real motors need.
        """
        cmd = Twist()
        x, y, yaw = pose
        dist = math.hypot(target[0] - x, target[1] - y)
        heading_error = wrap_angle(math.atan2(target[1] - y, target[0] - x) - yaw)
        w = self.clamp(2.0 * heading_error, self.max_angular)
        if abs(heading_error) < 0.3:
            v = min(self.max_linear, 0.5 * dist) if slow_down else self.max_linear
            cmd.linear.x = max(v, self.min_linear)
            cmd.angular.z = w                 # steering while the wheels already turn
        else:
            cmd.angular.z = math.copysign(max(abs(w), self.min_angular), w)  # turn in place
        return cmd

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    # ------------------------------------------------------------ RViz
    def marker(self, ns, mid, mtype, color, alpha=1.0, pose=None, z=0.0):
        mk = Marker()
        mk.header.frame_id = self.world_frame
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns, mk.id, mk.type, mk.action = ns, mid, mtype, Marker.ADD
        mk.color.r, mk.color.g, mk.color.b = color
        mk.color.a = alpha
        x, y, yaw = pose if pose is not None else (0.0, 0.0, 0.0)
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = float(x), float(y), z
        mk.pose.orientation.z = math.sin(yaw / 2)
        mk.pose.orientation.w = math.cos(yaw / 2)
        return mk

    @staticmethod
    def points(xys, z=0.0):
        return [Point(x=float(p[0]), y=float(p[1]), z=z) for p in xys]

    def publish_markers(self, stale):
        out = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.world_frame
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        add = out.markers.append
        w = self.width

        # modules, at the pose the controller is using
        paused = self.paused()
        for i, m in enumerate(self.modules):
            if m not in self.poses:
                continue
            phase = ('stale' if m in stale else 'paused' if m in paused
                     else self.state.get(m, {}).get('phase', 'wait'))
            color = PHASE_COLOR.get(phase, (0.6, 0.6, 0.6))
            body = self.marker('modules', i, Marker.CUBE, color, 0.8, self.poses[m], 0.015)
            body.scale.x, body.scale.y, body.scale.z = 0.95 * w, 0.95 * w, 0.03
            add(body)
            arrow = self.marker('heading', i, Marker.ARROW, (1.0, 1.0, 1.0), 1.0,
                                self.poses[m], 0.035)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.7 * w, 0.012, 0.012
            add(arrow)
            label = self.marker('labels', i, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0), 1.0,
                                self.poses[m], 0.09)
            label.scale.z = 0.025
            label.text = f'{m}\n{phase}'
            add(label)

        if self.rounds is None:
            self.marker_pub.publish(out)
            return

        # target slots, coloured by round (root: white)
        for s, pose in self.slot_world.items():
            r = self.slot_round.get(s, -1)
            color = (1.0, 1.0, 1.0) if r < 0 else ROUND_COLOR[r % len(ROUND_COLOR)]
            slot = self.marker('slots', s, Marker.CUBE, color, 0.25, pose, 0.002)
            slot.scale.x, slot.scale.y, slot.scale.z = w, w, 0.004
            add(slot)

        # grid roads
        g = self.nav_grid
        lines = self.marker('grid', 0, Marker.LINE_LIST, (0.7, 0.7, 0.7), 0.3)
        lines.scale.x = 0.001
        h = g.half_size
        for k in range(-h, h + 1):
            lines.points += self.points([g.to_world((k, -h)), g.to_world((k, h)),
                                         g.to_world((-h, k)), g.to_world((h, k))])
        add(lines)

        for r, tasks in enumerate(self.rounds):
            color = ROUND_COLOR[r % len(ROUND_COLOR)]
            current = r == self.round_idx
            for t in tasks:
                m = t.action[0]
                mid = self.modules.index(m)
                st = self.state[m]
                if m in self.routes:      # planned when its round starts
                    route = self.marker('routes', mid, Marker.LINE_STRIP, color,
                                        1.0 if current else 0.3, z=0.005)
                    route.scale.x = 0.004
                    route.points = self.points(self.routes[m])
                    add(route)
                pre = self.marker('pre_dock', mid, Marker.SPHERE, color, 0.8, t.pre_dock, 0.005)
                pre.scale.x = pre.scale.y = pre.scale.z = 0.015
                add(pre)
                if current and st['phase'] == 'navigate' and m in self.routes:
                    wp = self.marker('waypoint', mid, Marker.SPHERE, (1.0, 1.0, 1.0), 1.0,
                                     (*self.routes[m][st['wp']], 0.0), 0.01)
                    wp.scale.x = wp.scale.y = wp.scale.z = 0.02
                    add(wp)
                docker = st.get('docker')
                if docker is not None and docker.plan is not None and st['phase'] == 'wheel_dock':
                    plan = docker.plan
                    path = self.marker('wheel_dock', mid, Marker.LINE_STRIP,
                                       PHASE_COLOR['wheel_dock'], 1.0, z=0.006)
                    path.scale.x = 0.003
                    path.points = self.points([plan.p0, plan.p1, plan.p_f])
                    add(path)
                    pts = self.marker('wheel_dock_points', mid, Marker.SPHERE_LIST,
                                      PHASE_COLOR['wheel_dock'], 1.0, z=0.006)
                    pts.scale.x = pts.scale.y = pts.scale.z = 0.012
                    pts.points = path.points
                    add(pts)

        self.marker_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = AlgoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop all modules on exit
        for pub in node.cmd_pubs.values():
            pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
