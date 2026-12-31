"""The robot's side of docking by camera: the line between its agent and its own docking supervisor (src/wdl_docking, unchanged from ~/warehouse_docking_lab).
The agent decides whether and when; the supervisor finds the tote in the depth images and owns the wheels until it has docked or given up. In between, this file
- asks for pictures (dock_camera/image_trigger), so that cameras and pose estimation cost nothing while nobody docks,
- passes the lidar on (scan -> dock_scan), without the beams that hit the robot's own wheels. Without scans the supervisor stops by itself: if this program dies or wants a stop, the robot stands,
- compares the robot's own localisation with the floor that is reserved for it. The nominal place of the tote is never used, let alone the true one.
Every end, good or bad, goes to market.Agent.on_dock()."""
import math
import time

import numpy as np

from routes import DOCK

GUARD = DOCK['guard']; SCANS = 3            # scans passed on before the order goes out: the supervisor gives up at once if it has none
WAIT = 5.0                                  # s for the lidar and the supervisor to answer


def lone(r):
    """The scan without readings of the robot's own wheels: the rule of lone() in src/fleet_control/include/fleet_control/driver.hpp. Nearer than 0.35 m, half a degree is 3 mm, so anything real also shows in the beam next to it."""
    r = np.asarray(r, np.float32); side = np.r_[np.inf, r, np.inf]
    with np.errstate(invalid='ignore'):                                          # inf - inf: two beams without a return
        out = (r < .35) & ~(abs(side[2:]-r) < .1) & ~(abs(side[:-2]-r) < .1)
    return np.where(out, np.float32(np.inf), r)


def astray(p, a, b):
    """How many metres the robot is outside the floor it may use while docking: the straight from a to b, with some room to the sides and beyond both ends. 0 = inside."""
    n = math.dist(a, b); u, v = (b[0]-a[0])/n, (b[1]-a[1])/n; x, y = p[0]-a[0], p[1]-a[1]; along, side = x*u+y*v, abs(y*u-x*v)
    return max(0.0, side-GUARD['side_m'], -along-GUARD['end_m'], along-n-GUARD['end_m'])


class Docking:
    """done(answer) is called once for every start(). blind: test, [[from_s, for_s], ..] for the first, second, .. docking: no pictures in that time, as if somebody stood in front of the camera."""

    def __init__(self, node, k, done, blind=()):
        from rclpy.action import ActionClient                                    # only a robot with a camera needs these
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Empty
        from wdl_msgs.action import DockTote
        self.node, self.done, self.blind, self.job, self.count, self.Goal, self.Empty = node, done, blind, None, 0, DockTote.Goal, Empty; self.client = ActionClient(node, DockTote, f'/{k}/dock_tote')
        self.out = node.create_publisher(LaserScan, f'/{k}/dock_scan', qos_profile_sensor_data); self.shutter = node.create_publisher(Empty, f'/{k}/dock_camera/image_trigger', 1); node.create_subscription(LaserScan, f'/{k}/scan', self.look, qos_profile_sensor_data)

    def start(self, m):
        """The agent's order to drive the docking section of its route. The supervisor gets it as soon as it has seen the lidar."""
        a, b, _ = m.r.sec[m.sec]; self.count += 1; self.job = {'line': (tuple(map(float, m.r.xy[a])), tuple(map(float, m.r.xy[b]))), 't0': self.node.now(), 'scans': 0, 'sent': False, 'goal': None, 'stop': None, 'why': '', 'blind': self.blind[self.count-1] if self.count <= len(self.blind) else (1e9, 0)}

    def stop(self, why):
        """Never calls done() itself, the agent may be in the middle of something: the answer comes with watch() or from the supervisor."""
        j = self.job
        if j and j['stop'] is None:
            j['stop'], j['why'] = time.monotonic(), why
            if j['goal']:
                j['goal'].cancel_goal_async()

    def look(self, scan):
        j = self.job
        if j and j['stop'] is None:
            scan.ranges = lone(scan.ranges).tolist(); self.out.publish(scan); j['scans'] += 1

    def watch(self, t, pose):
        """Ten times a second. Returns a reason to take the robot out of service, or None."""
        j = self.job
        if j['stop'] is not None:
            if not j['sent']:
                return self.over(j, False, j['why'])
            if time.monotonic()-j['stop'] > GUARD['stop_s']:
                self.job = None; return f"its docking supervisor did not answer to a stop within {GUARD['stop_s']} s ({j['why']})"
            return None
        late, off = t-j['t0'], astray(pose, *j['line'])
        if off > 0:
            return self.stop(f'{off:.2f} m outside the floor reserved for docking')
        if late > GUARD['limit_s']:
            return self.stop(f"not docked after {GUARD['limit_s']} s")
        if not j['sent']:
            if j['scans'] >= SCANS and self.client.server_is_ready():
                j['sent'] = True; self.client.send_goal_async(self.Goal(skip_navigation=True)).add_done_callback(lambda f: self.accepted(j, f.result()))
            elif late > WAIT:
                return self.over(j, False, 'no lidar' if j['scans'] < SCANS else 'no answer from the docking supervisor')
        if not j['blind'][0] <= late < sum(j['blind']):
            self.shutter.publish(self.Empty())

    def accepted(self, j, h):
        if not h.accepted:
            return self.over(j, False, 'the docking supervisor refused')
        j['goal'] = h; h.get_result_async().add_done_callback(lambda f: self.result(j, f.result().result))
        if j['stop'] is not None:                                                # stopped before the supervisor had answered
            h.cancel_goal_async()

    def result(self, j, r):
        self.over(j, r.success, ': '.join(x for x in (j['why'], r.reason or r.final_state) if x), error_m=round(r.position_error, 3), error_deg=round(math.degrees(r.heading_error), 1), seconds=round(r.elapsed, 1), recoveries=r.recoveries)

    def over(self, j, ok, why, **more):
        if j is self.job:                                                        # an answer after the time for it is over counts no more
            self.job = None; self.done({'ok': bool(ok), 'why': why, **more})
