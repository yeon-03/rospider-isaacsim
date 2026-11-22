# encoding: utf-8
"""ROSpider arm: kinematics, straight-line planning and a small ROS2 servo interface.

Arm servos: 19 yaw, 20/21/22 pitch, 23 wrist roll (never touched here).
Rod tip = `tool` metres from the joint4 (servo 22) axis, along the last link.
Frame: Hiwonder arm frame (x forward, z up, joint2 axis at BASE_Z).
"""
import math
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_robot_controller_msgs.msg import (BusServoState, GetBusServoCmd, ServoPosition,
                                           ServosPosition, SetBusServoState)
from ros_robot_controller_msgs.srv import GetBusServoState

YAW, J2, J3, J4 = 19, 20, 21, 22
ARM = [YAW, J2, J3, J4]       # joints that set the tip position
BASE_Z = 0.195                # joint2 axis height (Hiwonder transform.py)
L1 = L2 = 0.08                # joint2->joint3, joint3->joint4
DEG_PER_PULSE = 0.24          # 1000 pulses = 240 deg
PULSE_MIN, PULSE_MAX = 20, 980
TOOL = 0.1425                 # measured rod length (see FINDINGS.md)


def tilt(pulse):
    """Pulse offset from centre -> forward tilt in degrees (verified against Hiwonder FK)."""
    return -DEG_PER_PULSE * (pulse - 500)


def fk(p, tool):
    """Servo pulses {id: pulse} -> tip (x, y, z) and tool tilt from vertical (deg, 180 = straight down)."""
    yaw = math.radians(DEG_PER_PULSE * (p[YAW] - 500))
    a1 = math.radians(tilt(p[J2]))
    a2 = a1 + math.radians(tilt(p[J3]))
    a3 = a2 + math.radians(tilt(p[J4]))
    r = L1 * math.sin(a1) + L2 * math.sin(a2) + tool * math.sin(a3)
    z = BASE_Z + L1 * math.cos(a1) + L2 * math.cos(a2) + tool * math.cos(a3)
    return (r * math.cos(yaw), r * math.sin(yaw), z), math.degrees(a3)


def ik(xyz, a3_deg, tool, ref):
    """Tip (x, y, z) + tool tilt -> pulses {id: pulse}; picks the solution closest to `ref`. None if unreachable."""
    x, y, z = xyz
    a3 = math.radians(a3_deg)
    best = None
    yaw0 = math.atan2(y, x)
    r0 = math.hypot(x, y)
    for yaw, r in ((yaw0, r0), (yaw0 + math.pi, -r0), (yaw0 - math.pi, -r0)):
        u = r - tool * math.sin(a3)                 # wrist point, forward
        v = z - BASE_Z - tool * math.cos(a3)        # wrist point, up
        c = (u * u + v * v - L1 * L1 - L2 * L2) / (2 * L1 * L2)
        if abs(c) > 1:
            continue
        for e in (math.acos(c), -math.acos(c)):     # elbow either way
            a1 = math.atan2(u, v) - math.atan2(L2 * math.sin(e), L1 + L2 * math.cos(e))
            a2 = a1 + e
            p = {YAW: 500 + math.degrees(yaw) / DEG_PER_PULSE,
                 J2: 500 - math.degrees(a1) / DEG_PER_PULSE,
                 J3: 500 - math.degrees(e) / DEG_PER_PULSE,
                 J4: 500 - math.degrees(a3 - a2) / DEG_PER_PULSE}
            if not all(PULSE_MIN <= p[j] <= PULSE_MAX for j in ARM):
                continue
            cost = sum(abs(p[j] - ref[j]) for j in ARM)
            if best is None or cost < best[0]:
                best = (cost, p)
    return None if best is None else {j: int(round(v)) for j, v in best[1].items()}


def fmt(xyz, a3=None):
    s = 'x=%.1f y=%.1f z=%.1f cm' % tuple(v * 100 for v in xyz)
    return s if a3 is None else s + ', tilt=%.0f deg' % a3


def plan_line(a, b, tilt_deg, tool, seg, lead, ref):
    """Waypoints every ~`seg` metres along A->B with one fixed torch angle, plus up to `lead` metres
    of run-up before A on the same line. The servos interpolate between waypoints themselves, so few
    long segments run smoother than many tiny ones; the run-up makes every gear already push in the
    travel direction at A (backlash). A fixed angle means a tool-length error only shifts the line
    instead of bending it. Returns (path, spacing) or (None, spacing) if the line is out of reach."""
    length = math.dist(a, b)
    n = max(1, math.ceil(length / seg))
    step = length / n
    path = []
    for k in range(n + 1):
        p = ik([a[i] + k / n * (b[i] - a[i]) for i in range(3)], tilt_deg, tool, ref)
        if p is None:
            return None, step
        path.append(p)
        ref = p
    for k in range(1, math.ceil(lead / step) + 1):     # run-up, as far back as reachable
        p = ik([a[i] - k / n * (b[i] - a[i]) for i in range(3)], tilt_deg, tool, path[0])
        if p is None:
            break
        path.insert(0, p)
    return path, step


def plan_weld(a, b, tool, seg, lead, ref, prefer_tilt, max_dev=60):
    """plan_line with the preferred torch angle, else the nearest angle (5 deg steps) that reaches."""
    for d in sorted(range(-max_dev, max_dev + 1, 5), key=abs):
        path, step = plan_line(a, b, prefer_tilt + d, tool, seg, lead, ref)
        if path:
            return path, step, prefer_tilt + d
    return None, None, None


class Arm(Node):
    """Bus-servo interface. Spins in a background thread, so subclasses can add subscriptions
    and read() may be called from any thread."""

    def __init__(self, name='rospider_arm'):
        super().__init__(name)
        self.get_cli = self.create_client(GetBusServoState, '/ros_robot_controller/bus_servo/get_state')
        self.pos_pub = self.create_publisher(ServosPosition, '/ros_robot_controller/bus_servo/set_position', 10)
        self.state_pub = self.create_publisher(SetBusServoState, '/ros_robot_controller/bus_servo/set_state', 10)
        self.last_cmd = {}              # most recent commanded pulses, logged as the "action"
        self._lock = threading.Lock()
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self)
        threading.Thread(target=self._executor.spin, daemon=True).start()
        if not self.get_cli.wait_for_service(timeout_sec=10):
            raise RuntimeError('/ros_robot_controller is not running')

    def read(self, ids=ARM):
        out = {}
        with self._lock:
            for i in ids:   # one servo per request; never ask for torque state (crashes the Hiwonder node)
                for _ in range(3):  # the bus is shared with position commands: a reply is sometimes lost
                    req = GetBusServoState.Request()
                    req.cmd = [GetBusServoCmd(id=i, get_position=1)]
                    fut = self.get_cli.call_async(req)
                    end = time.monotonic() + 1
                    while not fut.done() and time.monotonic() < end:
                        time.sleep(0.002)
                    res = fut.result() if fut.done() else None
                    if res is not None and res.state and res.state[0].position:
                        out[i] = res.state[0].position[0]
                        break
                else:
                    raise RuntimeError(f'servo {i} did not answer')
        return out

    def move(self, pulses, duration):
        msg = ServosPosition()
        msg.duration = float(duration)
        msg.position = [ServoPosition(id=i, position=int(p)) for i, p in pulses.items()]
        self.pos_pub.publish(msg)
        self.last_cmd.update(pulses)

    def move_wait(self, pulses, duration):
        self.move(pulses, duration)
        time.sleep(duration + 0.2)

    def hold(self):
        """A position command re-locks the servos where they are."""
        self.move(self.read(), 0.2)

    def unload(self, ids=ARM):
        """Release torque. Any later position command locks the servo again."""
        # On this board the SDK flag is inverted: enable_torque=1 sends 0x0B, which UNLOADS the servo
        # (same as Hiwonder's actionset_editor). Verified on servo 19. 0x0C is never sent: unverified.
        for _ in range(2):
            for i in ids:
                msg = SetBusServoState()
                msg.state = [BusServoState(present_id=[1, i], enable_torque=[1, 1])]
                self.state_pub.publish(msg)
                time.sleep(0.05)

    def run_path(self, path, dt):
        """Approach path[0] slowly, then one segment per waypoint on a fixed timetable
        (so sleep jitter does not add up)."""
        self.move_wait(path[0], 1.5)
        t = time.monotonic()
        for p in path[1:]:
            self.move(p, dt)
            t += dt
            time.sleep(max(0.0, t - time.monotonic()))

    def close(self):
        try:
            self.hold()                 # stop where we are, torque on
        except Exception:
            pass
        self._executor.shutdown()
        self.destroy_node()
        if rclpy.ok():                  # Ctrl+C already shut the context down
            rclpy.shutdown()
