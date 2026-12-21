#!/usr/bin/env python3
"""Link check between the operator PC's gateway and the on-board computer, without the controller.

Moves nothing: this node opens no motor, IMU, pad or safety board and has no path to them. It stands where the
controller stands on I3 and only reports what arrives:

    pub  /humanoid/robot_heartbeat    Heartbeat (component "link_check"), 10 Hz
    pub  /humanoid/robot_status       RobotStatus: joystick mode, emergency stop, policy NONE (so a gateway rejects
                                      every moving request while this node is up)
    sub  /humanoid/gateway_heartbeat  Heartbeat  -> rate, lost counters, version, age
    sub  /humanoid/joy_command        JoyCommand -> printed, never executed

Run it with the Zenoh bridge up (config/arti_h1/zenoh_bridge.json5) and the gateway connected. Do not run it next to
the controller: it refuses to start when another node already publishes /humanoid/robot_status.

    source ~/ros2_ws/install/setup.bash
    python3 tools/i3_link_check.py [--seconds 30] [--major 1] [--max-age 0.3]

Pass: gateway heartbeats arrived with the expected major version, none was lost, and no pause between two of them
was longer than --max-age (default: the controller's i3.watchdog_timeout in config/arti_h1/ros2.yaml).
The printed age is (local clock - message stamp): it is the network delay only when both clocks are synchronised.
Exit code: 0 pass, 1 fail, 2 error.
"""

import argparse
import sys
import time

DEFAULT_MAJOR = 1       # humanoid_interfaces major the controller speaks (kI3Major)
DEFAULT_MAX_AGE = 0.3   # s, i3.watchdog_timeout in config/arti_h1/ros2.yaml


class HeartbeatStats:
    """Counts heartbeats: lost counters, pauses, version mismatches. No ROS in here, so it is testable anywhere."""

    def __init__(self, major: int):
        self.major = major
        self.count = 0
        self.lost = 0
        self.wrong_major = 0
        self.max_pause = 0.0
        self.ages = []
        self._last_counter = None
        self._last_time = None

    def add(self, counter: int, major: int, stamp: float, now_wall: float, now_mono: float) -> None:
        self.count += 1
        if major != self.major:
            self.wrong_major += 1
        if self._last_counter is not None:
            step = (counter - self._last_counter) & 0xFFFFFFFF
            if step > 1:
                self.lost += step - 1
            self.max_pause = max(self.max_pause, now_mono - self._last_time)
        self._last_counter = counter
        self._last_time = now_mono
        self.ages.append(now_wall - stamp)

    def passed(self, max_age: float) -> bool:
        return self.count >= 2 and self.wrong_major == 0 and self.lost == 0 and self.max_pause <= max_age

    def summary(self, seconds: float) -> str:
        if not self.count:
            return "gateway heartbeat: none received"
        ages = sorted(self.ages)
        return (f"gateway heartbeat: {self.count} received ({self.count / seconds:.1f} Hz), {self.lost} lost, "
                f"{self.wrong_major} with another major, longest pause {self.max_pause * 1e3:.0f} ms, "
                f"age median {ages[len(ages) // 2] * 1e3:.1f} ms, max {ages[-1] * 1e3:.1f} ms")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--major", type=int, default=DEFAULT_MAJOR)
    ap.add_argument("--minor", type=int, default=0)
    ap.add_argument("--max-age", type=float, default=DEFAULT_MAX_AGE)
    args = ap.parse_args()

    try:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from humanoid_interfaces.msg import Heartbeat, JoyCommand, RobotStatus
    except ImportError as e:
        print(f"[i3_link_check] {e}: source the colcon workspace (ROS 2 and humanoid_interfaces) first",
              file=sys.stderr)
        return 2

    rclpy.init()
    node = rclpy.create_node("i3_link_check")
    try:
        time.sleep(1.0)   # discovery
        if node.count_publishers("/humanoid/robot_status") > 0:
            print("[i3_link_check] refused: another node publishes /humanoid/robot_status (the controller is "
                  "running). Stop it first.", file=sys.stderr)
            return 2

        stats = HeartbeatStats(args.major)
        commands = [0]
        sub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        pub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        def on_heartbeat(m) -> None:
            stats.add(m.counter, m.major, m.stamp, time.time(), time.monotonic())

        def on_command(m) -> None:
            commands[0] += 1
            print(f"  command seq {m.seq} source {m.source} request {m.request} vx {m.vx:+.3f} vy {m.vy:+.3f} "
                  f"wz {m.wz:+.3f} valid_for {m.valid_for:.2f} (major {m.major}): not executed", flush=True)

        node.create_subscription(Heartbeat, "/humanoid/gateway_heartbeat", on_heartbeat, sub_qos)
        node.create_subscription(JoyCommand, "/humanoid/joy_command", on_command, sub_qos)
        heartbeat_pub = node.create_publisher(Heartbeat, "/humanoid/robot_heartbeat", pub_qos)
        status_pub = node.create_publisher(RobotStatus, "/humanoid/robot_status", pub_qos)

        counter = [0]

        def tick() -> None:
            counter[0] += 1
            h = Heartbeat()
            h.major, h.minor, h.stamp, h.component, h.counter = args.major, args.minor, time.time(), "link_check", counter[0]
            heartbeat_pub.publish(h)
            s = RobotStatus()
            s.major, s.minor, s.stamp, s.seq = args.major, args.minor, time.time(), counter[0]
            s.mode = RobotStatus.MODE_JOYSTICK
            s.policy = JoyCommand.REQUEST_NONE
            s.stop_level = RobotStatus.STOP_EMERGENCY
            s.battery_soc = -1.0
            status_pub.publish(s)

        node.create_timer(0.1, tick)
        print(f"i3_link_check: {args.seconds:.0f} s, expecting major {args.major}. Status sent: joystick mode, "
              "emergency stop.", flush=True)

        end = time.monotonic() + args.seconds
        next_report = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() >= next_report:
                next_report += 5.0
                print(f"  {stats.count} gateway heartbeats, {commands[0]} commands so far", flush=True)

        print(stats.summary(args.seconds))
        print(f"commands received: {commands[0]}")
        ok = stats.passed(args.max_age)
        print(f"{'PASS' if ok else 'FAIL'}: heartbeats with major {args.major}, none lost, no pause over "
              f"{args.max_age * 1e3:.0f} ms")
        return 0 if ok else 1
    except KeyboardInterrupt:
        print("stopped by Ctrl-C: no result")
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
