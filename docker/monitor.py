#!/usr/bin/env python3
"""Racing monitor for the headless Fast-Racing demo.

Replaces the RViz "3D Nav Goal" click and the racing monitor described in the paper (Sect. IV-B):
waits for the global map, sends one goal to the waypoint generator (the planner ignores its
position and always plans from (0, 0, 1) through all gates to the finish gate), then records the
drone odometry until it stops at the finish gate. Gate centres and collision information are read
directly from AirSim over its msgpack-RPC port (same calls as se3_node_cpu.cpp).

Writes odometry samples and a summary to $OUT_DIR and prints the paper's score
S = 100 - Tf + 4 * NG (- 30 on collision), Eq. (38).
"""
import json
import math
import os
import re
import socket
import sys
import time

import msgpack
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PolynomialTrajectory
from sensor_msgs.msg import PointCloud2


class AirSimRpc:
    """Minimal msgpack-RPC client (the protocol AirSim's rpclib server speaks)."""

    def __init__(self, host="127.0.0.1", port=41451):
        self.sock = socket.create_connection((host, port), timeout=30)
        self.unpacker = msgpack.Unpacker(raw=False)
        self.msgid = 0

    def call(self, method, *params):
        self.msgid += 1
        self.sock.sendall(msgpack.packb([0, self.msgid, method, list(params)], use_bin_type=True))
        while True:
            for msg in self.unpacker:
                if msg[0] == 1 and msg[1] == self.msgid:
                    if msg[2] is not None:
                        raise RuntimeError("%s: %s" % (method, msg[2]))
                    return msg[3]
            data = self.sock.recv(65536)
            if not data:
                raise RuntimeError("AirSim RPC connection closed")
            self.unpacker.feed(data)


def enu(pose):
    """AirSim NED pose -> ENU position, as in se3_node_cpu.cpp."""
    p = pose["position"]
    return (p["y_val"], p["x_val"], -p["z_val"])


def corners(rpc, names):
    return [enu(rpc.call("simGetObjectPose", n)) for n in names]


def mean(pts):
    return tuple(sum(c[i] for c in pts) / len(pts) for i in range(3))


class Monitor:
    def __init__(self):
        self.map_seen = False
        self.traj = None
        self.traj_stamp = None
        self.traj_wall = None
        self.odom = []  # (t, x, y, z, speed)
        rospy.Subscriber("/airsim_global_map", PointCloud2, self.on_map, queue_size=1)
        rospy.Subscriber("/trajectory", PolynomialTrajectory, self.on_traj, queue_size=1)
        rospy.Subscriber("/airsim_node/drone_1/odom_local_enu", Odometry, self.on_odom, queue_size=50)
        self.goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=1, latch=True)

    def on_map(self, msg):
        self.map_seen = msg.width > 0

    def on_traj(self, msg):
        if self.traj is None:
            self.traj = msg
            self.traj_wall = time.monotonic()
            # simulation time (AirSim odometry stamps, scaled by ClockSpeed) of the trajectory's arrival
            self.traj_stamp = self.odom[-1][0] if self.odom else float("nan")

    def on_odom(self, msg):
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        self.odom.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)))


def wait_for(cond, timeout, what):
    t0 = time.monotonic()
    while not cond():
        if rospy.is_shutdown() or time.monotonic() - t0 > timeout:
            print("[monitor] timeout waiting for %s" % what)
            return False
        time.sleep(0.2)
    return True


def main():
    out_dir = os.environ.get("OUT_DIR", ".")
    plan_timeout = float(os.environ.get("PLAN_TIMEOUT", "600"))
    race_timeout = float(os.environ.get("RACE_TIMEOUT", "180"))
    goal_tol = float(os.environ.get("GOAL_TOL", "1.0"))
    rospy.init_node("racing_monitor", disable_signals=True)
    rpc = AirSimRpc()
    n_gates = len(rpc.call("simListSceneObjects", "gate.*")) // 4
    gate_corners = [corners(rpc, ["gate%d%d" % (g, k) for k in range(1, 5)]) for g in range(n_gates)]
    gates = [mean(c) for c in gate_corners]
    # inner radius: half the distance between the closest pair of opposite-ish corners
    half = [min(math.dist(p, c) for p in cs) for cs, c in zip(gate_corners, gates)]
    goal = mean(corners(rpc, ["goal%d" % k for k in range(1, 5)]))
    print("[monitor] %d gates, finish gate at (%.2f, %.2f, %.2f)" % ((n_gates,) + goal))
    for g, (c, h) in enumerate(zip(gates, half)):
        print("[monitor] gate %d centre (%.2f, %.2f, %.2f) centre-corner %.2f m" % ((g,) + c + (h,)))

    mon = Monitor()
    if not wait_for(lambda: mon.map_seen and len(mon.odom) > 0, 300, "global map and odometry"):
        return 2
    time.sleep(float(os.environ.get("MAP_SETTLE", "15")))  # the map node republishes 10 times at 1 Hz
    msg = PoseStamped()
    msg.header.frame_id = "world_enu"
    msg.header.stamp = rospy.Time.now()
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
    msg.pose.orientation.w = 1.0
    mon.goal_pub.publish(msg)
    print("[monitor] goal sent (replaces the RViz 3D Nav Goal); drone at (%.2f, %.2f, %.2f), speed %.2f m/s"
          % mon.odom[-1][1:])
    t_goal = time.monotonic()
    if not wait_for(lambda: mon.traj is not None, plan_timeout, "the planned trajectory"):
        return 2
    traj = mon.traj
    t_plan_total = sum(traj.time)
    print("[monitor] trajectory received %.1f s after the goal: %d pieces, duration %.2f s"
          % (mon.traj_wall - t_goal, traj.num_segment, t_plan_total))
    t0 = mon.traj_stamp
    print("[monitor] drone at (%.2f, %.2f, %.2f), speed %.2f m/s when the trajectory arrived" % mon.odom[-1][1:])

    def at_goal():
        if not mon.odom:
            return False
        _, x, y, z, s = mon.odom[-1]
        return math.dist((x, y, z), goal) < goal_tol and s < 0.5

    reached = wait_for(at_goal, race_timeout, "the finish gate")
    t_end = mon.odom[-1][0]
    collision = rpc.call("simGetCollisionInfo", "drone_1")
    flight = [o for o in mon.odom if o[0] >= t0]
    # race time (simulation seconds): from the trajectory arriving to the first sample within goal_tol of the finish gate
    tf = next((o[0] - t0 for o in flight if math.dist(o[1:4], goal) < goal_tol), float("nan"))
    min_d = []
    passed = 0
    for c, h in zip(gates, half):
        d = min(math.dist(o[1:4], c) for o in flight) if flight else float("inf")
        min_d.append(d)
        # passed: within the gate's half-side (centre-corner distance / sqrt 2) of its centre
        if d < h / math.sqrt(2.0):
            passed += 1
    # the paper's NG counts the finish gate too (track(a): 14 gates + finish = 15 in Table II)
    passed += 1 if reached else 0
    vmax = max((o[4] for o in flight), default=0.0)
    length = sum(math.dist(a[1:4], b[1:4]) for a, b in zip(flight, flight[1:]))
    has_col = bool(collision.get("has_collided", False))
    col_obj = collision.get("object_name", "")
    score = 100.0 - tf + 4 * passed - (30.0 if has_col else 0.0)
    summary = {
        "gates": n_gates + 1, "gates_passed": passed, "gate_min_dist": min_d, "gate_centre_corner": half,
        "reached_finish": reached, "race_time_s": tf, "planned_duration_s": t_plan_total,
        "flight_length_m": length, "max_speed_mps": vmax, "collision": has_col,
        "collision_object": col_obj, "score": score, "samples": len(flight),
        "monitor_sim_s": t_end - t0, "monitor_wall_s": time.monotonic() - mon.traj_wall,
    }
    with open(os.path.join(out_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1)
    with open(os.path.join(out_dir, "odom.csv"), "w") as f:
        f.write("t,x,y,z,speed\n")
        for o in mon.odom:  # all samples; t < 0 is before the trajectory arrived
            f.write("%.3f,%.3f,%.3f,%.3f,%.3f\n" % ((o[0] - t0,) + o[1:]))
    for g, d in enumerate(min_d):
        print("[monitor] gate %d min distance %.2f m" % (g, d))
    print("[monitor] reached_finish=%s race_time=%.2f s planned_duration=%.2f s gates=%d/%d "
          "collision=%s %s max_speed=%.2f m/s length=%.1f m score=%.2f"
          % (reached, tf, t_plan_total, passed, n_gates + 1, has_col, re.sub(r"\s+", "_", col_obj) or "-",
             vmax, length, score))
    return 0


if __name__ == "__main__":
    sys.exit(main())
