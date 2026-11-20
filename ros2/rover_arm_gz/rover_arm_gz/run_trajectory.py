"""Send the pick -> stow move to the joint_trajectory_controller and log its state.

Waypoints (waypoints.json, from step6f_urdf.py) are at rest, so the controller's quintic spline
between them is exactly the 10s^3 - 15s^4 + 6s^5 profile of motion_profiles.py. The controller
state (reference, measured position/velocity, effort output = torque applied in Gazebo) is logged
at every controller cycle and saved to .npz for step6f_compare.py.
"""
import json

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
from rclpy.time import Time
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

CTRL = "/joint_trajectory_controller"


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def dur(t):
    return Duration(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)))


class RunTrajectory(Node):
    def __init__(self):
        super().__init__("run_trajectory")
        self.output = self.declare_parameter("output", "gazebo_run.npz").value
        wp = json.load(open(self.declare_parameter("waypoints", "waypoints.json").value))
        self.wp, self.joints, self.t_end = wp["points"], wp["joints"], wp["t_end"]
        self.pub = self.create_publisher(JointTrajectory, f"{CTRL}/joint_trajectory", 10)
        self.create_subscription(JointTrajectoryControllerState, f"{CTRL}/controller_state", self.on_state, 4000)
        self.t0, self.done, self.log = None, False, []
        self.get_logger().info("waiting for the trajectory controller ...")

    def on_state(self, msg):
        t = stamp(msg)
        if self.t0 is None:
            self.t0 = t + 1.0                      # start 1 s from now (sim time)
            tr = JointTrajectory(joint_names=self.joints)
            tr.header.stamp = Time(seconds=self.t0).to_msg()
            tr.points = [JointTrajectoryPoint(positions=p["q"], velocities=[0.0] * 6, accelerations=[0.0] * 6,
                                              time_from_start=dur(p["t"])) for p in self.wp]
            self.pub.publish(tr)
            self.get_logger().info(f"trajectory sent at {t:.3f} s, starts at {self.t0:.3f} s")
            return
        tau = t - self.t0
        if tau < -0.2:
            return
        idx = [list(msg.joint_names).index(j) for j in self.joints]
        g = lambda a: [a[i] for i in idx] if len(a) else [np.nan] * 6
        self.log.append([tau] + g(msg.reference.positions) + g(msg.feedback.positions) +
                        g(msg.feedback.velocities) + g(msg.output.effort))
        if tau > self.t_end and not self.done:
            self.done = True
            a = np.array(self.log)
            np.savez(self.output, t=a[:, 0], q_ref=a[:, 1:7], q=a[:, 7:13], qd=a[:, 13:19], tau=a[:, 19:25])
            self.get_logger().info(f"saved {len(a)} samples to {self.output}")
            raise SystemExit


def main():
    rclpy.init()
    n = RunTrajectory()
    try:
        rclpy.spin(n)
    except SystemExit:
        pass
    n.destroy_node()
    rclpy.try_shutdown()
