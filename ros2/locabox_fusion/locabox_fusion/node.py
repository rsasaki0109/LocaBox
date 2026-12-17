"""ROS 2 node around GnssOdomFusion (scripts/fuse_gnss_odom.py).

Subscribes:  odometry (nav_msgs/Odometry, any odometry frame) and fixes (sensor_msgs/NavSatFix)
Publishes:   /locabox/pose (PoseWithCovarianceStamped in map), /locabox/diagnostics,
             TF map -> <odometry frame>
"""

import math
import os
import sys

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import NavSatFix
from tf2_ros import TransformBroadcaster

sys.path.insert(0, os.path.dirname(__file__))  # the shared modules import each other as top-level modules
import fuse_gnss_odom as fg  # noqa: E402
import geodesy  # noqa: E402


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class FusionNode(Node):
    def __init__(self):
        super().__init__("gnss_odom_fusion")
        p = self.declare_parameter
        odom_topic = p("odom_topic", "/Odometry").value
        fix_topic = p("fix_topic", "/gnss/fix").value
        origin = list(p("origin", [0.0]).value)
        self.origin = tuple(origin) if len(origin) == 3 else None
        lever = tuple(p("antenna_lever", [0.0, 0.0, 0.0]).value)
        self.min_status = p("min_status", 0).value
        self.map_frame = p("map_frame", "map").value
        params = dict(
            sigma_h=p("sigma_h", 0.02).value, sigma_v=p("sigma_v", 0.04).value, k_pos=p("k_pos", 0.03).value,
            k_yaw=math.radians(p("k_yaw_deg", 0.05).value), k_tilt=math.radians(p("k_tilt_deg", 0.002).value),
            init_span=p("init_span", 10.0).value, min_fix_interval=p("min_fix_interval", 1.0).value,
            reacquire_after=p("reacquire_after", 5.0).value, confirm=p("confirm", 5).value)
        self.core = fg.GnssOdomFusion(lever, **params)
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=1000)
        self.create_subscription(Odometry, odom_topic, self.on_odom, qos)
        self.create_subscription(NavSatFix, fix_topic, self.on_fix, qos)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/locabox/pose", 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, "/locabox/diagnostics", 10)
        self.tf = TransformBroadcaster(self)
        self.last_odom_t = None
        self.create_timer(1.0, self.publish_diagnostics)
        self.get_logger().info(f"fusing {odom_topic} with {fix_topic}, origin {self.origin or 'first fix'}")

    def on_fix(self, msg):
        if msg.status.status < self.min_status or any(math.isnan(v) for v in (msg.latitude, msg.longitude, msg.altitude)):
            return
        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude, msg.altitude)
            self.get_logger().info(f"map origin set to first fix {self.origin}")
        self.core.add_fix(stamp_s(msg.header.stamp), geodesy.lla_to_enu(msg.latitude, msg.longitude, msg.altitude, self.origin))

    def on_odom(self, msg):
        t = stamp_s(msg.header.stamp)
        self.last_odom_t = t
        pp, oo = msg.pose.pose.position, msg.pose.pose.orientation
        out = self.core.add_odom(t, (pp.x, pp.y, pp.z), (oo.x, oo.y, oo.z, oo.w))
        if out is None:
            return
        _, pm, q = out
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.map_frame
        pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z = pm
        o = pose.pose.pose.orientation
        o.x, o.y, o.z, o.w = q
        # frame translation uncertainty only (does not include odometry noise)
        P = self.core.filt.P
        cov = [0.0] * 36
        for i in range(3):
            for j in range(3):
                cov[i * 6 + j] = P[3 + i][3 + j]
                cov[(3 + i) * 6 + 3 + j] = P[i][j]
        pose.pose.covariance = cov
        self.pose_pub.publish(pose)
        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = msg.header.frame_id or "odom"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = self.core.filt.t
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = self.core.filt.q
        self.tf.sendTransform(tf)

    def publish_diagnostics(self):
        core = self.core
        st = DiagnosticStatus(name="locabox/gnss_odom_fusion", hardware_id="locabox")
        if not core.initialized:
            st.level, st.message = DiagnosticStatus.WARN, "waiting for fixes spanning init_span"
        else:
            since = (self.last_odom_t or 0.0) - core.last_used
            std_h, std_u = core.position_std()
            st.level = DiagnosticStatus.OK if since < core.reacquire_after else DiagnosticStatus.WARN
            st.message = "tracking" if since < core.reacquire_after else "GNSS outage: odometry only"
            st.values += [KeyValue(key="since_last_used_fix_s", value=f"{since:.1f}"),
                          KeyValue(key="frame_std_h_m", value=f"{std_h:.3f}"),
                          KeyValue(key="frame_std_v_m", value=f"{std_u:.3f}")]
        st.values += [KeyValue(key="fixes_used", value=str(core.used)),
                      KeyValue(key="fixes_rejected", value=str(core.rejected)),
                      KeyValue(key="fixes_received", value=str(core.fixes_total))]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(st)
        self.diag_pub.publish(arr)


def main():
    rclpy.init()
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
