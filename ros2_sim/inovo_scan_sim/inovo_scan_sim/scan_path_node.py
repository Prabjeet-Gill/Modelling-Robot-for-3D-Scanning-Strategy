"""
ROS 2 node: plans one scan path for the Inovo arm (with or without the
Polyga scanner), then plays it back by publishing /joint_states, so
robot_state_publisher moves the model in RViz. Waypoints, the centre point
and the scanned object are published as markers on /scan_markers.

Parameters (set by the launch file or config/scan_paths.yaml):
  path           hemisphere | square | spiral
  scanner        true = Polyga scanner fitted, false = bare flange
  scanner_model  e.g. "Compact S1"
  loop           repeat the motion (back and forth)
  results_dir    where comparison_results.csv and joint angles are saved
  plan_only      plan, save the results and exit without playing the motion
  hemisphere.*, square.*, spiral.*   path settings (see paths.py)
"""
import os

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from .description import build_urdf
from .paths import BUILDERS, DEFAULTS
from .planner import DT, Planner, bare_flange, densify, polyga_scanner, report


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class ScanPathNode(Node):
    def __init__(self):
        super().__init__("scan_path_node")
        flexible = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("path", "hemisphere")
        self.declare_parameter("scanner", True)
        self.declare_parameter("scanner_model", "Compact S1")
        self.declare_parameter("show_beam", True)
        self.declare_parameter("loop", False)
        self.declare_parameter("plan_only", False)
        self.declare_parameter("results_dir", os.path.expanduser("~/ros2_ws/scan_results"))
        for path_name, settings in DEFAULTS.items():
            for key, value in settings.items():
                self.declare_parameter(f"{path_name}.{key}", value, flexible)

        path = self.get_parameter("path").value
        with_scanner = bool(self.get_parameter("scanner").value)
        model = self.get_parameter("scanner_model").value
        self.loop = bool(self.get_parameter("loop").value)
        results_dir = os.path.expanduser(self.get_parameter("results_dir").value)
        if path not in BUILDERS:
            raise ValueError(f"path must be one of {list(BUILDERS)}, got '{path}'")
        settings = {k: self.get_parameter(f"{path}.{k}").value for k in DEFAULTS[path]}

        log = self.get_logger().info
        tool = polyga_scanner(model) if with_scanner else bare_flange()
        urdf = build_urdf(with_scanner, model, bool(self.get_parameter("show_beam").value))
        self.planner = Planner(urdf, tool, log=log)
        log(f"Planning '{path}' with tool: {tool.name}")

        spec = BUILDERS[path](settings, with_scanner, log=log)
        qs, reached, stats = self.planner.solve_path(spec["poses"])
        run_name = f"{path}_scanner" if with_scanner else path
        report(self.planner, run_name, qs, reached, stats, results_dir, log=log)
        self.plan_only = bool(self.get_parameter("plan_only").value)
        if self.plan_only:
            return

        self.traj = densify(qs)
        self.frame = 0
        self.joint_names = self.planner.chain.joint_names
        self.markers = self._make_markers(spec, reached, tool, path)

        self.js_pub = self.create_publisher(JointState, "joint_states", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "scan_markers", 10)
        self.create_timer(DT, self._step)
        self.create_timer(1.0, self._publish_markers)
        log(f"Playing {len(self.traj)} frames ({len(self.traj) * DT:.0f} s). "
            f"Open RViz in the Graphical Tools window to watch.")

    # ------------------------------------------------------------------
    def _step(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [float(v) for v in self.traj[self.frame]]
        self.js_pub.publish(msg)

        if self.frame < len(self.traj) - 1:
            self.frame += 1
        elif self.loop:
            self.traj = self.traj[::-1]
            self.frame = 0

    def _publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = stamp
        self.marker_pub.publish(self.markers)

    def _make_markers(self, spec, reached, tool, path):
        arr = MarkerArray()

        def base(mid, mtype, ns):
            m = Marker()
            m.header.frame_id = "world"
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        pts = [tool.front_point(T) for T in reached]
        step = max(1, len(pts) // 150)
        wp = base(0, Marker.SPHERE_LIST, "waypoints")
        wp.scale.x = wp.scale.y = wp.scale.z = 0.012
        wp.color = _color(0.2, 0.5, 1.0)
        wp.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts[::step]]
        arr.markers.append(wp)

        line = base(1, Marker.LINE_STRIP, "path")
        line.scale.x = 0.003
        line.color = _color(0.5, 0.8, 1.0, 0.8)
        line.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
        arr.markers.append(line)

        c = spec["centre"]
        centre = base(2, Marker.SPHERE, "centre")
        centre.pose.position = Point(x=float(c[0]), y=float(c[1]), z=float(c[2]))
        centre.scale.x = centre.scale.y = centre.scale.z = 0.03
        centre.color = _color(1.0, 0.2, 0.2)
        arr.markers.append(centre)

        if spec["object"] is not None:
            oc, size = spec["object"]
            obj = base(3, Marker.CUBE, "object")
            obj.pose.position = Point(x=float(oc[0]), y=float(oc[1]), z=float(oc[2]))
            obj.scale.x, obj.scale.y, obj.scale.z = (float(v) for v in size)
            obj.color = _color(0.9, 0.75, 0.2)
            arr.markers.append(obj)

        label = base(4, Marker.TEXT_VIEW_FACING, "label")
        label.pose.position = Point(x=0.35, y=-0.65, z=0.05)
        label.scale.z = 0.05
        label.color = _color(1.0, 1.0, 1.0)
        label.text = f"{path} | {tool.name}"
        arr.markers.append(label)
        return arr


def main(args=None):
    rclpy.init(args=args)
    node = ScanPathNode()
    try:
        if not node.plan_only:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
