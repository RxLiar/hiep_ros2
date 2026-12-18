"""config_info_node - publishes /agv/config_info once (transient_local) and keeps checking the files.

    ros2 run agv_config config_info_node --ros-args -p robot:=BUSAN_AMR_01

It reads the manifest written by `agv_config generate`. Every 30 s it recomputes the hash from the source files: if
somebody edited them after the outputs were generated, `sources_verified` turns false (later: error E017).
"""
from __future__ import annotations

import json
import os

from agv_config import loader
from agv_config.generators import MANIFEST, default_out_dir


def read_manifest(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def main(args=None) -> None:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from agv_interfaces.msg import ConfigInfo, ErrorEvent

    class ConfigInfoNode(Node):
        def __init__(self):
            super().__init__("config_info")
            self.declare_parameter("robot", "BUSAN_AMR_01")
            self.declare_parameter("manifest", "")
            self.declare_parameter("config_root", "")
            self.declare_parameter("overrides", "")
            self.robot = str(self.get_parameter("robot").value)
            path = str(self.get_parameter("manifest").value) or os.path.join(default_out_dir(self.robot), MANIFEST)
            try:
                self.manifest = read_manifest(path)
            except (OSError, ValueError) as exc:
                self.get_logger().error(f"Không đọc được manifest {path}: {exc}. Chạy: agv_config generate {self.robot}")
                raise SystemExit(1)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.create_publisher(ConfigInfo, "/agv/config_info", qos)
            self.report_pub = self.create_publisher(ErrorEvent, "/agv/errors/report", 10)
            self.verified = True
            self._publish()
            self.create_timer(30.0, self._check)

        def _check(self):
            root = str(self.get_parameter("config_root").value) or None
            over = str(self.get_parameter("overrides").value) or None
            ok = loader.verify(self.manifest["config_hash"], self.robot, root, over)
            self._report_e017(not ok)                  # repeated every check, so the error manager never loses it
            if ok != self.verified:
                self.verified = ok
                if ok:
                    self.get_logger().info("Cấu hình khớp với file đã sinh")
                else:
                    self.get_logger().warning(
                        "Cấu hình trên đĩa ĐÃ THAY ĐỔI sau khi sinh file: chạy lại `agv_config generate` rồi khởi động lại node"
                    )
                self._publish()

        def _report_e017(self, present: bool):
            r = ErrorEvent()
            r.stamp = self.get_clock().now().to_msg()
            r.code, r.source = "E017", "config"
            r.detail = ("cấu hình trên đĩa khác với file đã sinh (hash " + self.manifest["config_hash"][:12] + ")") if present else ""
            r.state = ErrorEvent.STATE_RAISED if present else ErrorEvent.STATE_CLEARED
            self.report_pub.publish(r)

        def _publish(self):
            m = self.manifest
            msg = ConfigInfo()
            msg.loaded_at = self.get_clock().now().to_msg()
            msg.schema_version = str(m["schema_version"])
            msg.model, msg.robot_name = m["model"], m["robot"]
            msg.config_version, msg.config_hash = m["config_version"], m["config_hash"]
            msg.sources_verified = self.verified
            msg.warnings = list(m.get("warnings", []))
            self.pub.publish(msg)

    rclpy.init(args=args)
    node = ConfigInfoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
