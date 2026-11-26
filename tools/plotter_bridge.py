#!/usr/bin/python3
"""把 sp_vision 的 Plotter UDP JSON 桥接到 ROS2，供 Foxglove Studio 可视化。

原理：
    auto_aim_test 等程序 -> tools::Plotter -> UDP 127.0.0.1:9870 (JSON)
                                                   |
                                         本脚本监听该端口
                                                   |
                                         发布 /plotter/<字段> 话题
                                                   |
                                     foxglove_bridge :8765
                                                   |
                                          Foxglove Studio

用法：
    source /opt/ros/humble/setup.bash
    /usr/bin/python3 tools/plotter_bridge.py
    # 另开终端
    ros2 run foxglove_bridge foxglove_bridge

注意：必须用 /usr/bin/python3（3.10），系统里默认的 python3.13 没有 rclpy。
"""

import argparse
import json
import socket
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64, String


class PlotterBridge(Node):
    def __init__(self, port, prefix, raw):
        super().__init__("plotter_bridge")
        self.prefix = prefix.rstrip("/")
        self.pubs = {}
        self.count = 0

        self.raw_pub = None
        if raw:
            self.raw_pub = self.create_publisher(String, f"{self.prefix}/json", 10)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(1.0)

        self.get_logger().info(
            f"监听 UDP 0.0.0.0:{port}，发布到 {self.prefix}/<字段>"
        )

    def _pub(self, name, msg_cls):
        key = (name, msg_cls.__name__)
        pub = self.pubs.get(key)
        if pub is None:
            pub = self.create_publisher(msg_cls, f"{self.prefix}/{name}", 10)
            self.pubs[key] = pub
        return pub

    def _handle(self, payload):
        try:
            obj = json.loads(payload)
        except Exception:
            return
        if not isinstance(obj, dict):
            return

        if self.raw_pub is not None:
            msg = String()
            msg.data = payload.decode("utf-8", "replace")
            self.raw_pub.publish(msg)

        for key, value in obj.items():
            name = str(key).replace(".", "_")
            if isinstance(value, bool):
                msg = Bool()
                msg.data = value
                self._pub(name, Bool).publish(msg)
            elif isinstance(value, (int, float)):
                msg = Float64()
                msg.data = float(value)
                self._pub(name, Float64).publish(msg)
            elif isinstance(value, str):
                msg = String()
                msg.data = value
                self._pub(name, String).publish(msg)

        self.count += 1
        if self.count % 300 == 0:
            self.get_logger().info(
                f"已转发 {self.count} 帧，{len(self.pubs)} 个字段话题"
            )

    def run(self):
        while rclpy.ok():
            try:
                payload, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                rclpy.spin_once(self, timeout_sec=0)
                continue
            self._handle(payload)


def main():
    parser = argparse.ArgumentParser(description="Plotter UDP JSON -> ROS2")
    parser.add_argument("--port", type=int, default=9870, help="监听端口，默认 9870")
    parser.add_argument(
        "--prefix", default="/plotter", help="话题前缀，默认 /plotter"
    )
    parser.add_argument(
        "--raw", action="store_true", help="额外发布原始 JSON 到 <prefix>/json"
    )
    args = parser.parse_args()

    rclpy.init()
    node = PlotterBridge(args.port, args.prefix, args.raw)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
