#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SITL 专用：Gazebo 飞艇气囊实时压强 -> ROS 2 外部恒压系统只读输入桥接节点。

仅在 Gazebo SITL 仿真且 vehicle_type == bionic_airship 时启动：
- 订阅 Gazebo 话题: /world/<gz_world>/model/<gz_model_name>/airship/envelope_pressure (gz.msgs.Double)
- 转发至 ROS 2 话题: /<namespace>/airship/external_pressure_pa (std_msgs/Float32)

实机部署时不启动本节点，由真实外部恒压系统直接向 airship_pressure_node 供数。
"""

from __future__ import annotations

import math
import os
import re
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Float32


def resolve_gz_binary() -> str:
    vendor_gz = '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz'
    if os.path.isfile(vendor_gz) and os.access(vendor_gz, os.X_OK):
        return vendor_gz
    found = shutil.which('gz')
    if found:
        return found
    return 'gz'


def parse_gz_double_line(line: str):
    """解析 `gz topic -e` 输出中的 `data: <float>` 行，失败返回 None。"""
    if not line:
        return None
    m = re.search(r'data\s*:\s*([-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)', line)
    if not m:
        return None
    try:
        v = float(m.group(1))
        return v if math.isfinite(v) else None
    except ValueError:
        return None


class GzAirshipPressureBridgeNode(Node):
    """Gazebo 飞艇实时压强 -> ROS 2 外部恒压输入桥接节点。"""

    def __init__(self):
        super().__init__('gz_airship_pressure_bridge')
        self.declare_parameter('gz_world', 'default')
        self.declare_parameter('gz_model_name', 'bionic_airship_0')
        self.declare_parameter('output_topic', 'airship/external_pressure_pa')

        self.gz_world = str(self.get_parameter('gz_world').value or 'default').strip()
        self.gz_model_name = str(self.get_parameter('gz_model_name').value or 'bionic_airship_0').strip()
        self.output_topic = str(self.get_parameter('output_topic').value or 'airship/external_pressure_pa').strip()
        self.gz_topic = f'/world/{self.gz_world}/model/{self.gz_model_name}/airship/envelope_pressure'

        qos_reliable = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Float32, self.output_topic, qos_reliable)

        self._stop_event = threading.Event()
        self._proc = None
        self._worker = threading.Thread(target=self._bridge_loop, daemon=True)
        self._worker.start()

        self.get_logger().info(
            f'🌉 SITL 飞艇气囊压强桥接已启动: gz[{self.gz_topic}] -> ros2[{self.output_topic}]'
        )

    def _bridge_loop(self):
        gz_bin = resolve_gz_binary()
        while not self._stop_event.is_set() and rclpy.ok():
            try:
                proc = subprocess.Popen(
                    [gz_bin, 'topic', '-e', '-t', self.gz_topic],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    bufsize=1,
                )
                self._proc = proc
                if proc.stdout is not None:
                    for raw_line in proc.stdout:
                        if self._stop_event.is_set():
                            break
                        val = parse_gz_double_line(raw_line)
                        if val is not None:
                            msg = Float32()
                            msg.data = float(val)
                            self.pub.publish(msg)
                proc.wait(timeout=2.0)
            except Exception:
                pass
            finally:
                self._terminate_proc()
            if not self._stop_event.is_set():
                time.sleep(1.0)

    def _terminate_proc(self):
        p = self._proc
        self._proc = None
        if p is not None and p.poll() is None:
            try:
                p.terminate()
                p.wait(timeout=1.0)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass

    def destroy_node(self):
        self._stop_event.set()
        self._terminate_proc()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GzAirshipPressureBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
