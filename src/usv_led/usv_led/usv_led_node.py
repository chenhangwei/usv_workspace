"""
无人载具 LED 光场控制节点

支持：
1. 不同载具不同灯带长度/分区数 (pixel_count + extend_times 参数化自适应)
2. 四层优先级状态机 (SAFETY > MANEUVER > CUE > AMBIENT)
3. 基于全局同步时钟与 3D 位姿的集群时空光场 (3D涟漪/空间扫光/高度极光/多米诺波)
4. 运动耦合与特技联动 (速度映射 + 仿生海豚翻滚自动流光爆闪)
5. 向后兼容旧版字符串指令、编排器简写与结构化 JSON 协议
"""

import json
import math
import re
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

from common_interfaces.msg import UsvStatus
from common_utils import ParamLoader, ParamValidator, SerialResourceManager
from usv_led.led_effect_engine import (
    LedEffectEngine,
    VehicleMotionState,
    parse_led_command,
)


def _extract_roll_from_quat(x: float, y: float, z: float, w: float) -> float:
    """从四元数计算横滚角 roll (rad)。"""
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    return math.atan2(sinr_cosp, cosr_cosp)


def _infer_agent_index(namespace: str) -> int:
    """从命名空间 (如 /usv_03) 推断载具序号，默认 0。"""
    match = re.search(r'(\d+)$', (namespace or '').strip('/'))
    return int(match.group(1)) if match else 0


class UsvLedNode(Node):
    """无人载具 LED 光场控制节点。"""

    ROLL_TRIGGER_RAD = 0.70          # 翻滚联动触发阈值 (~40°)
    ROLL_TRIGGER_COOLDOWN_S = 4.5    # 翻滚联动冷却时间 (s)
    STATE_PUBLISH_MIN_INTERVAL_S = 0.15  # 高频动画状态回传最小间隔 (s)

    def __init__(self):
        super().__init__('usv_led_node')

        self.qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        param_loader = ParamLoader(self)
        port = param_loader.load_param(
            'port',
            '/dev/ttyUSB0',
            ParamValidator.non_empty_string,
            'LED串口路径',
        )
        baud = param_loader.load_param(
            'baudrate',
            115200,
            lambda x: x in [9600, 19200, 38400, 57600, 115200],
            'LED波特率',
        )
        timeout = param_loader.load_param(
            'timeout',
            1.0,
            ParamValidator.positive,
            '串口超时(秒)',
        )

        self.serial_manager = SerialResourceManager(self.get_logger())
        if not self.serial_manager.open(port, baud, timeout):
            self.get_logger().error('初始化LED串口失败，将以无硬件模式运行')

        # 硬件灯带参数（按机型差异化配置）
        self.declare_parameter('pixel_count', 1)
        self.declare_parameter('extend_times', 60)
        self.declare_parameter('agent_index', -1)
        self.declare_parameter('enable_maneuver_fx', True)

        # 经典参数保留以完全向后兼容
        self.declare_parameter(
            'color_list',
            [255, 0, 0, 255, 127, 0, 255, 255, 0, 0, 255, 0, 0, 255, 255, 0, 0, 255, 139, 0, 255],
        )
        self.declare_parameter('timer_period_high', 0.03)
        self.declare_parameter('timer_period_low', 0.5)
        self.declare_parameter('transition_duration', 3.0)
        self.declare_parameter('hold_duration', 10.0)
        self.declare_parameter('breath_step', 6)
        self.declare_parameter('color_select_transition_duration', 3.0)

        self.pixel_count = max(1, int(self.get_parameter('pixel_count').value))
        self.extend_times = max(1, int(self.get_parameter('extend_times').value))
        cfg_idx = int(self.get_parameter('agent_index').value)
        self.agent_index = cfg_idx if cfg_idx >= 0 else _infer_agent_index(self.get_namespace())
        self.enable_maneuver_fx = bool(self.get_parameter('enable_maneuver_fx').value)

        color_list_param = self.get_parameter('color_list').get_parameter_value().integer_array_value
        self.color_list = []
        for i in range(0, len(color_list_param), 3):
            if i + 2 < len(color_list_param):
                self.color_list.append((
                    int(color_list_param[i]),
                    int(color_list_param[i + 1]),
                    int(color_list_param[i + 2]),
                ))

        self.transition_duration = float(self.get_parameter('transition_duration').value)
        self.hold_duration = float(self.get_parameter('hold_duration').value)
        self.timer_period_high = float(self.get_parameter('timer_period_high').value)
        self.timer_period_low = float(self.get_parameter('timer_period_low').value)

        # 核心时空光场引擎
        self.engine = LedEffectEngine(
            pixel_count=self.pixel_count,
            default_transition_s=self.transition_duration,
            default_hold_s=self.hold_duration,
        )
        self.motion_state = VehicleMotionState(agent_index=self.agent_index)
        self._last_roll_fx_time = 0.0
        self.is_low_battery_level = False

        # 通信订阅与发布 (RELIABLE QoS 确保跨 Zenoh 不丢关键切灯指令)
        self.gs_led_sub = self.create_subscription(
            String,
            'gs_led_command',
            self.gs_led_callback,
            self.qos_reliable,
        )
        self.low_voltage_mode_sub = self.create_subscription(
            Bool,
            'low_voltage_mode',
            self.low_voltage_mode_callback,
            self.qos_reliable,
        )
        self.usv_state_sub = self.create_subscription(
            UsvStatus,
            'usv_state',
            self.usv_state_callback,
            self.qos_reliable,
        )
        self.led_state_pub = self.create_publisher(
            String,
            'led_state',
            self.qos_reliable,
        )

        self._last_sent_frame = None
        self._last_published_state = None
        self._last_publish_time = 0.0
        self.current_timer_period = self.timer_period_low
        self.timer = self.create_timer(self.current_timer_period, self.timer_callback)

        self._publish_led_state((0, 0, 0), 'led_off', force=True)
        self.get_logger().info(
            f'USV LED 光场节点启动完成: pixel_count={self.pixel_count}, '
            f'extend_times={self.extend_times}, agent_index={self.agent_index}, '
            f'maneuver_fx={self.enable_maneuver_fx}'
        )

    def build_command(self, rgb_data, extend_times=None):
        """
        构建灯带控制串口指令：
        DD 55 EE 00 00 00 01 00 99 01 00 00 [数据长度2字节大端] [扩展次数2字节大端] [RBG数据] AA BB
        """
        try:
            ext = self.extend_times if extend_times is None else max(1, int(extend_times))
            header = bytes.fromhex('DD55EE')
            group_addr = bytes.fromhex('0000')
            device_addr = bytes.fromhex('0001')
            port = bytes.fromhex('00')
            func = bytes.fromhex('99')
            led_type = bytes.fromhex('01')
            reserved = bytes.fromhex('0000')

            # 转换为硬件要求的 RBG 顺序（支持多段像素）
            rbg_data = []
            for i in range(0, len(rgb_data), 3):
                if i + 2 < len(rgb_data):
                    r = max(0, min(255, int(rgb_data[i])))
                    g = max(0, min(255, int(rgb_data[i + 1])))
                    b = max(0, min(255, int(rgb_data[i + 2])))
                    rbg_data.extend([r, b, g])

            data_len = len(rbg_data).to_bytes(2, 'big')
            extend_bytes = ext.to_bytes(2, 'big')
            tail = bytes.fromhex('AABB')
            return (
                header + group_addr + device_addr + port + func + led_type + reserved
                + data_len + extend_bytes + bytes(rbg_data) + tail
            )
        except Exception as e:
            self.get_logger().error(f'构建串口指令时发生错误: {e}')
            return bytes()

    def _publish_led_state(self, color, mode_label: str, force: bool = False):
        """向地面站发布当前 LED 代表色与模式（带高频限频）。"""
        try:
            now = time.time()
            sanitized = [max(0, min(255, int(c))) for c in color[:3]]
            state_key = (mode_label, tuple(sanitized))
            if not force:
                if state_key == self._last_published_state:
                    return
                if (
                    self._last_published_state is not None
                    and self._last_published_state[0] == mode_label
                    and (now - self._last_publish_time) < self.STATE_PUBLISH_MIN_INTERVAL_S
                ):
                    return

            msg = String()
            msg.data = json.dumps({
                'mode': mode_label,
                'color': sanitized,
                'pixel_count': self.pixel_count,
            })
            self.led_state_pub.publish(msg)
            self._last_published_state = state_key
            self._last_publish_time = now
        except Exception as exc:
            self.get_logger().warn(f'发布LED状态失败: {exc}')

    def usv_state_callback(self, msg: UsvStatus):
        """订阅本机状态，驱动 3D 时空光场与翻滚机动联动。"""
        try:
            pos = msg.pose.position
            vel = msg.twist.linear
            quat = msg.pose.orientation
            roll = _extract_roll_from_quat(quat.x, quat.y, quat.z, quat.w)

            self.motion_state.x = float(pos.x)
            self.motion_state.y = float(pos.y)
            self.motion_state.z = float(pos.z)
            self.motion_state.speed = math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)
            self.motion_state.roll = roll
            self.motion_state.yaw = float(msg.yaw)

            if self.enable_maneuver_fx and abs(roll) >= self.ROLL_TRIGGER_RAD:
                now = time.time()
                if (now - self._last_roll_fx_time) >= self.ROLL_TRIGGER_COOLDOWN_S:
                    self._last_roll_fx_time = now
                    self.engine.trigger_maneuver_fx('roll', now, duration_s=3.5)
                    self.set_timer_period(self.timer_period_high)
                    self.get_logger().info('触发翻滚机动联动灯效 (comet burst)')
        except Exception as exc:
            self.get_logger().debug(f'更新运动状态用于LED光场失败: {exc}')

    def gs_led_callback(self, msg: String):
        """处理地面站下发的 LED 指令（JSON / 旧管道 / 编排简写）。"""
        try:
            if not isinstance(msg, String) or not msg.data:
                return

            now = time.time()
            raw = msg.data.strip()

            # 显式退出传染层（例如地面站通知离开传染范围）
            if raw.lower() == 'clear_infect':
                self.engine.clear_source_tag('infection')
                return

            spec = parse_led_command(
                raw,
                now=now,
                default_transition_s=self.transition_duration,
                default_hold_s=self.hold_duration,
                default_color_list=self.color_list or None,
            )
            if spec is None:
                self.get_logger().info(f'忽略无关LED指令: {raw}')
                return

            # 即使处于低电压，也写入对应下层优先级，退出低电压后可无缝恢复
            self.engine.set_effect(spec, now)
            self._last_sent_frame = None
            target_period = (
                self.timer_period_high
                if self.engine.is_high_frequency_needed(now)
                else self.timer_period_low
            )
            self.set_timer_period(target_period)
        except Exception as e:
            self.get_logger().error(f'处理LED命令时发生错误: {e}')

    def low_voltage_mode_callback(self, msg: Bool):
        """低电压模式专用回调 — 最高安全优先级，退出后自动恢复原演出光效。"""
        try:
            if not isinstance(msg, Bool):
                return
            now = time.time()
            if msg.data and not self.is_low_battery_level:
                self.is_low_battery_level = True
                self.engine.set_low_battery(True, now)
                self.set_timer_period(self.timer_period_high)
                self.get_logger().error('[!][!][!] 低电压模式触发 - 安全呼吸灯接管')
            elif not msg.data and self.is_low_battery_level:
                self.is_low_battery_level = False
                self.engine.set_low_battery(False, now)
                self._last_sent_frame = None
                self.get_logger().info('[OK] 退出低电压模式 - 自动恢复下层LED光效')
        except Exception as e:
            self.get_logger().error(f'处理低电压模式回调时发生错误: {e}')

    def set_timer_period(self, period: float):
        """动态调整定时器周期。"""
        try:
            if abs(period - self.current_timer_period) > 1e-3:
                self.timer.cancel()
                self.timer = self.create_timer(period, self.timer_callback)
                self.current_timer_period = period
        except Exception as e:
            self.get_logger().error(f'调整定时器周期时发生错误: {e}')

    def timer_callback(self):
        """主渲染循环：渲染当前像素帧 -> 写入串口 -> 限频回传地面站。"""
        try:
            now = time.time()
            pixels, summary_rgb, mode_label = self.engine.render(now, self.motion_state)

            need_high = self.engine.is_high_frequency_needed(now)
            self.set_timer_period(self.timer_period_high if need_high else self.timer_period_low)

            flat_rgb = []
            for r, g, b in pixels:
                flat_rgb.extend([r, g, b])

            frame_key = tuple(flat_rgb)
            if frame_key != self._last_sent_frame:
                command = self.build_command(flat_rgb, self.extend_times)
                if command and self.serial_manager.is_open:
                    self.serial_manager.write(command)
                self._last_sent_frame = frame_key
                self._publish_led_state(summary_rgb, mode_label)
        except Exception as e:
            self.get_logger().error(f'定时器回调处理时发生错误: {e}')

    def destroy_node(self):
        self.serial_manager.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UsvLedNode()
        rclpy.spin(node)
    except Exception as e:
        if node is not None:
            node.get_logger().error(f'节点运行时发生错误: {e}')
        else:
            import logging
            logging.getLogger('usv_led').error(f'节点运行时发生错误: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()