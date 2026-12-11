"""
无人载具集群时空声场节点 (Swarm Sound Node)

支持：
1. 四层优先级状态机 (SAFETY > MANEUVER > CUE > AMBIENT)，
   低电压告警无条件接管，退出低电压后精准恢复原有播放/静音状态。
2. 基于 Chrony 全局时钟与 3D 坐标的集群同步声场：
   - ambient_random: 自然随机循环（真实遵循 min/max_play_interval 与 min/max_play_count）
   - play_once: 单次指定音色播放
   - chorus: 集群五声音阶和弦齐鸣（按载具序号分工声部）
   - domino_wave: 多米诺声浪接力
   - spatial_wave: 3D 空间距离延迟声浪
3. 运动与特技声效联动：订阅 usv_state，检测到翻滚机动自动触发海豚鸣叫音效。
4. 软件音量平滑缩放、内置 PCM 合成音色回退、以及向地面站回传 sound_state 状态。
"""

import json
import math
import os
import random
import re
import threading
import time
import wave

import ament_index_python.packages
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import Bool, String

try:
    import pyaudio
except ImportError:
    pyaudio = None

from common_interfaces.msg import UsvStatus
from common_utils import ParamLoader
from usv_sound.sound_effect_engine import (
    SoundEffectEngine,
    VehicleAudioState,
    compute_sync_trigger_delay,
    parse_sound_command,
    scale_pcm16,
    synthesize_pcm16,
)


def _extract_roll_from_quat(x: float, y: float, z: float, w: float) -> float:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    return math.atan2(sinr_cosp, cosr_cosp)


def _infer_agent_index(namespace: str) -> int:
    match = re.search(r'(\d+)$', (namespace or '').strip('/'))
    return int(match.group(1)) if match else 0


class UsvSoundNode(Node):
    """无人载具集群时空声场播放节点。"""

    ROLL_TRIGGER_RAD = 0.70
    ROLL_TRIGGER_COOLDOWN_S = 4.5

    def __init__(self):
        super().__init__('usv_sound_node')

        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        # 使用 ParamLoader 统一加载参数
        loader = ParamLoader(self)
        self.sound_types = loader.load_param('sound_types', ['gaga101', 'gaga102', 'gaga103', 'gaga104'])
        self.moon_type = loader.load_param('moon_type', 'moon101')
        self.default_volume = float(loader.load_param('default_volume', 0.85))
        self.enable_maneuver_fx = bool(loader.load_param('enable_maneuver_fx', True))
        self.min_play_interval = float(loader.load_param('min_play_interval', 2))
        self.max_play_interval = float(loader.load_param('max_play_interval', 10))
        self.min_play_count = int(loader.load_param('min_play_count', 1))
        self.max_play_count = int(loader.load_param('max_play_count', 3))
        cfg_idx = int(loader.load_param('agent_index', -1))
        self.agent_index = cfg_idx if cfg_idx >= 0 else _infer_agent_index(self.get_namespace())

        # 核心声场状态机与空间状态
        self._lock = threading.Lock()
        self._wake_event = threading.Event()
        self._shutdown_event = threading.Event()
        self.engine = SoundEffectEngine(default_volume=self.default_volume)
        self.audio_state = VehicleAudioState(agent_index=self.agent_index)
        self.low_voltage = False
        self._last_roll_fx_time = 0.0
        self._last_published_state = None

        # 初始化音频后端（无扬声器设备时优雅降级，不崩溃）
        self.audio = None
        if pyaudio is not None:
            try:
                self.audio = pyaudio.PyAudio()
            except Exception as e:
                self.get_logger().error(f'初始化 PyAudio 失败（将以静默/模拟模式运行）: {e}')
                self.audio = None
        else:
            self.get_logger().warn('未安装 pyaudio，将以无音频输出模式运行')

        # 订阅与发布
        self.subscription = self.create_subscription(
            String,
            'gs_sound_command',
            self.gs_sound_callback,
            qos_reliable,
        )
        self.low_voltage_mode_sub = self.create_subscription(
            Bool,
            'low_voltage_mode',
            self.low_voltage_mode_callback,
            qos_reliable,
        )
        self.usv_state_sub = self.create_subscription(
            UsvStatus,
            'usv_state',
            self.usv_state_callback,
            qos_reliable,
        )
        self.sound_state_pub = self.create_publisher(
            String,
            'sound_state',
            qos_reliable,
        )

        # 启动常驻调度播放线程
        self._worker_thread = threading.Thread(target=self._playback_worker, daemon=True)
        self._worker_thread.start()

        self._publish_sound_state(force=True)
        self.get_logger().info(
            f'集群声场节点已启动: agent_index={self.agent_index}, '
            f'volume={self.default_volume:.2f}, maneuver_fx={self.enable_maneuver_fx}'
        )

    def _publish_sound_state(self, force: bool = False) -> None:
        """向地面站发布当前声场模式、是否活跃与音量。"""
        try:
            with self._lock:
                spec = self.engine.active_spec()
                active = self.engine.is_active()
                mode = spec.mode if spec is not None else 'stop'
                vol = round(self.engine.volume, 2)
                stype = spec.sound_type if spec is not None else ''
            state_key = (active, mode, vol, stype)
            if not force and state_key == self._last_published_state:
                return
            msg = String()
            msg.data = json.dumps({
                'active': active,
                'mode': mode,
                'volume': vol,
                'sound_type': stype,
            })
            self.sound_state_pub.publish(msg)
            self._last_published_state = state_key
        except Exception as exc:
            self.get_logger().warn(f'发布声音状态失败: {exc}')

    def usv_state_callback(self, msg: UsvStatus) -> None:
        """更新本机 3D 位置与姿态，用于 3D 空间声浪延迟和翻滚特技音效。"""
        try:
            pos = msg.pose.position
            vel = msg.twist.linear
            quat = msg.pose.orientation
            roll = _extract_roll_from_quat(quat.x, quat.y, quat.z, quat.w)

            self.audio_state.x = float(pos.x)
            self.audio_state.y = float(pos.y)
            self.audio_state.z = float(pos.z)
            self.audio_state.speed = math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)
            self.audio_state.roll = roll

            if self.enable_maneuver_fx and abs(roll) >= self.ROLL_TRIGGER_RAD:
                now = time.time()
                if (now - self._last_roll_fx_time) >= self.ROLL_TRIGGER_COOLDOWN_S:
                    self._last_roll_fx_time = now
                    with self._lock:
                        self.engine.trigger_maneuver_sound('roll', now)
                    self._wake_event.set()
                    self._publish_sound_state()
                    self.get_logger().info('触发翻滚机动联动音效 (synth_dolphin)')
        except Exception as exc:
            self.get_logger().debug(f'更新运动状态用于声音联动失败: {exc}')

    def low_voltage_mode_callback(self, msg: Bool) -> None:
        """低电压模式专用回调 — 最高安全优先级，退出后精准恢复原状态。"""
        try:
            if not isinstance(msg, Bool):
                self.get_logger().warn('收到无效的低电压模式消息类型')
                return

            now = time.time()
            if msg.data and not self.low_voltage:
                self.low_voltage = True
                with self._lock:
                    self.engine.set_low_battery(True, now, moon_type=self.moon_type)
                self._wake_event.set()
                self._publish_sound_state(force=True)
                self.get_logger().error('[!][!][!] 低电压模式触发 - 安全警告声音接管')
            elif not msg.data and self.low_voltage:
                self.low_voltage = False
                with self._lock:
                    self.engine.set_low_battery(False, now)
                self._wake_event.set()
                self._publish_sound_state(force=True)
                self.get_logger().info('[OK] 退出低电压模式 - 已恢复原声场状态')
        except Exception as e:
            self.get_logger().error(f'处理低电压模式回调时发生错误: {e}')

    def gs_sound_callback(self, msg: String) -> None:
        """处理地面站下发的声音控制命令（经典命令 / 管道指令 / JSON 集群声场）。"""
        try:
            if not isinstance(msg, String) or not msg.data:
                return

            now = time.time()
            spec = parse_sound_command(
                msg.data,
                now=now,
                default_min_interval=self.min_play_interval,
                default_max_interval=self.max_play_interval,
                default_min_count=self.min_play_count,
                default_max_count=self.max_play_count,
            )
            if spec is None:
                self.get_logger().warn(f'未知的声音控制命令: {msg.data}')
                return

            with self._lock:
                self.engine.apply_spec(spec)
            self._wake_event.set()
            self._publish_sound_state(force=True)
            self.get_logger().info(f'应用声音指令: mode={spec.mode}, sound={spec.sound_type or "auto"}, vol={self.engine.volume:.2f}')
        except Exception as e:
            self.get_logger().error(f'处理声音命令时发生错误: {e}')

    def _wait_interruptible(self, seconds: float, expected_version: int) -> bool:
        """可被新指令/低电压/关闭事件立即打断的等待；返回 True 表示被中断。"""
        deadline = time.time() + max(0.0, float(seconds))
        while not self._shutdown_event.is_set():
            with self._lock:
                if self.engine.version != expected_version:
                    return True
            remaining = deadline - time.time()
            if remaining <= 0.0:
                return False
            self._wake_event.wait(timeout=min(0.15, remaining))
            self._wake_event.clear()
        return True

    def _playback_worker(self) -> None:
        """常驻声场调度播放线程。"""
        while not self._shutdown_event.is_set():
            with self._lock:
                spec = self.engine.active_spec()
                ver = self.engine.version
                vol = self.engine.volume

            if spec is None or spec.mode == 'stop':
                self._wake_event.wait(timeout=0.5)
                self._wake_event.clear()
                continue

            mode = spec.mode
            if mode == 'play_once':
                repeats = max(1, int(spec.repeat_count or 1))
                stype = spec.sound_type or (random.choice(self.sound_types) if self.sound_types else 'synth_ping')
                for _ in range(repeats):
                    if self._is_interrupted(ver):
                        break
                    self.sound_play(stype, volume=vol, expected_version=ver)
                if not self._is_interrupted(ver):
                    with self._lock:
                        self.engine.complete_layer(spec.priority)
                    self._publish_sound_state(force=True)

            elif mode in ('chorus', 'domino_wave', 'spatial_wave'):
                wait_s = compute_sync_trigger_delay(spec, time.time(), self.audio_state)
                if wait_s > 0.0 and self._wait_interruptible(wait_s, ver):
                    continue
                if self._is_interrupted(ver):
                    continue
                stype = spec.sound_type or ('synth_ping' if mode == 'domino_wave' else 'synth_chord')
                self.sound_play(stype, volume=vol, expected_version=ver)
                if spec.repeat_count > 0:
                    spec.repeat_count -= 1
                    if spec.repeat_count <= 0:
                        with self._lock:
                            self.engine.complete_layer(spec.priority)
                        self._publish_sound_state(force=True)

            else:
                # ambient_random（兼容旧版随机循环，且真正遵循配置参数）
                min_i = max(0.2, min(spec.min_interval_s, spec.max_interval_s))
                max_i = max(min_i, max(spec.min_interval_s, spec.max_interval_s))
                min_c = max(1, min(spec.min_count, spec.max_count))
                max_c = max(min_c, max(spec.min_count, spec.max_count))

                sec = random.uniform(min_i, max_i)
                num = random.randint(min_c, max_c)
                stype = spec.sound_type or (random.choice(self.sound_types) if self.sound_types else 'synth_chord')

                for _ in range(num):
                    if self._is_interrupted(ver):
                        break
                    with self._lock:
                        cur_vol = self.engine.volume
                    self.sound_play(stype, volume=cur_vol, expected_version=ver)
                    if self._wait_interruptible(sec, ver):
                        break

    def _is_interrupted(self, expected_version: int) -> bool:
        if self._shutdown_event.is_set():
            return True
        with self._lock:
            return self.engine.version != expected_version

    def _play_pcm_bytes(self, pcm_bytes: bytes, sample_rate: int = 22050, channels: int = 1,
                        sampwidth: int = 2, expected_version: int = -1, chunk_size: int = 1024) -> None:
        if not self.audio or not pcm_bytes:
            return
        try:
            default_index = self.audio.get_default_output_device_info()['index']
            stream = self.audio.open(
                format=self.audio.get_format_from_width(sampwidth),
                channels=channels,
                rate=sample_rate,
                output=True,
                output_device_index=default_index,
                frames_per_buffer=chunk_size,
            )
            bytes_per_chunk = chunk_size * channels * sampwidth
            offset = 0
            total = len(pcm_bytes)
            while offset < total:
                if expected_version >= 0 and self._is_interrupted(expected_version):
                    break
                stream.write(pcm_bytes[offset:offset + bytes_per_chunk])
                offset += bytes_per_chunk
            stream.stop_stream()
            stream.close()
        except Exception as e:
            self.get_logger().error(f'输出合成音频流失败: {e}')

    def sound_play(self, sound_type: str, chunk_size: int = 1024,
                   volume: float = 0.85, expected_version: int = -1) -> None:
        """播放指定 WAV 文件（带音量缩放）或内置合成音色。"""
        try:
            if not self.audio:
                return

            # 1. 内置合成音色（支持五声音阶多机和弦分工）
            if str(sound_type).lower().startswith('synth_'):
                pcm = synthesize_pcm16(sound_type, agent_index=self.agent_index, volume=volume)
                self._play_pcm_bytes(pcm, expected_version=expected_version, chunk_size=chunk_size)
                return

            # 2. 查找包内 WAV 文件，缺失时优雅回退到内置合成音色
            package_path = ament_index_python.packages.get_package_share_directory('usv_sound')
            filename = os.path.join(package_path, 'resource', f'{sound_type}.wav')
            if not os.path.exists(filename):
                self.get_logger().warn(f'声音文件不存在: {filename}，自动回退合成音色')
                fallback = 'synth_alarm' if self.low_voltage else 'synth_chord'
                pcm = synthesize_pcm16(fallback, agent_index=self.agent_index, volume=volume)
                self._play_pcm_bytes(pcm, expected_version=expected_version, chunk_size=chunk_size)
                return

            default_index = self.audio.get_default_output_device_info()['index']
            with wave.open(filename, 'rb') as wf:
                sampwidth = wf.getsampwidth()
                stream = self.audio.open(
                    format=self.audio.get_format_from_width(sampwidth),
                    channels=wf.getnchannels(),
                    rate=wf.getframerate(),
                    output=True,
                    output_device_index=default_index,
                    frames_per_buffer=chunk_size,
                )
                data = wf.readframes(chunk_size)
                while data:
                    if expected_version >= 0 and self._is_interrupted(expected_version):
                        break
                    if sampwidth == 2 and volume < 0.999:
                        data = scale_pcm16(data, volume)
                    stream.write(data)
                    data = wf.readframes(chunk_size)
                stream.stop_stream()
                stream.close()
        except Exception as e:
            self.get_logger().error(f'播放音频时出错: {e}')

    def destroy_node(self):
        try:
            self._shutdown_event.set()
            self._wake_event.set()
            if hasattr(self, '_worker_thread') and self._worker_thread.is_alive():
                self._worker_thread.join(timeout=1.5)
            if hasattr(self, 'audio') and self.audio:
                self.audio.terminate()
                self.audio = None
            super().destroy_node()
        except Exception as e:
            self.get_logger().error(f'销毁节点时发生错误: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = UsvSoundNode()
        rclpy.spin(node)
    except Exception as e:
        if node is not None:
            node.get_logger().error(f'节点运行时发生错误: {e}')
        else:
            rclpy.logging.get_logger('usv_sound_node').error(f'节点运行时发生错误: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()