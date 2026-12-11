"""
USV 命令处理模块。

负责封装并发送各类控制指令，包括飞行模式切换、武装控制、外设（灯光、声音、颈部）控制等。
支持集群与离群的批量指令下发。
"""

import json
import logging
import time
from typing import List, Dict, Any, Callable, Optional, Tuple
from PyQt5.QtCore import QTimer, QObject
from PyQt5.QtWidgets import QColorDialog

# 模块级日志记录器
_logger = logging.getLogger("gs_gui.commands")


class USVCommandHandler(QObject):
    """
    USV 命令处理器。
    
    将 UI 交互转换为 ROS 信号，支持彩虹灯光循环等定时任务。
    """
    
    def __init__(self, ros_signal: Any, info_callback: Callable[[str], None]) -> None:
        """
        初始化命令处理器。
        
        Args:
            ros_signal: ROS 信号桥接对象。
            info_callback: 信息日志输出回调。
        """
        super().__init__()
        self.ros_signal = ros_signal
        self.append_info = info_callback
        
        # 彩虹灯光配置
        self._rainbow_colors: List[Tuple[int, int, int]] = [
            (255, 0, 0), (255, 127, 0), (255, 255, 0), 
            (0, 255, 0), (0, 255, 255), (0, 0, 255), (148, 0, 211)
        ]
        self._rainbow_index: int = 0
        self._rainbow_timer = QTimer()
        self._rainbow_timer.setInterval(5000)  # 5秒切换一次
        self._rainbow_timer.timeout.connect(self._send_next_rainbow_color)
        
        _logger.info("USVCommandHandler 初始化完成")

    def _extract_namespaces(self, usv_list: List[Dict[str, Any]]) -> List[str]:
        """从 USV 字典列表中提取命名空间。"""
        return [item['namespace'] for item in usv_list if isinstance(item, dict) and 'namespace' in item]

    def _send_batch_command(self, usv_list: List[Dict[str, Any]], signal: Any, cmd_name: str, is_departed: bool = False) -> None:
        """通用批量指令发送逻辑。"""
        try:
            namespaces = self._extract_namespaces(usv_list)
            if not namespaces:
                if is_departed:
                    self.append_info(
                        f"⚠️ 【离群列表】为空，无法发送 {cmd_name}。默认载具在【集群列表】中，请使用【cluster command / 3D顶部HUD】按钮，或先选中载具点击 quit cluster 移入离群列表。"
                    )
                else:
                    self.append_info(f"⚠️ 【集群列表】为空，无法发送 {cmd_name}")
                return
            
            signal.emit(namespaces)
            self.append_info(f"✅ {cmd_name} 指令已发送至: {', '.join(namespaces)}")
        except Exception as e:
            self.append_info(f"❌ 发送 {cmd_name} 失败: {e}")
            _logger.error(f"Batch command {cmd_name} error: {e}")

    # ============== 模式与武装控制 ==============
    def set_cluster_arming(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.arm_command, "集群解锁")

    def cluster_disarming(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.disarm_command, "集群加锁")

    def set_cluster_hold(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.hold_command, "集群 HOLD")

    def set_cluster_stabilized(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.stabilized_command, "集群 STABILIZED")

    def departed_arming(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.arm_command, "离群解锁", is_departed=True)

    def departed_disarming(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.disarm_command, "离群加锁", is_departed=True)

    def set_departed_stabilized(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.stabilized_command, "离群 STABILIZED", is_departed=True)

    def set_departed_hold(self, usv_list: List[Dict[str, Any]]) -> None:
        self._send_batch_command(usv_list, self.ros_signal.hold_command, "离群 HOLD", is_departed=True)

    # ============== 3D 载体起飞与降落控制 ==============
    def _send_flight_command(
        self,
        usv_list: List[Dict[str, Any]],
        signal: Any,
        cmd_name: str,
        altitude: float = -1.0,
        is_departed: bool = False,
    ) -> None:
        try:
            namespaces = self._extract_namespaces(usv_list)
            if not namespaces:
                if is_departed:
                    self.append_info(
                        f"⚠️ 【离群列表】为空，无法发送 {cmd_name}。默认载具在【集群列表】中，请使用【cluster command / 3D顶部HUD】按钮，或先选中载具移入离群列表。"
                    )
                else:
                    self.append_info(f"⚠️ 【集群列表】为空，无法发送 {cmd_name}")
                return
            payload = {
                'usv_ids': namespaces,
                'altitude': float(altitude),
            }
            signal.emit(payload)
        except Exception as e:
            self.append_info(f"❌ 发送 {cmd_name} 失败: {e}")
            _logger.error(f"Flight command {cmd_name} error: {e}")

    def cluster_takeoff(self, usv_list: List[Dict[str, Any]], altitude: float = -1.0) -> None:
        self._send_flight_command(usv_list, self.ros_signal.takeoff_command, "集群起飞 Takeoff", altitude, is_departed=False)

    def cluster_land(self, usv_list: List[Dict[str, Any]], altitude: float = -1.0) -> None:
        self._send_flight_command(usv_list, self.ros_signal.land_command, "集群降落 Land", altitude, is_departed=False)

    def departed_takeoff(self, usv_list: List[Dict[str, Any]], altitude: float = -1.0) -> None:
        self._send_flight_command(usv_list, self.ros_signal.takeoff_command, "离群起飞 Takeoff", altitude, is_departed=True)

    def departed_land(self, usv_list: List[Dict[str, Any]], altitude: float = -1.0) -> None:
        self._send_flight_command(usv_list, self.ros_signal.land_command, "离群降落 Land", altitude, is_departed=True)

    # ============== 外设控制（集群时空声场 + 颈部动作） ==============
    def _emit_sound_scene(self, payload: Dict[str, Any], label: str) -> None:
        """发送带全局同步时间戳的集群声场指令（Chrony 对齐，零带宽循环演算）。"""
        data = dict(payload)
        data['target'] = 'sound'
        data.setdefault('start_time', time.time())
        self.ros_signal.str_command.emit(json.dumps(data, ensure_ascii=False))
        self.append_info(f"🎵 发送集群声场: {label}")

    def sound_start(self) -> None:
        self.ros_signal.str_command.emit('sound_start')
        self.append_info("🔊 发送指令: 开启随机鸣叫")

    def sound_stop(self) -> None:
        self.ros_signal.str_command.emit('sound_stop')
        self.append_info("🔇 发送指令: 停止声音")

    def sound_chorus(self, period_s: float = 4.5, sound_type: str = 'synth_chord') -> None:
        """触发集群五声音阶和弦齐鸣（按载具序号自动分工声部）。"""
        self._emit_sound_scene(
            {'mode': 'chorus', 'sound_type': sound_type, 'period_s': float(period_s)},
            f"和弦齐鸣 ({sound_type})",
        )

    def sound_domino_wave(self, period_s: float = 5.0, step_s: float = 0.45, sound_type: str = 'synth_ping') -> None:
        """触发集群多米诺声浪接力（按载具序号依次发声）。"""
        self._emit_sound_scene(
            {
                'mode': 'domino_wave',
                'sound_type': sound_type,
                'period_s': float(period_s),
                'domino_step_s': float(step_s),
            },
            f"多米诺声浪 ({sound_type})",
        )

    def sound_spatial_wave(
        self,
        origin: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        wave_speed: float = 6.0,
        period_s: float = 6.0,
        sound_type: str = 'synth_chord',
    ) -> None:
        """触发 3D 空间距离延迟声浪（声音从中心向水面与高空立体扩散）。"""
        self._emit_sound_scene(
            {
                'mode': 'spatial_wave',
                'sound_type': sound_type,
                'origin': list(origin),
                'wave_speed': float(wave_speed),
                'period_s': float(period_s),
            },
            f"3D 空间声浪 ({sound_type})",
        )

    def sound_play_once(self, sound_type: str = 'synth_dolphin') -> None:
        """向集群发送单次指定音效（如海豚欢呼）。"""
        self._emit_sound_scene(
            {'mode': 'play_once', 'sound_type': sound_type, 'repeat_count': 1},
            f"单次播报 ({sound_type})",
        )

    def sound_set_volume(self, volume: float) -> None:
        """实时调整集群音量 (0.0 ~ 1.0)。"""
        vol = max(0.0, min(1.0, float(volume)))
        self._emit_sound_scene({'volume': round(vol, 2)}, f"音量 {int(round(vol * 100))}%")

    def neck_swinging(self) -> None:
        self.ros_signal.str_command.emit('neck_swinging')
        self.append_info("🦒 发送指令: 颈部摆动")

    def neck_stop(self) -> None:
        self.ros_signal.str_command.emit('neck_stop')
        self.append_info("🦒 发送指令: 颈部停止")

    # ============== LED 控制与集群时空光场 ==============
    def _emit_led_scene(self, payload: Dict[str, Any], label: str) -> None:
        """发送带全局同步时间戳的集群 LED 光场指令（机载端零带宽同步演算）。"""
        self._stop_rainbow_cycle()
        data = dict(payload)
        data.setdefault('start_time', time.time())
        self.ros_signal.str_command.emit(json.dumps(data, ensure_ascii=False))
        self.append_info(f"✨ 发送集群光场: {label}")

    def led_color_switching(self) -> bool:
        """切换同步彩虹流光（基于全局时钟，不再由 GUI 定时器轮询刷屏）。"""
        if getattr(self, '_rainbow_active', False):
            self._rainbow_active = False
            self.led_off()
            self.append_info("🌈 LED 彩虹流光已停止")
            return False

        self._rainbow_active = True
        self._emit_led_scene(
            {'effect': 'gradient_flow', 'palette': 'rainbow', 'period_s': 8.0},
            "同步彩虹流光 (gradient_flow)",
        )
        return True

    def led_ripple_3d(
        self,
        origin: Tuple[float, float, float] = (0.0, 0.0, 0.0),
        palette: str = 'aurora',
        wave_speed: float = 4.0,
        wavelength: float = 14.0,
    ) -> None:
        """触发 3D 球面涟漪光场（向水面与高空立体扩散）。"""
        self._emit_led_scene(
            {
                'effect': 'ripple_3d',
                'palette': palette,
                'origin': list(origin),
                'wave_speed': float(wave_speed),
                'wavelength': float(wavelength),
            },
            f"3D 立体涟漪 ({palette})",
        )

    def led_spatial_wave(
        self,
        direction: Tuple[float, float, float] = (1.0, 0.0, 0.0),
        palette: str = 'cyber',
        wave_speed: float = 5.0,
        wavelength: float = 16.0,
    ) -> None:
        """触发海空空间扫光。"""
        self._emit_led_scene(
            {
                'effect': 'spatial_wave',
                'palette': palette,
                'direction': list(direction),
                'wave_speed': float(wave_speed),
                'wavelength': float(wavelength),
            },
            f"海空空间扫光 ({palette})",
        )

    def led_aurora_altitude(self, palette: str = 'aurora', period_s: float = 6.0) -> None:
        """触发海空高度分层极光（水面深蓝 → 低空青绿 → 中空紫青 → 飞艇暖金）。"""
        self._emit_led_scene(
            {'effect': 'aurora_altitude', 'palette': palette, 'period_s': float(period_s)},
            f"海空分层极光 ({palette})",
        )

    def led_domino_wave(self, palette: str = 'sunset', period_s: float = 4.0, step_s: float = 0.4) -> None:
        """触发集群多米诺接力光波。"""
        self._emit_led_scene(
            {
                'effect': 'domino',
                'palette': palette,
                'period_s': float(period_s),
                'domino_step_s': float(step_s),
            },
            f"多米诺接力波 ({palette})",
        )

    def led_motion_coupled(self, palette: str = 'ocean') -> None:
        """触发速度耦合光效（加速增亮与色温偏移）。"""
        self._emit_led_scene(
            {'effect': 'motion_coupled', 'palette': palette},
            f"速度耦合光效 ({palette})",
        )

    def led_comet_flow(
        self,
        color: Tuple[int, int, int] = (0, 220, 255),
        secondary_color: Tuple[int, int, int] = (20, 30, 120),
        period_s: float = 2.0,
    ) -> None:
        """触发单机彗星流光（多像素载具逐段流动，单像素载具自动降级为脉冲呼吸）。"""
        self._emit_led_scene(
            {
                'effect': 'comet',
                'color': list(color),
                'secondary_color': list(secondary_color),
                'period_s': float(period_s),
            },
            "彗星流光 (comet)",
        )

    def led_random_color(self) -> None:
        """触发随机颜色。"""
        self._stop_rainbow_cycle()
        self.ros_signal.str_command.emit('random_color_change')
        self.append_info("🎨 发送指令: 随机颜色")

    def led_select_color(self, parent: Optional[Any] = None) -> None:
        """打开颜色选择对话框。"""
        self._stop_rainbow_cycle()
        color = QColorDialog.getColor(parent=parent)
        if color.isValid():
            r, g, b = color.red(), color.green(), color.blue()
            cmd = f"color_select|{r},{g},{b}"
            self.ros_signal.str_command.emit(cmd)
            self.append_info(f"🎨 发送指令: 设置颜色 RGB({r},{g},{b})")

    def led_off(self) -> None:
        """关闭所有 LED。"""
        self._stop_rainbow_cycle()
        self.ros_signal.str_command.emit('led_off')
        self.append_info("💡 发送指令: 关闭灯光")

    def _send_next_rainbow_color(self) -> None:
        """发送下一个彩虹颜色（保留向后兼容）。"""
        color = self._rainbow_colors[self._rainbow_index]
        cmd = f"color_select|{color[0]},{color[1]},{color[2]}"
        self.ros_signal.str_command.emit(cmd)
        self._rainbow_index = (self._rainbow_index + 1) % len(self._rainbow_colors)

    def _stop_rainbow_cycle(self) -> None:
        """内部停止彩虹循环。"""
        self._rainbow_active = False
        if self._rainbow_timer.isActive():
            self._rainbow_timer.stop()
