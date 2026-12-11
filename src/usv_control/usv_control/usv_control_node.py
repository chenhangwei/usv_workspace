"""
无人球控制节点 - PX4 uXRCE-DDS 版本

该节点负责处理无人球的目标点控制逻辑。
使用 TrajectorySetpoint 消息发送目标点，替代 MAVROS 的 PositionTarget。

话题映射：
- MAVROS /mavros/setpoint_raw/local -> /fmu/in/trajectory_setpoint
- MAVROS /mavros/local_position/pose -> /fmu/out/vehicle_local_position
"""

import math
from typing import Optional
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3Stamped
from std_msgs.msg import Bool, Float32, String
import json
import time

# PX4 消息类型
from px4_msgs.msg import (
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleGlobalPosition,
    VehicleStatus,
    OffboardControlMode,
)
try:
    from px4_msgs.msg import TrajectorySetpoint6dof
except ImportError:
    TrajectorySetpoint6dof = None

# 自定义接口（地面站导航目标 / 姿态动作指令 / 飞艇囊压）
from common_interfaces.msg import NavigationGoal, NavigationFeedback, NavigationResult, NavigationAck, AttitudeCommand
try:
    from common_interfaces.msg import AirshipEnvelopeStatus
except ImportError:
    AirshipEnvelopeStatus = None

# 导入 common_utils 工具
from common_utils import GeoUtils, ParamLoader, ParamValidator
from .airship_pressure_controller import (
    EnvelopePressureConfig,
    EnvelopePressureDecision,
    EnvelopePressureGovernor,
    PRESSURE_STATE_NORMAL,
)
from .airship_terrain_guard import AirshipTerrainGuard, TerrainGuardConfig, TerrainGuardDecision
from .rl_policy.hetero_3d import enforce_airframe_turn_kinematics, get_vehicle_spec


class UsvControlPx4Node(Node):
    """
    无人球控制节点类 - PX4 uXRCE-DDS 版本
    
    该节点实现目标点控制逻辑，处理常规目标点和避障目标点，
    根据避障标志决定使用哪个目标点，并将选定的目标点发布给 PX4 飞控。
    """

    def __init__(self):
        """初始化无人球控制节点"""
        super().__init__('usv_control_node')
        
        # =====================================================================
        # 参数加载
        # =====================================================================
        param_loader = ParamLoader(self)
        
        self.publish_rate = param_loader.load_param(
            'publish_rate',
            20.0,
            ParamValidator.frequency,
            '目标点发布频率(Hz)'
        )
        self.frame_id = param_loader.load_param(
            'frame_id',
            'map',
            ParamValidator.non_empty_string,
            '坐标系ID'
        )
        
        # 声明额外参数
        self.declare_parameter('target_reach_threshold', 0.8)
        # 平台到达判定阈值：水平(XY)与高度(Z)分别判断；默认 <=0 表示按机架自动选择自适应阈值
        self.declare_parameter('reach_xy_threshold', -1.0)
        self.declare_parameter('reach_z_threshold', -1.0)
        self.declare_parameter('max_velocity', 5.0)
        self.declare_parameter('coordinate_system', 'NED')  # NED 或 ENU
        # 仿真多机世界坐标原点偏移（ENU，米）；实机默认为 0.0
        self.declare_parameter('spawn_offset_x', 0.0)
        self.declare_parameter('spawn_offset_y', 0.0)
        self.declare_parameter('spawn_offset_z', 0.0)

        # 平台执行模式：
        # - '3d'：允许姿态(roll/pitch/yaw)目标（是否真正下发给 PX4 由 use_setpoint_6dof 控制）
        # - '2d'：忽略 roll/pitch，只保留位置 + yaw
        self.declare_parameter('platform_mode', '3d')
        # 载具类型：bionic_airship / bionic_dolphin / flying_sphere / usv / usv_diff
        self.declare_parameter('vehicle_type', 'flying_sphere')
        # 导航控制模式：'position'（默认位置轨迹）或 'rl'（由 RL 策略输出 (v, omega) 速度控制）
        self.declare_parameter('nav_mode', 'position')
        self.declare_parameter('rl_cmd_timeout', 0.8)
        self.declare_parameter('rl_z_kp', 0.85)
        self.declare_parameter('rl_z_max_vel', 1.5)
        # 3D 载体（飞行球/海豚/飞艇）起飞预高度与降落保护锁桨高度（ENU，米；<=0 表示按机型自动选择默认高度）
        self.declare_parameter('takeoff_altitude', -1.0)
        self.declare_parameter('landing_altitude', -1.0)
        self.declare_parameter('vertical_climb_speed', 0.8)
        self.declare_parameter('vertical_descent_speed', 0.6)
        # 是否发布 TrajectorySetpoint6dof（位置+quaternion）。默认关闭以保持现有行为。
        self.declare_parameter('use_setpoint_6dof', False)

        # 姿态动作期间的运动承载方式：
        # - 'overlay'：位置仍由 navigation setpoint 控制，姿态(roll/pitch)尝试叠加到 6DoF quaternion
        # - 'attitude_velocity'：姿态动作期间切到 velocity 控制（position=false, velocity=true），位移由速度承载
        #   注意：是否生效取决于 PX4 对 setpoint 的支持情况（见项目文档/实机验证）。
        self.declare_parameter('attitude_action_motion_mode', 'attitude_velocity')
        self.declare_parameter('attitude_action_min_velocity', 0.2)
        # 姿态动作期间速度方向：
        # - 'to_goal'：速度朝向导航目标点（更易收敛，但可能被认为“不沿机头/翻滚轴方向”）
        # - 'body_forward'：速度沿“机体前向/头部方向”(body X forward)，由当前 yaw/pitch 决定
        self.declare_parameter('attitude_action_velocity_direction', 'body_forward')
        
        self.target_reach_threshold = self.get_parameter('target_reach_threshold').value
        self.reach_xy_threshold = float(self.get_parameter('reach_xy_threshold').value)
        self.reach_z_threshold = float(self.get_parameter('reach_z_threshold').value)
        self.max_velocity = self.get_parameter('max_velocity').value
        self.coordinate_system = self.get_parameter('coordinate_system').value
        self.spawn_offset_x = float(self.get_parameter('spawn_offset_x').value)
        self.spawn_offset_y = float(self.get_parameter('spawn_offset_y').value)
        self.spawn_offset_z = float(self.get_parameter('spawn_offset_z').value)

        # 非法数值置为 -1.0 以触发按机架自适应默认阈值
        if not isinstance(self.reach_xy_threshold, (int, float)) or not math.isfinite(self.reach_xy_threshold):
            self.reach_xy_threshold = -1.0
        if not isinstance(self.reach_z_threshold, (int, float)) or not math.isfinite(self.reach_z_threshold):
            self.reach_z_threshold = -1.0

        self.platform_mode = str(self.get_parameter('platform_mode').value).strip().lower()
        if self.platform_mode not in ('2d', '3d'):
            self.get_logger().warn(
                f"platform_mode='{self.platform_mode}' 非法，回退为 '3d'"
            )
            self.platform_mode = '3d'

        self.vehicle_type = str(self.get_parameter('vehicle_type').value).strip().lower()
        if self.vehicle_type not in ('bionic_airship', 'bionic_dolphin', 'flying_sphere', 'vector_sphere', 'usv', 'usv_diff'):
            self.vehicle_type = 'flying_sphere'

        self.nav_mode = str(self.get_parameter('nav_mode').value).strip().lower()
        if self.nav_mode not in ('position', 'pid', 'rl'):
            self.nav_mode = 'position'
        self.rl_cmd_timeout = max(0.1, float(self.get_parameter('rl_cmd_timeout').value))
        self.rl_z_kp = max(0.05, float(self.get_parameter('rl_z_kp').value))
        self.rl_z_max_vel = max(0.1, float(self.get_parameter('rl_z_max_vel').value))

        # 按机架尺度与最小转弯半径补全默认到点阈值（<=0 或未显式配置时自动生效）
        self._default_xy_by_type = {
            'bionic_airship': 15.0,
            'bionic_dolphin': 2.8,
            'flying_sphere': 1.5,
            'vector_sphere': 1.5,
            'usv': 0.8,
            'usv_diff': 0.8,
        }
        self._default_z_by_type = {
            'bionic_airship': 8.0,
            'bionic_dolphin': 1.2,
            'flying_sphere': 0.8,
            'vector_sphere': 0.8,
            'usv': 1.0,
            'usv_diff': 1.0,
        }
        if self.reach_xy_threshold <= 0.0:
            self.reach_xy_threshold = self._default_xy_by_type[self.vehicle_type]
        if self.reach_z_threshold <= 0.0:
            self.reach_z_threshold = self._default_z_by_type[self.vehicle_type]
        # 保留原始机架基线（供地面站下发 <=0 恢复机架自适应阈值）
        self._airframe_default_xy_threshold = float(self._default_xy_by_type[self.vehicle_type])
        self._airframe_default_z_threshold = float(self._default_z_by_type[self.vehicle_type])
        self._manual_reach_xy_override = None
        self._airframe_spec = get_vehicle_spec(self.vehicle_type)

        # 按机型补全默认起飞预高度与降落保护高度（ENU, m）
        _default_takeoff_z_by_type = {
            'bionic_airship': 15.0,
            'bionic_dolphin': 6.0,
            'flying_sphere': 2.0,
            'vector_sphere': 2.0,
            'usv': 0.0,
            'usv_diff': 0.0,
        }
        _default_landing_z_by_type = {
            'bionic_airship': 0.5,
            'bionic_dolphin': 0.3,
            'flying_sphere': 0.25,
            'vector_sphere': 0.25,
            'usv': 0.0,
            'usv_diff': 0.0,
        }
        raw_takeoff_z = float(self.get_parameter('takeoff_altitude').value)
        raw_landing_z = float(self.get_parameter('landing_altitude').value)
        if math.isfinite(raw_takeoff_z) and raw_takeoff_z > 0.0:
            self.takeoff_altitude = raw_takeoff_z
        else:
            base_takeoff_z = _default_takeoff_z_by_type[self.vehicle_type]
            if self.vehicle_type == 'bionic_airship':
                # 28m 巨型飞艇多机同场起飞待命自动按编号错开 10m 空层 (15m / 25m / 35m / 45m / 55m)
                import re as _re
                ns_raw = str(self.get_namespace() or '').strip('/')
                m_idx = _re.search(r'(\d+)$', ns_raw)
                veh_idx = int(m_idx.group(1)) if m_idx else 1
                self.takeoff_altitude = base_takeoff_z + ((max(1, veh_idx) - 1) % 5) * 10.0
            else:
                self.takeoff_altitude = base_takeoff_z
        self.landing_altitude = (
            raw_landing_z if (math.isfinite(raw_landing_z) and raw_landing_z >= 0.0)
            else _default_landing_z_by_type[self.vehicle_type]
        )
        self.vertical_climb_speed = max(0.15, float(self.get_parameter('vertical_climb_speed').value))
        self.vertical_descent_speed = max(0.15, float(self.get_parameter('vertical_descent_speed').value))

        # 28m 户外飞艇极省电两段式起降（STOL 短距低速垂直离地 + 螺旋气动爬降）与抗风盘旋参数
        self.declare_parameter('airship_loiter_pattern', 'orbit')       # 'orbit' (O形) | 'figure8' (8字形)
        self.declare_parameter('airship_loiter_radius', 35.0)           # 盘旋半径 (m，匹配真实偏航角速度规整盘旋)
        self.declare_parameter('airship_loiter_speed', 5.0)             # 盘旋巡航空速 (~18 km/h 低油门节能待命)
        self.declare_parameter('airship_wind_energy_opt', True)         # 启用风场节能待命（大风迎风风标悬停 + 微风紧凑盘旋）
        self.declare_parameter('airship_wind_est_x', 0.0)               # 环境风速估计 ENU X (m/s)
        self.declare_parameter('airship_wind_est_y', 0.0)               # 环境风速估计 ENU Y (m/s)
        self.declare_parameter('airship_loiter_min_airspeed', 4.5)      # 顺风段维持 X 尾翼高效动压的最小空速 (m/s)
        self.declare_parameter('airship_weathervane_enter_wind', 3.8)   # 进入迎风风标节能悬停的风速阈值 (m/s)
        self.declare_parameter('airship_weathervane_exit_wind', 2.0)    # 退出迎风悬停恢复盘旋的风速迟滞阈值 (m/s)
        self.declare_parameter('airship_hold_z_deadband', 1.8)          # 飞艇悬停定高节能死区 (m，死区内零垂向推力/零俯仰休眠)
        self.declare_parameter('airship_use_rl_hold', True)             # 优先使用专职智能风场驻留 RL 模型（未加载/超时自动回退规则兜底）
        self.declare_parameter('airship_stol_transition_z', 6.0)        # 垂直离地/螺旋气动爬降切换净空高度 (m，留足离地垂直过渡)
        self.declare_parameter('airship_vertical_climb_speed', 0.45)    # 极省电垂直离地速度 (m/s)
        self.declare_parameter('airship_vertical_descent_speed', 0.35)  # 轻柔垂直落地速度 (m/s)

        raw_loiter_pat = str(self.get_parameter('airship_loiter_pattern').value or 'orbit').strip().lower()
        self.airship_loiter_pattern = raw_loiter_pat if raw_loiter_pat in ('orbit', 'figure8') else 'orbit'
        self._airship_loiter_radius = max(10.0, float(self.get_parameter('airship_loiter_radius').value))
        self._airship_loiter_speed = max(0.8, float(self.get_parameter('airship_loiter_speed').value))
        raw_wind_opt = self.get_parameter('airship_wind_energy_opt').value
        self.airship_wind_energy_opt = (
            raw_wind_opt.strip().lower() in ('1', 'true', 'yes', 'on')
            if isinstance(raw_wind_opt, str) else bool(raw_wind_opt)
        )
        self.airship_wind_est_x = float(self.get_parameter('airship_wind_est_x').value)
        self.airship_wind_est_y = float(self.get_parameter('airship_wind_est_y').value)
        self.airship_loiter_min_airspeed = max(2.5, float(self.get_parameter('airship_loiter_min_airspeed').value))
        self.airship_weathervane_enter_wind = max(2.0, float(self.get_parameter('airship_weathervane_enter_wind').value))
        self.airship_weathervane_exit_wind = max(
            0.5,
            min(self.airship_weathervane_enter_wind - 0.5, float(self.get_parameter('airship_weathervane_exit_wind').value)),
        )
        self.airship_hold_z_deadband = max(0.0, float(self.get_parameter('airship_hold_z_deadband').value))
        raw_rl_hold = self.get_parameter('airship_use_rl_hold').value
        self.airship_use_rl_hold = (
            raw_rl_hold.strip().lower() in ('1', 'true', 'yes', 'on')
            if isinstance(raw_rl_hold, str) else bool(raw_rl_hold)
        )
        self.airship_stol_transition_z = max(2.5, float(self.get_parameter('airship_stol_transition_z').value))
        self.airship_vertical_climb_speed = max(0.15, float(self.get_parameter('airship_vertical_climb_speed').value))
        self.airship_vertical_descent_speed = max(0.15, float(self.get_parameter('airship_vertical_descent_speed').value))

        # 飞艇专属能力开关（仅 bionic_airship 生效，其他机架强制关闭且零开销）
        self.declare_parameter('enable_envelope_pressure_control', True)
        self.declare_parameter('enable_terrain_avoidance', True)
        self.declare_parameter('terrain_clearance_m', 25.0)
        self.declare_parameter('terrain_map_dir', '')
        self._is_airship = (self.vehicle_type in ('bionic_airship', 'airship'))
        raw_ep_en = self.get_parameter('enable_envelope_pressure_control').value
        raw_ta_en = self.get_parameter('enable_terrain_avoidance').value
        _ep_flag = raw_ep_en.strip().lower() in ('1', 'true', 'yes', 'on') if isinstance(raw_ep_en, str) else bool(raw_ep_en)
        _ta_flag = raw_ta_en.strip().lower() in ('1', 'true', 'yes', 'on') if isinstance(raw_ta_en, str) else bool(raw_ta_en)
        self.enable_envelope_pressure_control = bool(self._is_airship and _ep_flag)
        self.enable_terrain_avoidance = bool(self._is_airship and _ta_flag)
        self._envelope_governor = EnvelopePressureGovernor(EnvelopePressureConfig()) if self.enable_envelope_pressure_control else None
        self._envelope_status_msg = None
        self._envelope_status_mono = 0.0
        self._envelope_ever_valid = False
        self._pos_z_ramp_enu = None
        self._airship_prev_vz_enu = 0.0        # 上周期实际输出的飞艇垂向速度 (ENU m/s)，用于调节升降速度变化率 dvz/dt
        self._current_goal_global = None       # (lat, lon, alt_amsl) | None
        self._goal_terrain_avoidance = True
        self._global_position = None
        self._last_terrain_decision = TerrainGuardDecision()
        self._last_terrain_eval_mono = 0.0
        if self.enable_terrain_avoidance:
            from common_utils.terrain_map import OfflineTerrainManager
            t_dir = str(self.get_parameter('terrain_map_dir').value or '').strip() or None
            t_clr = max(5.0, float(self.get_parameter('terrain_clearance_m').value))
            self._terrain_guard = AirshipTerrainGuard(
                terrain_manager=OfflineTerrainManager(map_dir=t_dir),
                config=TerrainGuardConfig(clearance_m=t_clr),
            )
        else:
            self._terrain_guard = None

        # 非完整单向推进载体（无倒车，需防止近点打转）
        self.is_forward_only_vehicle = self.vehicle_type in ('bionic_airship', 'bionic_dolphin')
        self.enable_yaw = True

        raw_6dof = self.get_parameter('use_setpoint_6dof').value
        if isinstance(raw_6dof, str):
            self.use_setpoint_6dof = raw_6dof.strip().lower() in ('1', 'true', 'yes', 'y', 'on')
        else:
            self.use_setpoint_6dof = bool(raw_6dof)

        raw_motion_mode = str(self.get_parameter('attitude_action_motion_mode').value).strip().lower()
        if raw_motion_mode not in ('overlay', 'attitude_velocity'):
            self.get_logger().warn(
                f"attitude_action_motion_mode='{raw_motion_mode}' 非法，回退为 'attitude_velocity'"
            )
            raw_motion_mode = 'attitude_velocity'
        self.attitude_action_motion_mode = raw_motion_mode

        raw_vel_dir = str(self.get_parameter('attitude_action_velocity_direction').value).strip().lower()
        if raw_vel_dir not in ('to_goal', 'body_forward'):
            self.get_logger().warn(
                f"attitude_action_velocity_direction='{raw_vel_dir}' 非法，回退为 'body_forward'"
            )
            raw_vel_dir = 'body_forward'
        self.attitude_action_velocity_direction = raw_vel_dir

        try:
            self.attitude_action_min_velocity = float(self.get_parameter('attitude_action_min_velocity').value)
        except Exception:
            self.attitude_action_min_velocity = 0.2
        if not math.isfinite(self.attitude_action_min_velocity) or self.attitude_action_min_velocity < 0.0:
            self.attitude_action_min_velocity = 0.2

        # =====================================================================
        # QoS 配置 - PX4 uXRCE-DDS 必须使用 BEST_EFFORT + VOLATILE
        # =====================================================================
        qos_px4 = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE
        )

        # =====================================================================
        # 发布器 - 发送目标点与模式指令到 PX4
        # =====================================================================
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            'fmu/in/trajectory_setpoint',
            qos_px4
        )
        
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode,
            'fmu/in/offboard_control_mode',
            qos_px4
        )

        self.command_pub = self.create_publisher(
            VehicleCommand,
            'fmu/in/vehicle_command',
            qos_px4
        )

        # 可选：6DoF setpoint（位置 + quaternion）
        self.setpoint6dof_pub = (
            self.create_publisher(
                TrajectorySetpoint6dof,
                'fmu/in/trajectory_setpoint6dof',
                qos_px4
            )
            if TrajectorySetpoint6dof is not None
            else None
        )

        # =====================================================================
        # 订阅器 - PX4 状态和位置
        # =====================================================================
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition,
            'fmu/out/vehicle_local_position',
            self.local_position_callback,
            qos_px4
        )

        # 仅飞艇机架订阅全球卫星定位（用于三维地形避障）及气囊气压状态（用于升降速率-囊压耦合）
        if self._is_airship:
            self.global_pos_sub = self.create_subscription(
                VehicleGlobalPosition,
                'fmu/out/vehicle_global_position',
                self._global_position_callback,
                qos_px4,
            )
        if self.enable_envelope_pressure_control and AirshipEnvelopeStatus is not None:
            self.envelope_status_sub = self.create_subscription(
                AirshipEnvelopeStatus,
                'airship/envelope_status',
                self._envelope_status_callback,
                qos_reliable,
            )
        
        # 注意：PX4 v1.15+ 发布的是 vehicle_status_v1 话题
        self.status_sub = self.create_subscription(
            VehicleStatus,
            'fmu/out/vehicle_status_v1',
            self.status_callback,
            qos_px4
        )

        # =====================================================================
        # 订阅器 - 地面站命令（保持原有接口兼容）
        # =====================================================================
        self.target_sub = self.create_subscription(
            PoseStamped,
            'set_usv_target_position',
            self.target_callback,
            qos_reliable
        )
        
        # 新版导航目标订阅（NavigationGoal 消息类型，兼容 navigation/goal 与 set_usv_nav_goal）
        self.nav_goal_sub = self.create_subscription(
            NavigationGoal,
            'navigation/goal',
            self.nav_goal_callback,
            qos_reliable
        )
        self.nav_goal_compat_sub = self.create_subscription(
            NavigationGoal,
            'set_usv_nav_goal',
            self.nav_goal_callback,
            qos_reliable
        )
        
        # 导航反馈和结果发布器
        self.nav_feedback_pub = self.create_publisher(
            NavigationFeedback,
            'navigation/feedback',
            qos_reliable
        )

        # 导航应答发布器：收到/接受层（用于 GS 停止 step_timeout 重发）
        self.nav_ack_pub = self.create_publisher(
            NavigationAck,
            'navigation/ack',
            qos_reliable
        )
        
        self.nav_result_pub = self.create_publisher(
            NavigationResult,
            'navigation/result',
            qos_reliable
        )

        # 单向姿态动作指令（不发布完成度反馈）
        self.attitude_cmd_sub = self.create_subscription(
            AttitudeCommand,
            'attitude/command',
            self.attitude_command_callback,
            qos_reliable
        )
        
        self.avoidance_sub = self.create_subscription(
            PoseStamped,
            'avoidance_position',
            self.avoidance_target_callback,
            qos_reliable
        )
        
        self.avoidance_flag_sub = self.create_subscription(
            Bool,
            'avoidance_flag',
            self.avoidance_flag_callback,
            qos_reliable
        )
        
        self.clear_target_sub = self.create_subscription(
            Bool,
            'clear_target',
            self.clear_target_callback,
            qos_reliable
        )
        
        # 清除目标订阅（新版导航接口 & 地面站停止/取消导航兼容接口）
        self.nav_clear_sub = self.create_subscription(
            Bool,
            'navigation/clear_target',
            self.clear_target_callback,
            qos_reliable
        )
        self.stop_nav_sub = self.create_subscription(
            Bool,
            'stop_navigation',
            self.clear_target_callback,
            qos_reliable
        )
        self.cancel_nav_sub = self.create_subscription(
            Bool,
            'cancel_navigation',
            self.clear_target_callback,
            qos_reliable
        )

        # 3D 起飞 / 降落控制命令与手动解锁监听（用于清除降落保护锁桨锁存）
        self.takeoff_cmd_sub = self.create_subscription(
            Float32,
            'takeoff_command',
            self.takeoff_command_callback,
            qos_reliable,
        )
        self.land_cmd_sub = self.create_subscription(
            Float32,
            'land_command',
            self.land_command_callback,
            qos_reliable,
        )
        self.arming_str_sub = self.create_subscription(
            String,
            'set_usv_arming',
            self._manual_arming_str_callback,
            qos_reliable,
        )
        self.arming_bool_sub = self.create_subscription(
            Bool,
            'set_arm',
            self._manual_arming_bool_callback,
            qos_reliable,
        )
        self.arrival_thr_sub = self.create_subscription(
            Float32,
            'set_nav_arrival_threshold',
            self._set_arrival_threshold_callback,
            qos_reliable,
        )
        self.flight_state_pub = self.create_publisher(
            String,
            'flight_state',
            qos_reliable,
        )

        # RL 策略输出订阅与闭环反馈发布
        qos_rl = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.rl_cmd_sub = self.create_subscription(
            TwistStamped,
            'rl_policy/cmd_vel',
            self.rl_cmd_callback,
            qos_rl,
        )
        self.rl_hold_cmd_sub = self.create_subscription(
            TwistStamped,
            'rl_policy/hold_cmd_vel',
            self.rl_hold_cmd_callback,
            qos_rl,
        )
        self.airship_loiter_anchor_pub = self.create_publisher(
            PoseStamped,
            'airship/loiter_anchor',
            qos_rl,
        )
        self.rl_wind_est_sub = self.create_subscription(
            Vector3Stamped,
            'rl_policy/wind_estimate',
            self.rl_wind_est_callback,
            qos_reliable,
        )
        self.raw_cmd_pub = self.create_publisher(TwistStamped, 'velocity_controller/raw_cmd', qos_rl)
        self.final_cmd_pub = self.create_publisher(TwistStamped, 'velocity_controller/final_cmd', qos_rl)

        # =====================================================================
        # 状态变量
        # =====================================================================
        self.current_position = None           # 当前位置 (VehicleLocalPosition)
        self.target_position = None            # 常规目标点 (PoseStamped)
        self.avoidance_position = None         # 避障目标点 (PoseStamped)
        self.avoidance_active = False          # 避障模式是否激活
        self.vehicle_status = None             # 飞控状态
        self.target_active = False             # 目标点是否激活
        self.local_position_valid = False      # 本地位置是否有效
        self.offboard_mode_active = False      # OFFBOARD 模式是否激活
        
        # 导航目标跟踪
        self.current_goal_id = None            # 当前导航目标 ID
        self.goal_start_time = None            # 目标开始时间
        self.goal_timeout = 300.0              # 默认超时时间
        self._goal_reach_xy_threshold = None   # 当前 goal 覆盖阈值（可选）
        self._goal_reach_z_threshold = None
        self._rl_cmd_msg = None                # 最新 RL 速度动作 (TwistStamped)
        self._rl_cmd_mono_time = 0.0
        self._rl_hold_cmd_msg = None           # 最新飞艇智能驻留 RL 动作 (TwistStamped)
        self._rl_hold_cmd_mono_time = 0.0
        self._integrated_yaw_ned = None        # 3D 载体 RL 角速度积分航向
        self._idle_hold_ned = None             # 空闲悬停锚点 [x, y, z, yaw_ned]
        self._airship_loiter_center = None     # 飞艇盘旋中心 [x_ned, y_ned, z_ned]
        self._airship_loiter_heading = 0.0     # 8字形盘旋主轴方向 (NED rad)
        self._airship_fig8_lobe = 1            # 8字形当前叶 (+1 / -1)
        self._airship_fig8_in_center = False   # 8字形中心穿越去抖标志
        self._airship_weathervane_active = False       # 大风迎风风标节能悬停模式标志
        self._airship_weathervane_enter_since = None   # 满足强风进入条件的起始单调时间
        self._airship_weathervane_exit_since = None    # 满足微风退出条件的起始单调时间
        self._airship_weathervane_calm_since = None    # 迎风悬停中持续无风后推的起始时间
        self._airship_takeoff_aero_phase = False   # 飞艇两段式起飞是否已进入水平螺旋气动爬升段
        self._airship_land_vertical_phase = False  # 飞艇两段式降落是否已进入最终垂直落地段

        # 3D 垂直起飞/降落与降落锁桨保护状态
        self._flight_action = None             # None | 'takeoff' | 'land'
        self._flight_lock_ned_xy_yaw = None    # [ned_x, ned_y, yaw_ned]
        self._flight_target_enu_z = None       # 当前起飞或降落的目标 ENU Z 高度
        self._protection_locked = False        # 降落到位后自动锁桨保护，需手动 Arming 解锁才清除
        self._takeoff_ready = (self.platform_mode == '2d')
        self._barrel_rolling_active = False    # 仿生海豚当前是否正在执行 360° 横滚一周机动
        self._barrel_roll_dir = 0              # +1 正向横滚 / -1 反向横滚 / 0 未横滚
        self._last_flight_state_pub_mono = 0.0

        # 姿态动作指令状态（roll/pitch，可选 yaw）
        self._att_cmd_active = False
        self._att_cmd_roll = 0.0
        self._att_cmd_pitch = 0.0
        self._att_cmd_yaw = float('nan')
        self._att_cmd_end_time = None  # rclpy.time.Time | None
        self._last_offboard_switch_mono = 0.0

        # =====================================================================
        # 定时器（核心控制环 20Hz + 导航反馈 1Hz + 起降状态同步 5Hz）
        # =====================================================================
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_setpoint)
        self.feedback_timer = self.create_timer(1.0, self.publish_nav_feedback)
        self.flight_state_timer = self.create_timer(0.2, self._publish_flight_state)

        # =====================================================================
        # 日志记录
        # =====================================================================
        self.get_logger().info('=' * 60)
        self.get_logger().info('PX4 uXRCE-DDS 控制节点已启动')
        self.get_logger().info(f'发布频率: {self.publish_rate} Hz')
        self.get_logger().info(f'坐标系: {self.coordinate_system}')
        self.get_logger().info(f'平台模式: {self.platform_mode} (2d忽略roll/pitch)')
        self.get_logger().info(f'6DoF setpoint: {"启用" if self.use_setpoint_6dof else "禁用"} (fmu/in/trajectory_setpoint6dof)')
        self.get_logger().info(f'目标到达阈值: {self.target_reach_threshold} m')
        self.get_logger().info(f'3D到达判定阈值: XY<{self.reach_xy_threshold:.2f}m, |Z|<{self.reach_z_threshold:.2f}m')
        if self.platform_mode == '3d':
            self.get_logger().info(
                f'3D 起降参数: 起飞预高度={self.takeoff_altitude:.2f}m, 降落保护高度={self.landing_altitude:.2f}m'
            )
        self.get_logger().info('📤 发布话题: fmu/in/trajectory_setpoint')
        if self.use_setpoint_6dof:
            self.get_logger().info('📤 发布话题: fmu/in/trajectory_setpoint6dof')
        self.get_logger().info('📥 订阅话题: fmu/out/vehicle_local_position')
        self.get_logger().info('📥 订阅话题: navigation/goal (NavigationGoal)')
        self.get_logger().info('=' * 60)

        # 只打印一次的提醒
        self._warned_enu_rpy = False

    def attitude_command_callback(self, msg: AttitudeCommand):
        """姿态动作指令回调（单向，不回传完成度）。

        约定：roll/pitch/yaw 均为弧度。yaw 可为 NaN 表示“保持当前航向”。
        duration:
          - >0  : 保持 duration 秒后自动失效
          - <=0 : 持续生效直到下一条覆盖
        """
        try:
            self._att_cmd_roll = float(msg.roll)
            self._att_cmd_pitch = float(msg.pitch)
            self._att_cmd_yaw = float(msg.yaw)
            duration = float(msg.duration)
        except Exception as e:
            self.get_logger().warn(f'解析 attitude/command 失败: {e}')
            return

        self._att_cmd_active = True
        if duration > 0.0 and math.isfinite(duration):
            self._att_cmd_end_time = self.get_clock().now() + Duration(seconds=duration)
        else:
            self._att_cmd_end_time = None

        yaw_str = f'{self._att_cmd_yaw:.3f}' if math.isfinite(self._att_cmd_yaw) else 'nan'

        self.get_logger().info(
            f'🎛️ 收到姿态动作: roll={self._att_cmd_roll:.3f} rad, '
            f'pitch={self._att_cmd_pitch:.3f} rad, '
            f'yaw={yaw_str}, '
            f'duration={duration:.2f}s'
        )

    def local_position_callback(self, msg: VehicleLocalPosition):
        """本地位置回调"""
        self.current_position = msg
        
        # 检查位置是否有效
        if msg.xy_valid and msg.z_valid:
            if not self.local_position_valid:
                self.local_position_valid = True
                self.get_logger().info(
                    f'✅ 本地位置有效: ({msg.x:.2f}, {msg.y:.2f}, {msg.z:.2f})'
                )

    def _global_position_callback(self, msg: VehicleGlobalPosition):
        """飞艇专属：PX4 融合卫星全球位置回调 (WGS84 经纬高 AMSL)"""
        self._global_position = msg

    def _envelope_status_callback(self, msg):
        """飞艇专属：外部恒压系统实时压强与允许升降变化率回调"""
        self._envelope_status_msg = msg
        self._envelope_status_mono = time.monotonic()
        if bool(getattr(msg, 'sensor_valid', False)):
            self._envelope_ever_valid = True

    def _get_airship_pressure_decision(self) -> EnvelopePressureDecision:
        """获取当前飞艇囊压安全升降门控决策（仅 bionic_airship 且启用时生效）。"""
        if not self.enable_envelope_pressure_control or self._envelope_governor is None:
            return EnvelopePressureDecision(
                pressure_state=PRESSURE_STATE_NORMAL,
                max_safe_climb_speed=10.0,
                max_safe_descent_speed=10.0,
                max_climb_accel=5.0,
                max_descent_accel=5.0,
                emergency_descent_speed=0.0,
                thruster_authority_scale=1.0,
                status_text='未启用囊压限速',
            )
        now_m = time.monotonic()
        if not self._envelope_ever_valid:
            # 外部恒压系统尚未接入有效数据时：按标称安全速度与变化率运行，不阻断常规飞行
            return self._envelope_governor.evaluate(
                self._envelope_governor.cfg.target_pa, 0.0, sensor_valid=True
            )
        if self._envelope_status_msg is None or (now_m - self._envelope_status_mono) > 3.0:
            # 外部恒压系统曾接入但运行中超时断连：按保守限速与限加速度保护气囊
            return self._envelope_governor.evaluate(float('nan'), 0.0, sensor_valid=False)
        es = self._envelope_status_msg
        return self._envelope_governor.evaluate(
            diff_pressure_pa=float(getattr(es, 'differential_pressure_pa', 500.0)),
            pressure_rate_pa_s=float(getattr(es, 'pressure_rate_pa_s', 0.0)),
            sensor_valid=bool(getattr(es, 'sensor_valid', False)),
        )

    def _get_airship_terrain_decision(self, max_safe_climb_speed: float) -> TerrainGuardDecision:
        """飞艇专属：以 5Hz 周期评估卫星定位前方三维地形/铁塔走廊高度避障。"""
        if (
            not self.enable_terrain_avoidance
            or not self._goal_terrain_avoidance
            or self._terrain_guard is None
            or self._global_position is None
            or not bool(getattr(self._global_position, 'lat_lon_valid', False))
        ):
            return TerrainGuardDecision(terrain_available=False)

        now_m = time.monotonic()
        dt = now_m - self._last_terrain_eval_mono
        if dt < 0.2:
            return self._last_terrain_decision
        self._last_terrain_eval_mono = now_m

        gp = self._global_position
        cur_lat = float(gp.lat)
        cur_lon = float(gp.lon)
        cur_alt_amsl = float(gp.alt) if bool(getattr(gp, 'alt_valid', False)) else (self._current_enu_z() or 0.0)
        vx_east = float(self.current_position.vy) if (self.current_position is not None and math.isfinite(float(self.current_position.vy))) else 0.0
        vy_north = float(self.current_position.vx) if (self.current_position is not None and math.isfinite(float(self.current_position.vx))) else 0.0
        t_lat = self._current_goal_global[0] if self._current_goal_global else None
        t_lon = self._current_goal_global[1] if self._current_goal_global else None

        self._last_terrain_decision = self._terrain_guard.evaluate(
            cur_lat=cur_lat,
            cur_lon=cur_lon,
            cur_alt_amsl=cur_alt_amsl,
            vx_east=vx_east,
            vy_north=vy_north,
            target_lat=t_lat,
            target_lon=t_lon,
            max_safe_climb_speed=max_safe_climb_speed,
            dt=min(1.0, max(0.05, dt)),
        )
        return self._last_terrain_decision

    def _amsl_to_enu_z(self, alt_amsl: float) -> Optional[float]:
        """利用飞控当前 EKF 原点 ref_alt 将海拔 AMSL 转换为本机世界 ENU Z。"""
        if self.current_position is not None and bool(getattr(self.current_position, 'z_global', False)):
            ref_alt = float(getattr(self.current_position, 'ref_alt', 0.0))
            if math.isfinite(ref_alt):
                return float(alt_amsl) - ref_alt + self.spawn_offset_z
        if self._global_position is not None and bool(getattr(self._global_position, 'alt_valid', False)):
            cur_z = self._current_enu_z()
            if cur_z is not None:
                return cur_z + (float(alt_amsl) - float(self._global_position.alt))
        return None

    def status_callback(self, msg: VehicleStatus):
        """
        飞控状态回调
        
        Args:
            msg (VehicleStatus): PX4 飞控状态消息
        """
        prev_armed = (
            self.vehicle_status is not None
            and int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
        )
        now_armed = (int(msg.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED))
        self.vehicle_status = msg
        # nav_state == 14 表示 OFFBOARD 模式
        self.offboard_mode_active = (msg.nav_state == 14)
        # 未解锁或刚解锁瞬间刷新空闲锚点，避免带着历史偏移
        if not now_armed or (now_armed and not prev_armed):
            self._idle_hold_ned = None
        if not now_armed:
            self._airship_loiter_center = None
            if self.platform_mode == '3d':
                self._takeoff_ready = False
            if self._flight_action == 'takeoff':
                self._flight_action = None
        elif now_armed and not prev_armed and self._protection_locked:
            # 飞控已实际重新解锁（例如通过手动命令解锁生效），同步解除保护锁存
            self._protection_locked = False

    def _current_enu_z(self):
        """获取当前 ENU 世界坐标系下的 Z 高度（米），无效时返回 None"""
        if self.current_position is None or not bool(self.current_position.z_valid):
            return None
        return float(-float(self.current_position.z) + self.spawn_offset_z)

    def _enu_z_to_ned_z(self, enu_z: float) -> float:
        """将 ENU Z 高度转换为当前飞控实例局部 NED Z（Down）"""
        return -(float(enu_z) - self.spawn_offset_z)

    def _takeoff_z_tolerance(self) -> float:
        """
        按机架体型与垂向惯性分级的起飞预高度到位容差（米），与地面站门控保持同源一致：
        - flying_sphere / vector_sphere (Ø1.8m, 默认2m): 0.50m
        - bionic_dolphin (5.0m, 默认6m): 0.80m
        - bionic_airship (28.0m, 默认15m): 1.80m
        """
        vt = str(getattr(self, 'vehicle_type', '') or '').strip().lower()
        tol_by_type = {
            'bionic_airship': 1.80,
            'airship': 1.80,
            'bionic_dolphin': 0.80,
            'dolphin': 0.80,
            'flying_sphere': 0.50,
            'vector_sphere': 0.50,
            'sphere': 0.50,
        }
        base_tol = tol_by_type.get(vt, 0.50)
        req_z = max(0.3, float(getattr(self, 'takeoff_altitude', 2.0) or 2.0))
        return max(0.25, min(base_tol, 0.35 * req_z))

    def _send_force_disarm_command(self, reason: str = ''):
        """向 PX4 立即发送强制上锁锁桨指令（用于到达降落高度后的电机保护锁止）"""
        target_sys = 0
        target_comp = 1
        if self.vehicle_status is not None:
            if int(self.vehicle_status.system_id) > 0:
                target_sys = int(self.vehicle_status.system_id)
            if int(self.vehicle_status.component_id) > 0:
                target_comp = int(self.vehicle_status.component_id)
        cmd = VehicleCommand()
        cmd.command = 400      # VEHICLE_CMD_COMPONENT_ARM_DISARM
        cmd.param1 = 0.0       # Disarm
        cmd.param2 = 21196.0   # 强制上锁锁桨
        cmd.target_system = target_sys
        cmd.target_component = target_comp
        cmd.source_system = 255
        cmd.source_component = 1
        cmd.from_external = True
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.command_pub.publish(cmd)
        self.get_logger().warn(f'🔒 触发降落电机保护锁止，已发送强制上锁命令 ({reason})')

    def _manual_arming_str_callback(self, msg: String):
        """监听地面站手动解锁命令，仅手动 arm 时解除降落保护锁定"""
        cmd = str(msg.data or '').strip().lower()
        if cmd == 'arm':
            if self._protection_locked:
                self.get_logger().info('🔓 收到手动 Arming 解锁指令，解除降落电机保护锁止状态')
            self._protection_locked = False
            self._flight_action = None
        elif cmd in ('disarm', 'force_disarm', 'safe_disarm'):
            self._flight_action = None
            self.target_active = False
            if self.platform_mode == '3d':
                self._takeoff_ready = False
        self._publish_flight_state()

    def _manual_arming_bool_callback(self, msg: Bool):
        """监听 Bool 解锁接口，True 时解除降落保护锁定"""
        if bool(msg.data):
            if self._protection_locked:
                self.get_logger().info('🔓 收到手动 set_arm=True 解锁指令，解除降落电机保护锁止状态')
            self._protection_locked = False
            self._flight_action = None
        else:
            self._flight_action = None
            self.target_active = False
            if self.platform_mode == '3d':
                self._takeoff_ready = False
        self._publish_flight_state()

    def takeoff_command_callback(self, msg: Float32):
        """
        处理 3D 载体（飞行球/海豚/飞艇）起飞指令：
        - msg.data > 0: 指定本次起飞预高度（ENU Z，米），并更新 self.takeoff_altitude
        - msg.data <= 0: 使用当前 self.takeoff_altitude 默认预高度
        - 若处于降落电机保护锁止或未解锁状态，拒绝起飞并要求先手动点击 Arming 解锁
        """
        if self.platform_mode == '2d' or self.vehicle_type in ('usv', 'usv_diff'):
            self.get_logger().info('ℹ️ 2D 水面船无需执行 Z 向起飞动作，直接标记就绪')
            self._takeoff_ready = True
            self._publish_flight_state()
            return

        if self._protection_locked:
            self.get_logger().warn('🔒 当前处于降落电机保护锁止状态，请先手动点击 Arming 解锁后再执行起飞！')
            self._publish_flight_state()
            return

        is_armed = (
            self.vehicle_status is not None
            and int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
        )
        if not is_armed:
            self.get_logger().warn('⚠️ 当前未解锁（Disarmed），请先手动点击 Arming 解锁后再执行起飞！')
            self._publish_flight_state()
            return

        if self.current_position is None or not bool(self.current_position.xy_valid):
            self.get_logger().warn('⚠️ 本地位置无效，暂时无法执行起飞')
            return

        req_z = float(msg.data)
        if math.isfinite(req_z) and req_z > 0.0:
            self.takeoff_altitude = req_z
        target_z = max(0.3, float(self.takeoff_altitude))

        # 停止任何进行中的水平导航目标，原地锁定水平 XY 与航向，纯垂直爬升至预高度
        self.target_active = False
        self.target_position = None
        self.current_goal_id = None
        self._att_cmd_active = False

        cur_x = float(self.current_position.x)
        cur_y = float(self.current_position.y)
        cur_yaw = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else 0.0
        self._flight_lock_ned_xy_yaw = [cur_x, cur_y, cur_yaw]
        self._flight_target_enu_z = target_z
        self._flight_action = 'takeoff'
        self._takeoff_ramp_enu_z = None
        self._idle_hold_ned = None
        self._airship_loiter_center = None
        self._airship_takeoff_aero_phase = False
        self._ensure_offboard_if_armed()
        self.get_logger().info(f'🛫 开始垂直起飞：Z 爬升至设定预高度 {target_z:.2f}m')
        self._publish_flight_state()

    def land_command_callback(self, msg: Float32):
        """
        处理 3D 载体（飞行球/海豚/飞艇）降落指令：
        - msg.data >= 0: 指定本次降落保护高度（ENU Z，米），并更新 self.landing_altitude
        - msg.data < 0: 使用当前 self.landing_altitude 默认降落高度
        - Z 下降到 <= landing_altitude 时立即强制上锁电机并进入 _protection_locked 保护锁止状态
        """
        if self.platform_mode == '2d' or self.vehicle_type in ('usv', 'usv_diff'):
            self.get_logger().info('ℹ️ 2D 水面船无需执行 Z 向降落动作，仅清除当前导航目标')
            self.target_active = False
            self.target_position = None
            self.current_goal_id = None
            return

        req_land_z = float(msg.data)
        if math.isfinite(req_land_z) and req_land_z >= 0.0:
            self.landing_altitude = req_land_z
        land_z = max(0.0, float(self.landing_altitude))

        # 立即终止水平导航目标，转为原地垂直下降
        if self.target_active and self.current_goal_id is not None:
            self._send_nav_result(False, '已切换至降落动作')
        self.target_active = False
        self.target_position = None
        self.current_goal_id = None
        self._att_cmd_active = False
        self._takeoff_ready = False

        cur_enu_z = self._current_enu_z()
        is_armed = (
            self.vehicle_status is not None
            and int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
        )

        # 若当前高度已经 <= 设定降落高度，直接触发电机保护锁止！
        if cur_enu_z is not None and cur_enu_z <= land_z:
            self._flight_action = None
            self._protection_locked = True
            if is_armed:
                self._send_force_disarm_command(f'当前高度 Z={cur_enu_z:.2f}m <= 降落高度 {land_z:.2f}m')
            self._publish_flight_state()
            return

        if not is_armed:
            self._flight_action = None
            self._protection_locked = True
            self.get_logger().info(f'🔒 当前已上锁，直接进入降落电机保护锁止状态 (land_z={land_z:.2f}m)')
            self._publish_flight_state()
            return

        if self.current_position is None or not bool(self.current_position.xy_valid):
            self._send_force_disarm_command('位置无效紧急降落锁桨')
            self._protection_locked = True
            self._publish_flight_state()
            return

        cur_x = float(self.current_position.x)
        cur_y = float(self.current_position.y)
        cur_yaw = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else 0.0
        self._flight_lock_ned_xy_yaw = [cur_x, cur_y, cur_yaw]
        self._flight_target_enu_z = land_z
        self._flight_action = 'land'
        self._idle_hold_ned = None
        self._airship_loiter_center = None
        self._airship_land_vertical_phase = False
        self._ensure_offboard_if_armed()
        self.get_logger().info(f'🛬 开始垂直降落：Z 下降至设定降落高度 {land_z:.2f}m 后电机自动保护锁止')
        self._publish_flight_state()

    def _effective_reach_thresholds(self):
        """解析当前生效的目标到达判定阈值 `(xy_thr, z_thr)`（优先级：手动在线覆盖 > Goal 单次携带 > 机架自适应参数）。"""
        if self._manual_reach_xy_override is not None and self._manual_reach_xy_override > 0.0:
            xy_thr = float(self._manual_reach_xy_override)
        elif self._goal_reach_xy_threshold is not None and self._goal_reach_xy_threshold > 0.0:
            xy_thr = float(self._goal_reach_xy_threshold)
        else:
            xy_thr = float(self.reach_xy_threshold)

        if self._goal_reach_z_threshold is not None and self._goal_reach_z_threshold > 0.0:
            z_thr = float(self._goal_reach_z_threshold)
        else:
            z_thr = float(self.reach_z_threshold)
        return max(0.1, xy_thr), max(0.1, z_thr)

    def _set_arrival_threshold_callback(self, msg: Float32):
        """接收地面站在运行期动态下发的到达阈值（`>0` 为显式覆盖米数，`<=0` 恢复机架自适应默认阈值）。"""
        try:
            val = float(msg.data)
        except Exception:
            return
        if not math.isfinite(val):
            return
        if val > 0.0:
            val = max(0.1, min(val, 50.0))
            self._manual_reach_xy_override = val
            self.reach_xy_threshold = val
            self.target_reach_threshold = val
            if self._goal_reach_xy_threshold is not None:
                self._goal_reach_xy_threshold = val
            self.get_logger().info(
                f'🎯 已在线更新到达判定阈值: XY={val:.2f}m (机架={self.vehicle_type})'
            )
        else:
            self._manual_reach_xy_override = None
            self.reach_xy_threshold = float(self._airframe_default_xy_threshold)
            self.reach_z_threshold = float(self._airframe_default_z_threshold)
            self.target_reach_threshold = float(self.reach_xy_threshold)
            self._goal_reach_xy_threshold = None
            self._goal_reach_z_threshold = None
            self.get_logger().info(
                f'🔄 已恢复机架自适应到达判定阈值 ({self.vehicle_type}): '
                f'XY={self.reach_xy_threshold:.2f}m, Z={self.reach_z_threshold:.2f}m'
            )
        self._publish_flight_state()

    def _publish_flight_state(self):
        """定期发布 3D 起降、电机保护锁止与机架有效到达阈值状态（供 usv_status_node 与地面站同步）"""
        cur_enu_z = self._current_enu_z()
        is_armed = (
            self.vehicle_status is not None
            and int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
        )
        if self.platform_mode == '2d' or self.vehicle_type in ('usv', 'usv_diff'):
            takeoff_ready = bool(is_armed)
        else:
            tol = self._takeoff_z_tolerance()
            z_ok = (cur_enu_z is not None) and (cur_enu_z >= max(0.2, float(self.takeoff_altitude) - tol))
            takeoff_ready = bool(is_armed and (not self._protection_locked) and z_ok and self._flight_action != 'land')
            self._takeoff_ready = takeoff_ready

        eff_xy_thr, eff_z_thr = self._effective_reach_thresholds()
        payload = {
            'vehicle_type': str(self.vehicle_type),
            'platform_mode': str(self.platform_mode),
            'flight_action': self._flight_action or 'idle',
            'protection_locked': bool(self._protection_locked),
            'takeoff_ready': bool(takeoff_ready),
            'takeoff_altitude': float(self.takeoff_altitude),
            'landing_altitude': float(self.landing_altitude),
            'reach_xy_threshold': round(float(eff_xy_thr), 3),
            'reach_z_threshold': round(float(0.0 if self.platform_mode == '2d' else eff_z_thr), 3),
            'current_z': round(float(cur_enu_z), 3) if cur_enu_z is not None else None,
            'barrel_rolling': bool(self._barrel_rolling_active),
            'barrel_roll_dir': int(self._barrel_roll_dir) if self._barrel_rolling_active else 0,
        }
        if self._is_airship:
            td = self._last_terrain_decision
            payload['terrain_avoidance_enabled'] = bool(self.enable_terrain_avoidance)
            payload['terrain_avoidance_active'] = bool(td.active)
            payload['terrain_orbit_climb'] = bool(td.require_orbit_climb)
            payload['terrain_obstacle_label'] = str(td.obstacle_label or '')
            payload['terrain_min_safe_alt_amsl'] = round(float(td.min_safe_alt_amsl), 1) if td.min_safe_alt_amsl > -1e5 else None
            payload['envelope_pressure_control_enabled'] = bool(self.enable_envelope_pressure_control)
            if self._envelope_status_msg is not None:
                payload['envelope_diff_pressure_pa'] = round(float(self._envelope_status_msg.differential_pressure_pa), 1)
                payload['envelope_pressure_state'] = int(self._envelope_status_msg.pressure_state)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.flight_state_pub.publish(msg)

    def _set_barrel_rolling_state(self, active: bool, roll_dir: int = 0):
        """更新仿生海豚实时横滚状态；边沿跳变时立即广播 flight_state 供地面站态势符号零延迟高亮。"""
        now_active = bool(active)
        now_dir = int(roll_dir) if now_active else 0
        if (now_active != self._barrel_rolling_active) or (now_dir != self._barrel_roll_dir):
            self._barrel_rolling_active = now_active
            self._barrel_roll_dir = now_dir
            self._publish_flight_state()

    def _execute_vertical_flight_action(self):
        """执行 3D 垂直起飞或垂直降落（20Hz Offboard 定点垂直轨迹）"""
        if self.current_position is None or not bool(self.current_position.xy_valid):
            return

        cur_enu_z = self._current_enu_z()
        if cur_enu_z is None:
            return

        if self._flight_lock_ned_xy_yaw is None:
            cur_yaw = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else 0.0
            self._flight_lock_ned_xy_yaw = [float(self.current_position.x), float(self.current_position.y), cur_yaw]

        lock_x, lock_y, lock_yaw = self._flight_lock_ned_xy_yaw
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # 若起飞/降落执行中飞控尚未进入 OFFBOARD（如首次切模式正在预热或遇瞬时抖动），低频自动补发切 OFFBOARD
        if not self.offboard_mode_active:
            now_mono = time.monotonic()
            if (now_mono - getattr(self, '_last_offboard_switch_mono', 0.0)) >= 0.45:
                self._ensure_offboard_if_armed()

        if self._flight_action == 'land':
            land_z = float(self._flight_target_enu_z if self._flight_target_enu_z is not None else self.landing_altitude)
            # 一旦 Z 降到设定降落高度及以下，立即强制锁桨并锁存保护状态！
            if cur_enu_z <= land_z:
                self._flight_action = None
                self._protection_locked = True
                self._takeoff_ready = False
                self._idle_hold_ned = None
                self._airship_loiter_center = None
                self._airship_land_vertical_phase = False
                self._send_force_disarm_command(f'到达降落高度 Z={cur_enu_z:.2f}m <= {land_z:.2f}m')
                self._publish_flight_state()
                return

            # 28m 飞艇两段式极省电降落：
            # 阶段 1 (Z > airship_stol_transition_z): 螺旋气动滑降（矢量推进器保持 0° 水平，靠 X 尾翼低头节能下降）
            # 阶段 2 (Z <= airship_stol_transition_z): 锁存水平位置，以 0.35m/s 慢速轻柔垂直落地
            if self.vehicle_type == 'bionic_airship':
                if (not self._airship_land_vertical_phase) and (cur_enu_z > self.airship_stol_transition_z):
                    ned_trans_z = self._enu_z_to_ned_z(self.airship_stol_transition_z)
                    self._publish_airship_loiter_setpoint(
                        [float(lock_x), float(lock_y), float(ned_trans_z)],
                        target_ned_z=float(ned_trans_z),
                    )
                    return
                if not self._airship_land_vertical_phase:
                    self._airship_land_vertical_phase = True
                    cur_yaw = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else lock_yaw
                    self._flight_lock_ned_xy_yaw = [float(self.current_position.x), float(self.current_position.y), cur_yaw]
                    lock_x, lock_y, lock_yaw = self._flight_lock_ned_xy_yaw
                    self._land_ramp_enu_z = cur_enu_z
                    self.get_logger().info(
                        f'🛬 飞艇螺旋滑降抵达净空层 Z={cur_enu_z:.2f}m，转入慢速垂直落地 ({self.airship_vertical_descent_speed:.2f}m/s)'
                    )

            # 平滑垂直下降：目标高度略低于 land_z (land_z - 0.10m) 以确保干净利落穿过阈值触发锁桨
            step_dt = 1.0 / max(1.0, float(self.publish_rate))
            desc_spd = self.airship_vertical_descent_speed if self.vehicle_type == 'bionic_airship' else self.vertical_descent_speed
            if self.enable_envelope_pressure_control and self._envelope_governor is not None:
                p_dec = self._get_airship_pressure_decision()
                reg_vz = self._envelope_governor.regulate_vertical_velocity_enu(
                    -desc_spd, self._airship_prev_vz_enu, step_dt, p_dec
                )
                self._airship_prev_vz_enu = reg_vz
                desc_spd = max(0.0, -reg_vz)
            if not hasattr(self, '_land_ramp_enu_z') or self._land_ramp_enu_z is None:
                self._land_ramp_enu_z = cur_enu_z
            self._land_ramp_enu_z = max(land_z - 0.10, self._land_ramp_enu_z - desc_spd * step_dt)
            ned_target_z = self._enu_z_to_ned_z(self._land_ramp_enu_z)

            offboard_msg = OffboardControlMode()
            offboard_msg.position = True
            offboard_msg.velocity = False
            offboard_msg.acceleration = False
            offboard_msg.attitude = False
            offboard_msg.body_rate = False
            offboard_msg.timestamp = now_us
            self.offboard_mode_pub.publish(offboard_msg)

            sp = TrajectorySetpoint()
            sp.position[0] = float(lock_x)
            sp.position[1] = float(lock_y)
            sp.position[2] = float(ned_target_z)
            sp.velocity[0] = float('nan')
            sp.velocity[1] = float('nan')
            sp.velocity[2] = float('nan')
            sp.acceleration[0] = float('nan')
            sp.acceleration[1] = float('nan')
            sp.acceleration[2] = float('nan')
            sp.yaw = float(lock_yaw)
            sp.yawspeed = float('nan')
            sp.timestamp = now_us
            self.setpoint_pub.publish(sp)
            return

        if self._flight_action == 'takeoff':
            self._land_ramp_enu_z = None
            target_z = float(self._flight_target_enu_z if self._flight_target_enu_z is not None else self.takeoff_altitude)
            ned_final_z = self._enu_z_to_ned_z(target_z)
            tol = self._takeoff_z_tolerance()

            if abs(cur_enu_z - target_z) <= tol:
                self._flight_action = None
                self._takeoff_ramp_enu_z = None
                self._airship_takeoff_aero_phase = False
                self._takeoff_ready = True
                self._idle_hold_ned = [float(lock_x), float(lock_y), float(ned_final_z), float(lock_yaw)]
                if self.vehicle_type == 'bionic_airship':
                    # 户外抗风：飞艇起飞到位后立即进入 O 形 / 8 字形定高盘旋待命，不再原地静止悬停
                    self._airship_loiter_center = [float(lock_x), float(lock_y), float(ned_final_z)]
                    self._airship_loiter_heading = float(lock_yaw)
                    self.get_logger().info(
                        f'✅ 飞艇起飞到位：Z={cur_enu_z:.2f}m (目标={target_z:.2f}m)，进入'
                        f'{"8字形" if self.airship_loiter_pattern == "figure8" else "O形"}定高盘旋待命 '
                        f'(R={self._airship_loiter_radius:.1f}m, V={self._airship_loiter_speed:.1f}m/s)！'
                    )
                else:
                    self.get_logger().info(
                        f'✅ 起飞到位：当前 Z={cur_enu_z:.2f}m (目标预高度={target_z:.2f}m)，允许启动集群路径任务！'
                    )
                self._publish_flight_state()
                self._publish_idle_hold_setpoint()
                return

            # 28m 飞艇两段式极省电起飞：
            # 阶段 1 (Z < airship_stol_transition_z): 0.45m/s 低速短距垂直离地脱离障碍区
            # 阶段 2 (Z >= airship_stol_transition_z): 锁存进入水平矢量螺旋气动爬升（推进器 0° + X 尾翼抬头爬升至预高度）
            if self.vehicle_type == 'bionic_airship' and target_z > (self.airship_stol_transition_z + 0.5):
                if cur_enu_z >= self.airship_stol_transition_z:
                    self._airship_takeoff_aero_phase = True
                elif cur_enu_z < (self.airship_stol_transition_z - 1.5):
                    # 仅在异常下掉超过 1.5m 时才回退垂向保护
                    self._airship_takeoff_aero_phase = False
                if self._airship_takeoff_aero_phase:
                    if self._airship_loiter_center is None:
                        self._airship_loiter_center = [float(lock_x), float(lock_y), float(ned_final_z)]
                        self._airship_loiter_heading = float(lock_yaw)
                        self.get_logger().info(
                            f'🛫 飞艇离地净空 Z={cur_enu_z:.2f}m，切换水平螺旋气动爬升至 {target_z:.1f}m (极省电模式)'
                        )
                    self._publish_airship_loiter_setpoint(
                        [float(lock_x), float(lock_y), float(ned_final_z)],
                        target_ned_z=float(ned_final_z),
                    )
                    return

            # 平滑垂直爬升斜坡（飞艇采用低速极省电离地，并按专用压控实时压强调节速度与变化率 dvz/dt）
            step_dt = 1.0 / max(1.0, float(self.publish_rate))
            climb_spd = self.airship_vertical_climb_speed if self.vehicle_type == 'bionic_airship' else self.vertical_climb_speed
            desc_spd = self.airship_vertical_descent_speed if self.vehicle_type == 'bionic_airship' else self.vertical_descent_speed
            if not hasattr(self, '_takeoff_ramp_enu_z') or self._takeoff_ramp_enu_z is None:
                self._takeoff_ramp_enu_z = cur_enu_z
            if self.enable_envelope_pressure_control and self._envelope_governor is not None:
                p_dec = self._get_airship_pressure_decision()
                des_vz = climb_spd if self._takeoff_ramp_enu_z < target_z else -desc_spd
                reg_vz = self._envelope_governor.regulate_vertical_velocity_enu(
                    des_vz, self._airship_prev_vz_enu, step_dt, p_dec
                )
                self._airship_prev_vz_enu = reg_vz
                if reg_vz >= 0.0:
                    self._takeoff_ramp_enu_z = min(target_z, self._takeoff_ramp_enu_z + reg_vz * step_dt)
                else:
                    self._takeoff_ramp_enu_z = max(target_z, self._takeoff_ramp_enu_z + reg_vz * step_dt)
            else:
                if self._takeoff_ramp_enu_z < target_z:
                    self._takeoff_ramp_enu_z = min(target_z, self._takeoff_ramp_enu_z + climb_spd * step_dt)
                else:
                    self._takeoff_ramp_enu_z = max(target_z, self._takeoff_ramp_enu_z - desc_spd * step_dt)
            ned_ramp_z = self._enu_z_to_ned_z(self._takeoff_ramp_enu_z)

            offboard_msg = OffboardControlMode()
            offboard_msg.position = True
            offboard_msg.velocity = False
            offboard_msg.acceleration = False
            offboard_msg.attitude = False
            offboard_msg.body_rate = False
            offboard_msg.timestamp = now_us
            self.offboard_mode_pub.publish(offboard_msg)

            sp = TrajectorySetpoint()
            sp.position[0] = float(lock_x)
            sp.position[1] = float(lock_y)
            sp.position[2] = float(ned_ramp_z)
            sp.velocity[0] = float('nan')
            sp.velocity[1] = float('nan')
            sp.velocity[2] = float('nan')
            sp.acceleration[0] = float('nan')
            sp.acceleration[1] = float('nan')
            sp.acceleration[2] = float('nan')
            sp.yaw = float(lock_yaw)
            sp.yawspeed = float('nan')
            sp.timestamp = now_us
            self.setpoint_pub.publish(sp)
            return

    def _ensure_offboard_if_armed(self):
        """当飞控已解锁但处于非 OFFBOARD（如 HOLD/STABILIZED）时，收到导航目标自动切回 OFFBOARD"""
        if self._protection_locked:
            return
        if self.vehicle_status is None:
            return
        is_armed = int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
        if not is_armed or int(self.vehicle_status.nav_state) == 14:
            return

        target_sys = int(self.vehicle_status.system_id) if int(self.vehicle_status.system_id) > 0 else 0
        target_comp = int(self.vehicle_status.component_id) if int(self.vehicle_status.component_id) > 0 else 1
        cmd = VehicleCommand()
        cmd.command = 176  # VEHICLE_CMD_DO_SET_MODE
        cmd.param1 = 1.0
        cmd.param2 = 6.0   # PX4_CUSTOM_MAIN_MODE_OFFBOARD
        cmd.param3 = 0.0
        cmd.target_system = target_sys
        cmd.target_component = target_comp
        cmd.source_system = 255
        cmd.source_component = 1
        cmd.from_external = True
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self._last_offboard_switch_mono = time.monotonic()
        self.command_pub.publish(cmd)
        self.get_logger().info(
            f'🔄 已解锁且收到新导航目标，自动切换至 OFFBOARD (target_system={target_sys})'
        )

    def target_callback(self, msg: PoseStamped):
        """
        目标点回调
        
        Args:
            msg (PoseStamped): 目标位置消息
        """
        if self._protection_locked:
            self.get_logger().warn('🔒 降落电机保护锁止中，已忽略目标点指令（请先手动点击 Arming 解锁）')
            return
        if self._flight_action == 'land':
            self.get_logger().warn('🛬 正在执行降落动作，已忽略新目标点指令')
            return
        self._flight_action = None
        self.target_position = msg
        self.target_active = True
        self._idle_hold_ned = None
        self._airship_loiter_center = None
        if self.current_goal_id is None:
            self.current_goal_id = 1
            self.goal_start_time = self.get_clock().now()
        self._integrated_yaw_ned = None
        self._ensure_offboard_if_armed()
        
        self.get_logger().info(
            f'📍 收到目标点: ({msg.pose.position.x:.2f}, '
            f'{msg.pose.position.y:.2f}, {msg.pose.position.z:.2f})'
        )

    def rl_cmd_callback(self, msg: TwistStamped):
        """接收 RL 推理节点发布的机体速度与角速度 (linear.x, angular.z, ENU/FLU)"""
        self._rl_cmd_msg = msg
        self._rl_cmd_mono_time = time.monotonic()

    def rl_hold_cmd_callback(self, msg: TwistStamped):
        """接收飞艇专职智能风场驻留 RL 输出的速度指令 (linear.x=v_air_fwd, linear.z=vz_enu, angular.z=omega_enu)"""
        self._rl_hold_cmd_msg = msg
        self._rl_hold_cmd_mono_time = time.monotonic()

    def rl_wind_est_callback(self, msg: Vector3Stamped):
        """接收机载在线风估计器实时发布的 ENU 环境风速，供飞艇动态风场节能盘旋使用"""
        wx = float(msg.vector.x)
        wy = float(msg.vector.y)
        if math.isfinite(wx) and math.isfinite(wy):
            self.airship_wind_est_x = wx
            self.airship_wind_est_y = wy

    def nav_goal_callback(self, msg: NavigationGoal):
        """
        导航目标回调（新版接口，来自地面站或本地编队跟随节点）
        
        Args:
            msg (NavigationGoal): 导航目标消息
        """
        if self._protection_locked:
            self.get_logger().warn(
                f'🔒 降落电机保护锁止中，拒绝导航目标 [ID={msg.goal_id}]（请先手动点击 Arming 解锁）'
            )
            try:
                ack = NavigationAck()
                ack.goal_id = int(msg.goal_id)
                ack.accepted = False
                ack.execute_mask = 0
                ack.message = '电机处于降落保护锁止状态，需手动解锁'
                ack.timestamp = self.get_clock().now().to_msg()
                self.nav_ack_pub.publish(ack)
            except Exception:
                pass
            return
        if self._flight_action == 'land':
            self.get_logger().warn(f'🛬 正在执行降落动作，拒绝导航目标 [ID={msg.goal_id}]')
            return

        self._flight_action = None
        is_same_goal = (
            self.target_active
            and self.current_goal_id is not None
            and int(self.current_goal_id) == int(msg.goal_id)
        )
        is_continuous_follow = str(getattr(msg, 'task_name', '')).startswith('formation_follow_')

        # 提取 PoseStamped（若启用全球经纬高航点，则按飞控 EKF 参考原点高精度转换到局部坐标）
        target_pose = msg.target_pose
        use_global = bool(getattr(msg, 'use_global_position', False))
        if use_global:
            t_lat = float(getattr(msg, 'target_lat', 0.0))
            t_lon = float(getattr(msg, 'target_lon', 0.0))
            t_alt = float(getattr(msg, 'target_alt_amsl', 0.0))
            self._current_goal_global = (t_lat, t_lon, t_alt)
            self._goal_terrain_avoidance = bool(getattr(msg, 'enable_terrain_avoidance', True))
            if (
                self.current_position is not None
                and bool(getattr(self.current_position, 'xy_global', False))
            ):
                ref_lat = float(self.current_position.ref_lat)
                ref_lon = float(self.current_position.ref_lon)
                ref_alt = float(self.current_position.ref_alt) if bool(getattr(self.current_position, 'z_global', False)) else 0.0
                enu_xyz = GeoUtils.gps_to_xyz(t_lat, t_lon, t_alt, ref_lat, ref_lon, ref_alt)
                converted = PoseStamped()
                converted.header = target_pose.header
                converted.pose.orientation = target_pose.pose.orientation
                if self.coordinate_system == 'NED':
                    converted.pose.position.x = float(enu_xyz['y']) + self.spawn_offset_y
                    converted.pose.position.y = float(enu_xyz['x']) + self.spawn_offset_x
                    converted.pose.position.z = float(-enu_xyz['z']) - self.spawn_offset_z
                else:
                    converted.pose.position.x = float(enu_xyz['x']) + self.spawn_offset_x
                    converted.pose.position.y = float(enu_xyz['y']) + self.spawn_offset_y
                    converted.pose.position.z = float(enu_xyz['z']) + self.spawn_offset_z
                target_pose = converted
        else:
            self._current_goal_global = None
            self._goal_terrain_avoidance = bool(getattr(msg, 'enable_terrain_avoidance', True))

        self.target_position = target_pose
        self.target_active = True
        self._is_continuous_follow = is_continuous_follow
        self._idle_hold_ned = None
        self._airship_loiter_center = None
        if not is_same_goal:
            self._pos_z_ramp_enu = None
        
        # 记录目标信息（飞艇全球经纬高远距航点保底 1800s，避免长航程或山前爬高避障误判超时）
        self.current_goal_id = msg.goal_id
        self.goal_start_time = self.get_clock().now()
        default_to = 1800.0 if (self._is_airship and use_global) else 300.0
        self.goal_timeout = max(default_to, float(msg.timeout)) if msg.timeout > 0 else default_to
        self.enable_yaw = bool(getattr(msg, 'enable_yaw', False))
        if not is_same_goal:
            self._integrated_yaw_ned = None
            self._ensure_offboard_if_armed()

        # 记录当前目标的到达判定阈值（GS 可按平台模式下发）
        try:
            xy_thr = float(getattr(msg, 'reach_xy_threshold', 0.0))
            z_thr = float(getattr(msg, 'reach_z_threshold', 0.0))
            self._goal_reach_xy_threshold = xy_thr if xy_thr > 0.0 else None
            self._goal_reach_z_threshold = z_thr if z_thr > 0.0 else None
        except Exception:
            self._goal_reach_xy_threshold = None
            self._goal_reach_z_threshold = None
        
        if not is_same_goal:
            pos = msg.target_pose.pose.position
            self.get_logger().info(
                f'🎯 收到导航目标 [ID={msg.goal_id}]: '
                f'({pos.x:.2f}, {pos.y:.2f}, {pos.z:.2f}), 超时={self.goal_timeout:.0f}s'
            )

            # 立即发送“收到/接受”应答（与完成结果解耦）
            try:
                execute_mask = int(NavigationAck.EXECUTE_POS) | int(NavigationAck.EXECUTE_YAW)
                if self.platform_mode == '3d' and self.use_setpoint_6dof:
                    execute_mask |= int(NavigationAck.EXECUTE_ROLL) | int(NavigationAck.EXECUTE_PITCH)

                ack = NavigationAck()
                ack.goal_id = int(msg.goal_id)
                ack.accepted = True
                ack.execute_mask = int(execute_mask)
                if self.platform_mode == '2d':
                    ack.message = '2D 平台：执行位置+yaw，忽略 roll/pitch'
                elif self.platform_mode == '3d' and not self.use_setpoint_6dof:
                    ack.message = '3D 平台：已收到目标；未启用 6DoF，下发 roll/pitch 将被忽略'
                else:
                    ack.message = '已收到目标，开始执行'
                ack.timestamp = self.get_clock().now().to_msg()
                self.nav_ack_pub.publish(ack)
            except Exception as e:
                self.get_logger().warn(f'发布 navigation/ack 失败: {e}')
        
        # 发送实时反馈（让 RL 推理节点与地面站实时获取最新距离与航向误差）
        distance = self._calculate_distance_to_target()
        self._send_nav_feedback(distance if distance else 0.0)

    def _check_and_complete_goal_arrival(self) -> bool:
        """高频 (20Hz) 目标到达实时检测：避免高速飞艇 (10~17m/s) 在 1Hz 采样间隙穿圈漏判。"""
        if not self.target_active or self.current_goal_id is None:
            return False
        if getattr(self, '_is_continuous_follow', False):
            return False
        if not self._is_target_reached():
            return False

        if self.vehicle_type == 'bionic_airship' and self.target_position is not None:
            tp = self.target_position.pose.position
            if self.coordinate_system == 'NED':
                lx = float(tp.x) - self.spawn_offset_y
                ly = float(tp.y) - self.spawn_offset_x
                lz = float(tp.z) + self.spawn_offset_z
            else:
                lx = float(tp.y) - self.spawn_offset_y
                ly = float(tp.x) - self.spawn_offset_x
                lz = -(float(tp.z) - self.spawn_offset_z)
            self._airship_loiter_center = [lx, ly, lz]
            self.get_logger().info(
                f'🌀 飞艇到达目标，进入 O 形定高盘旋待命 (R={self._airship_loiter_radius:.1f}m, '
                f'V={self._airship_loiter_speed:.1f}m/s, Z={-lz + self.spawn_offset_z:.1f}m)'
            )
        self._send_nav_result(True, '到达目标')
        self.target_active = False
        self.current_goal_id = None
        return True

    def publish_nav_feedback(self):
        """
        定时发布导航反馈
        """
        if not self.target_active or self.current_goal_id is None:
            return
        
        # 计算到目标的距离（用于反馈/ETA；2D=水平距离，3D=欧氏距离）
        distance = self._calculate_distance_to_target()

        # 兜底检查是否到达目标（主检测已前移至 20Hz publish_setpoint）
        if self._check_and_complete_goal_arrival():
            return
        
        # 检查超时
        if self.goal_start_time is not None:
            elapsed = (self.get_clock().now() - self.goal_start_time).nanoseconds / 1e9
            if elapsed > self.goal_timeout:
                self._send_nav_result(False, '超时')
                self.target_active = False
                self.current_goal_id = None
                return
        
        # 发送执行中反馈
        self._send_nav_feedback(distance if distance else 0.0)

    def _calculate_xy_distance_and_z_error(self):
        """计算到目标的水平距离与高度误差（基于当前(px4)NED位置）。

        Returns:
            (xy_dist, z_err):
              - xy_dist: 水平距离(米)
              - z_err: 高度方向误差(米，NED Down 方向；仅用于绝对值判定)
            若数据不足返回 (None, None)
        """
        if self.current_position is None or self.target_position is None:
            return None, None

        target = self.target_position.pose.position

        # 当前(px4)为 NED。目标点可能是 NED(直接输入) 或 ENU(需要转换并扣除世界出生点偏移)。
        if self.coordinate_system == 'NED':
            dx = (float(target.x) - self.spawn_offset_y) - float(self.current_position.x)
            dy = (float(target.y) - self.spawn_offset_x) - float(self.current_position.y)
            dz = (float(target.z) + self.spawn_offset_z) - float(self.current_position.z)
        else:
            # ENU 输入，当前位置是 NED
            tx_enu = float(target.x) - self.spawn_offset_x
            ty_enu = float(target.y) - self.spawn_offset_y
            tz_enu = float(target.z) - self.spawn_offset_z
            dx = ty_enu - float(self.current_position.x)
            dy = tx_enu - float(self.current_position.y)
            dz = -tz_enu - float(self.current_position.z)

        return math.hypot(dx, dy), dz

    def _is_target_reached(self) -> bool:
        """到达判定：2D 用水平距离；3D 用 XY+Z 双阈值（统一走机架自适应/动态覆盖阈值）。"""
        if not self.target_active or self.current_goal_id is None:
            return False

        xy_dist, z_err = self._calculate_xy_distance_and_z_error()
        if xy_dist is None or z_err is None:
            return False

        xy_thr, z_thr = self._effective_reach_thresholds()
        if self.platform_mode == '2d':
            return float(xy_dist) < xy_thr

        # 3D：水平和高度分别收敛
        return (float(xy_dist) < xy_thr) and (abs(float(z_err)) < z_thr)

    def _send_nav_feedback(self, distance: float):
        """发送导航反馈"""
        if self.current_goal_id is None:
            return

        xy_distance = None
        z_err = None
        try:
            xy_distance, z_err = self._calculate_xy_distance_and_z_error()
        except Exception:
            xy_distance, z_err = None, None

        heading_error_deg = 0.0
        estimated_time = 0.0

        # 计算航向误差（度）
        # 优先：使用目标姿态里的 yaw（即 GS/任务下发的 yaw）
        # 回退：使用“朝向目标点”的方位角
        try:
            if self.current_position is not None and self.target_position is not None:
                cur_heading = float(self.current_position.heading)
                if math.isfinite(cur_heading):
                    target_yaw = None

                    # 1) 尝试从目标四元数中取 yaw
                    q = self.target_position.pose.orientation
                    if any(math.isfinite(float(v)) for v in (q.x, q.y, q.z, q.w)):
                        target_yaw = self._quaternion_to_yaw(q)
                        # ENU -> NED yaw 转换（与 publish_setpoint 保持一致）
                        if self.coordinate_system != 'NED':
                            target_yaw = math.pi / 2.0 - target_yaw

                    # 2) 若目标 yaw 不可用，回退到朝向目标点方位角（需扣除出生点偏移并对齐 NED）
                    if target_yaw is None or not math.isfinite(float(target_yaw)) or not self.enable_yaw:
                        target = self.target_position.pose.position
                        if self.coordinate_system == 'NED':
                            dx = (float(target.x) - self.spawn_offset_y) - float(self.current_position.x)
                            dy = (float(target.y) - self.spawn_offset_x) - float(self.current_position.y)
                        else:
                            tx_enu = float(target.x) - self.spawn_offset_x
                            ty_enu = float(target.y) - self.spawn_offset_y
                            dx = ty_enu - float(self.current_position.x)  # North
                            dy = tx_enu - float(self.current_position.y)  # East
                        if abs(dx) > 1e-6 or abs(dy) > 1e-6:
                            target_yaw = math.atan2(dy, dx)
                        else:
                            target_yaw = cur_heading

                    heading_error = float(target_yaw) - cur_heading
                    heading_error = (heading_error + math.pi) % (2.0 * math.pi) - math.pi
                    heading_error_deg = math.degrees(heading_error)

                # 简单的 ETA 估算：水平距离 / 水平速度
                # 说明：PX4 vx/vy 为水平速度分量，因此 ETA 用 xy_distance 更合理。
                eta_distance = xy_distance if (xy_distance is not None and math.isfinite(float(xy_distance))) else distance
                if eta_distance is not None and self.current_position is not None:
                    vx = float(self.current_position.vx)
                    vy = float(self.current_position.vy)
                    if math.isfinite(vx) and math.isfinite(vy):
                        speed = math.hypot(vx, vy)
                        if speed > 0.1 and math.isfinite(float(eta_distance)):
                            estimated_time = float(eta_distance) / speed
        except Exception:
            heading_error_deg = 0.0
            estimated_time = 0.0
        
        feedback = NavigationFeedback()
        feedback.goal_id = self.current_goal_id
        feedback.distance_to_goal = distance
        feedback.xy_distance_to_goal = float(xy_distance) if xy_distance is not None else float(distance)
        feedback.z_error = float(z_err) if z_err is not None else 0.0
        feedback.heading_error = float(heading_error_deg)
        feedback.estimated_time = float(estimated_time)
        feedback.timestamp = self.get_clock().now().to_msg()
        
        self.nav_feedback_pub.publish(feedback)

    def _quaternion_to_rpy(self, q):
        """从四元数提取 roll/pitch/yaw（弧度）。"""
        x = float(q.x)
        y = float(q.y)
        z = float(q.z)
        w = float(q.w)

        # roll (x-axis rotation)
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # pitch (y-axis rotation)
        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        # yaw (z-axis rotation)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw

    def _rpy_to_quaternion(self, roll: float, pitch: float, yaw: float):
        """从 roll/pitch/yaw 生成四元数 (x,y,z,w)。"""
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)

        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        return x, y, z, w

    def _send_nav_result(self, success: bool, message: str):
        """发送导航结果"""
        if self.current_goal_id is None:
            return
        
        result = NavigationResult()
        result.goal_id = self.current_goal_id
        result.success = success
        # error_code: 0=成功, 1=超时, 2=取消, 3=其他错误
        if success:
            result.error_code = 0
        elif '超时' in message:
            result.error_code = 1
        elif '取消' in message:
            result.error_code = 2
        else:
            result.error_code = 3
        result.message = message
        result.timestamp = self.get_clock().now().to_msg()
        
        self.nav_result_pub.publish(result)
        
        status_str = '✅ 成功' if success else '❌ 失败'
        self.get_logger().info(f'{status_str} 导航目标 [ID={self.current_goal_id}]: {message}')

    def _calculate_distance_to_target(self) -> float:
        """计算到目标的距离"""
        if self.current_position is None or self.target_position is None:
            return None

        target = self.target_position.pose.position

        # 当前(px4)为 NED。目标点可能是 NED(直接输入) 或 ENU(需要转换并扣除世界出生点偏移)。
        if self.coordinate_system == 'NED':
            dx = (float(target.x) - self.spawn_offset_y) - float(self.current_position.x)
            dy = (float(target.y) - self.spawn_offset_x) - float(self.current_position.y)
            dz = (float(target.z) + self.spawn_offset_z) - float(self.current_position.z)
        else:
            # ENU 输入，当前位置是 NED
            tx_enu = float(target.x) - self.spawn_offset_x
            ty_enu = float(target.y) - self.spawn_offset_y
            tz_enu = float(target.z) - self.spawn_offset_z
            dx = ty_enu - float(self.current_position.x)
            dy = tx_enu - float(self.current_position.y)
            dz = -tz_enu - float(self.current_position.z)

        if self.platform_mode == '2d':
            return math.hypot(dx, dy)
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def avoidance_target_callback(self, msg: PoseStamped):
        """
        避障目标点回调
        
        Args:
            msg (PoseStamped): 避障目标位置消息
        """
        self.avoidance_position = msg

    def avoidance_flag_callback(self, msg: Bool):
        """
        避障标志回调
        
        Args:
            msg (Bool): 避障模式标志
        """
        if msg.data != self.avoidance_active:
            self.avoidance_active = msg.data
            status = "激活" if msg.data else "停用"
            self.get_logger().info(f'🚧 避障模式 {status}')

    def clear_target_callback(self, msg: Bool):
        """
        清除目标点回调（兼作 stop_navigation / cancel_navigation 入口）。
        对于已解锁在空中的 28m 仿生飞艇，不清空悬停锚点，而是保留已有锚点或以当前位置锁存，
        确保在 OFFBOARD 模式下立即进入智能风场驻留/迎风悬停状态。
        
        Args:
            msg (Bool): 清除标志
        """
        if msg.data:
            self.target_position = None
            self.avoidance_position = None
            self.target_active = False
            self.current_goal_id = None
            self._idle_hold_ned = None
            self._set_barrel_rolling_state(False, 0)

            is_armed = (
                self.vehicle_status is not None
                and int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
            )
            cur_enu_z = self._current_enu_z()
            airship_airborne = (
                self.vehicle_type == 'bionic_airship'
                and is_armed
                and (not self._protection_locked)
                and self._flight_action != 'land'
                and self.current_position is not None
                and bool(self.current_position.xy_valid)
                and (cur_enu_z is not None and cur_enu_z > 2.0)
            )
            if airship_airborne:
                if self._airship_loiter_center is None:
                    cur_x = float(self.current_position.x)
                    cur_y = float(self.current_position.y)
                    cur_z = float(self.current_position.z) if bool(self.current_position.z_valid) else 0.0
                    cur_yaw = (
                        float(self.current_position.heading)
                        if math.isfinite(float(self.current_position.heading))
                        else 0.0
                    )
                    self._airship_loiter_center = [cur_x, cur_y, cur_z]
                    self._airship_loiter_heading = cur_yaw
                self.get_logger().info(
                    f'🗑️ 目标点已清除，飞艇保持 OFFBOARD 进入智能风场悬停 '
                    f'(锚点 Z={-self._airship_loiter_center[2] + self.spawn_offset_z:.1f}m)'
                )
            else:
                self._airship_loiter_center = None
                self.get_logger().info('🗑️ 目标点已清除')

    def _publish_airship_loiter_setpoint(self, center_ned, target_ned_z=None, pattern=None):
        """
        户外抗风飞艇盘旋导引（支持 'orbit' O形 与 'figure8' 8字形）：
        - 以速度模式维持巡航空速（触发 PX4 水平高效推进 + X 尾翼俯仰节能升降，禁止推进器直推升降）
        - 通过切向矢量场稳住盘旋中心位置，并通过 vz_ned 闭环实现螺旋爬升 / 螺旋滑降 / 定高待命
        """
        if self.current_position is None or not bool(self.current_position.xy_valid):
            return
        cur_x = float(self.current_position.x)
        cur_y = float(self.current_position.y)
        cur_z = float(self.current_position.z) if bool(self.current_position.z_valid) else 0.0
        cur_yaw = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else 0.0
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        cx_base, cy_base, cz_base = float(center_ned[0]), float(center_ned[1]), float(center_ned[2])
        cz_goal = cz_base if target_ned_z is None else float(target_ned_z)
        r_des = max(10.0, float(self._airship_loiter_radius))
        v_loiter = max(0.8, float(self._airship_loiter_speed))
        pat = (pattern or self.airship_loiter_pattern or 'orbit').lower()

        cur_vn = float(self.current_position.vx) if math.isfinite(float(self.current_position.vx)) else 0.0
        cur_ve = float(self.current_position.vy) if math.isfinite(float(self.current_position.vy)) else 0.0
        cur_spd_xy = math.hypot(cur_vn, cur_ve)
        v_fwd_gnd = cur_vn * math.cos(cur_yaw) + cur_ve * math.sin(cur_yaw)

        wn = float(self.airship_wind_est_y)  # ENU Y -> NED North
        we = float(self.airship_wind_est_x)  # ENU X -> NED East
        wind_mag = math.hypot(wn, we)
        w_along = wn * math.cos(cur_yaw) + we * math.sin(cur_yaw)
        now_mono = time.monotonic()

        # 发布当前定高待命锚点 (ENU) 给 policy_inference_node 驱动专职风场驻留 RL 策略
        if target_ned_z is None and getattr(self, 'airship_loiter_anchor_pub', None) is not None:
            anchor_msg = PoseStamped()
            anchor_msg.header.stamp = self.get_clock().now().to_msg()
            anchor_msg.header.frame_id = 'map'
            anchor_msg.pose.position.x = float(cy_base + self.spawn_offset_x)
            anchor_msg.pose.position.y = float(cx_base + self.spawn_offset_y)
            anchor_msg.pose.position.z = float(-cz_goal + self.spawn_offset_z)
            anchor_msg.pose.orientation.w = 1.0
            self.airship_loiter_anchor_pub.publish(anchor_msg)

        # 优先使用专职智能风场驻留 RL 模型（bionic_airship_hold_rl_policy.pt）：
        # 自动融合 0~11m/s 实时风场、立方能耗最优与 6 邻机立体避让；未加载或超时则自动无缝回退下方规则兜底。
        if (
            target_ned_z is None
            and self.airship_use_rl_hold
            and self._rl_hold_cmd_msg is not None
            and (now_mono - self._rl_hold_cmd_mono_time) <= self.rl_cmd_timeout
        ):
            hold_frame = str(getattr(self._rl_hold_cmd_msg.header, 'frame_id', '') or '').strip()
            v_rl_raw = float(self._rl_hold_cmd_msg.twist.linear.x)
            vz_enu_rl = float(self._rl_hold_cmd_msg.twist.linear.z)
            omega_enu_rl = float(self._rl_hold_cmd_msg.twist.angular.z)
            # 零偏航死区：|omega| < 0.06 rad/s 归零，避免 PX4 偏航积分器把单侧电机拉起推飞飞艇
            if abs(omega_enu_rl) < 0.06:
                omega_enu_rl = 0.0

            if hold_frame == 'base_link_3d_hold_gnd':
                # 新版紧凑驻留 RL 直接输出期望前向地速 (1:1 对齐 PX4 地速环，彻底消除侧飞放大)
                v_gnd_sp = max(-1.5, min(6.0, v_rl_raw))
            else:
                v_gnd_sp = max(-1.5, min(6.0, max(0.0, v_rl_raw) + w_along))

            yawspeed_cmd = max(-0.42, min(0.42, -omega_enu_rl))
            # 悬停高度节能死区（默认 ±1.8m）：死区内零垂向指令让舵面与推进器彻底休眠；超出死区再温和靠尾翼气动调高
            dz_hold = cz_goal - cur_z
            if abs(dz_hold) <= self.airship_hold_z_deadband:
                vz_ned_cmd = 0.0
            else:
                dz_excess = dz_hold - math.copysign(self.airship_hold_z_deadband, dz_hold)
                vz_ned_cmd = max(-0.45, min(0.45, 0.30 * dz_excess))

            # 45m 外圈防跑远护栏（遵循无反推飞艇真实物理：强风下严禁在逆风侧 180° 掉头或满舵差动飙速！）
            dx_anchor = cx_base - cur_x
            dy_anchor = cy_base - cur_y
            dist_anchor = math.hypot(dx_anchor, dy_anchor)
            if dist_anchor > 45.0:
                if wind_mag >= 2.0:
                    yaw_into_wind = math.atan2(-we, -wn)
                    ux_w, uy_w = math.cos(yaw_into_wind), math.sin(yaw_into_wind)
                    rx_w, ry_w = -uy_w, ux_w
                    e_par = dx_anchor * ux_w + dy_anchor * uy_w
                    e_perp = dx_anchor * rx_w + dy_anchor * ry_w
                    if e_par > 10.0:
                        # 被风吹到下风侧 >10m：保持迎风 + 小幅蟹行角 (±18°)，温和对称前推回心
                        crab = max(-0.32, min(0.32, math.atan2(e_perp, max(45.0, e_par + 45.0))))
                        yaw_ref = (yaw_into_wind + crab + math.pi) % (2.0 * math.pi) - math.pi
                        v_gnd_sp = max(v_gnd_sp, min(3.5, 1.8 + 0.03 * (e_par - 10.0)))
                    else:
                        # 在锚点逆风侧超前：严禁 180° 掉头！保持迎风零推力，让来风免费把飞艇吹回锚点
                        yaw_ref = yaw_into_wind
                        v_gnd_sp = min(v_gnd_sp, -0.8)
                    err_w = (yaw_ref - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi
                    yawspeed_cmd = 0.0 if abs(err_w) <= 0.14 else max(-0.16, min(0.16, 0.35 * err_w))
                else:
                    bearing_anchor = math.atan2(dy_anchor, dx_anchor)
                    err_anchor = (bearing_anchor - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi
                    if abs(err_anchor) > 0.75:
                        v_gnd_sp = min(v_gnd_sp, 0.8)
                        yawspeed_cmd = max(-0.20, min(0.20, 0.35 * err_anchor))
                    else:
                        v_gnd_sp = max(v_gnd_sp, min(3.5, 1.8 + 0.03 * (dist_anchor - 45.0)))

            offboard_msg = OffboardControlMode()
            offboard_msg.position = False
            offboard_msg.velocity = True
            offboard_msg.acceleration = False
            offboard_msg.attitude = False
            offboard_msg.body_rate = False
            offboard_msg.timestamp = now_us
            self.offboard_mode_pub.publish(offboard_msg)

            sp = TrajectorySetpoint()
            sp.position[0] = float('nan')
            sp.position[1] = float('nan')
            sp.position[2] = float('nan')
            sp.velocity[0] = float(v_gnd_sp * math.cos(cur_yaw))
            sp.velocity[1] = float(v_gnd_sp * math.sin(cur_yaw))
            sp.velocity[2] = float(vz_ned_cmd)
            sp.acceleration[0] = float('nan')
            sp.acceleration[1] = float('nan')
            sp.acceleration[2] = float('nan')
            sp.yaw = float('nan')
            sp.yawspeed = float(yawspeed_cmd)
            sp.timestamp = now_us
            self.setpoint_pub.publish(sp)

            final_cmd_msg = TwistStamped()
            final_cmd_msg.header.stamp = self.get_clock().now().to_msg()
            final_cmd_msg.header.frame_id = hold_frame or 'base_link_3d_hold_gnd'
            final_cmd_msg.twist.linear.x = float(max(0.0, v_gnd_sp))
            final_cmd_msg.twist.linear.z = float(-vz_ned_cmd)
            final_cmd_msg.twist.angular.z = float(-yawspeed_cmd)
            self.final_cmd_pub.publish(final_cmd_msg)
            return

        # 大风迎风风标节能悬停迟滞状态机：
        # 当风速 >= airship_weathervane_enter_wind (默认 3.8 m/s) 持续 1.5s 时，切入迎风悬停（空速≈风速，满足 V_a^3 理论最低能耗）；
        # 若正处于两段式 STOL 起飞爬升/降落滑降阶段 (target_ned_z is not None)，头部空速计已在地面顺桨测得强风，
        # 立即切入迎风爬降，彻底消除离地过净空层瞬间先落入 1.5s O 形顺时针盘旋导致的满舵右摆头与前窜。
        if self.airship_wind_energy_opt:
            if not self._airship_weathervane_active:
                self._airship_weathervane_exit_since = None
                self._airship_weathervane_calm_since = None
                if wind_mag >= self.airship_weathervane_enter_wind:
                    if target_ned_z is not None:
                        self._airship_weathervane_active = True
                        self._airship_weathervane_enter_since = None
                        self.get_logger().info(
                            f'🌬️ 强风起降直切【迎风风标爬降】模式 (W={wind_mag:.1f}m/s, 目标 Z={-cz_goal + self.spawn_offset_z:.1f}m)'
                        )
                    elif self._airship_weathervane_enter_since is None:
                        self._airship_weathervane_enter_since = now_mono
                    elif (now_mono - self._airship_weathervane_enter_since) >= 1.5:
                        self._airship_weathervane_active = True
                        self._airship_weathervane_enter_since = None
                        self.get_logger().info(
                            f'🌬️ 检测到强风 (W={wind_mag:.1f}m/s >= {self.airship_weathervane_enter_wind:.1f}m/s)，'
                            f'飞艇切换至【迎风风标节能悬停】模式 (锚点 Z={-cz_goal + self.spawn_offset_z:.1f}m)'
                        )
                else:
                    self._airship_weathervane_enter_since = None
            else:
                self._airship_weathervane_enter_since = None
                if wind_mag <= self.airship_weathervane_exit_wind:
                    if self._airship_weathervane_exit_since is None:
                        self._airship_weathervane_exit_since = now_mono
                    elif (now_mono - self._airship_weathervane_exit_since) >= 8.0:
                        self._airship_weathervane_active = False
                        self._airship_weathervane_exit_since = None
                        self._airship_weathervane_calm_since = None
                        self.get_logger().info(
                            f'🌀 风速回落 (W={wind_mag:.1f}m/s <= {self.airship_weathervane_exit_wind:.1f}m/s)，'
                            f'飞艇恢复{"8字形" if pat == "figure8" else "O形"}定高盘旋待命'
                        )
                else:
                    self._airship_weathervane_exit_since = None
        else:
            self._airship_weathervane_active = False
            self._airship_weathervane_enter_since = None
            self._airship_weathervane_exit_since = None
            self._airship_weathervane_calm_since = None

        if self._airship_weathervane_active and wind_mag > 0.5:
            # 迎风风标节能悬停（Weathervane Station-Keeping）：
            # 物理要点：飞艇为单向无反推 4 推进器，过大的偏航力矩会触发单侧 40% 油门差动推力把低阻飞艇往前推飞！
            # 因此：
            # 1) 机头始终温和迎向来风方向 (atan2(-we, -wn))，±8° 死区内 yawspeed=0 让电机彻底休眠省电；
            # 2) 仅在被风吹到锚点下风侧 (e_parallel > 5m) 需要顶风前推回心时，才叠加小幅蟹行角 (±18°) 修横向偏移；
            # 3) 超前于锚点 (e_parallel <= 5m) 时禁止扭头，零推力借风免费退回锚点；
            # 4) 限制 yawspeed_cmd 幅值，杜绝单侧差动把飞艇推跑。
            yaw_into_wind = math.atan2(-we, -wn)
            ux = math.cos(yaw_into_wind)
            uy = math.sin(yaw_into_wind)
            rx = -uy  # NED 右手法向（迎风轴顺时针 +90°）
            ry = ux

            ex_anchor = cx_base - cur_x
            ey_anchor = cy_base - cur_y
            e_parallel = ex_anchor * ux + ey_anchor * uy  # >0 表示被风吹到锚点下风侧，需温和顶风前推
            e_perp = ex_anchor * rx + ey_anchor * ry      # >0 表示锚点在迎风轴右侧

            if e_parallel > 5.0:
                lat_angle = math.atan2(e_perp, max(45.0, e_parallel + 45.0))
                crab_des = max(-0.32, min(0.32, lat_angle))
            else:
                crab_des = 0.0

            yaw_des = (yaw_into_wind + crab_des + math.pi) % (2.0 * math.pi) - math.pi
            yaw_err = (yaw_des - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi

            # ±8° (0.14 rad) 航向死区 + 温和偏航角速度限幅，防单侧差动推力把飞艇往前推出去
            if abs(yaw_err) <= 0.14:
                yawspeed_cmd = 0.0
            elif abs(yaw_err) <= 0.85:
                yawspeed_cmd = max(-0.18, min(0.18, 0.45 * yaw_err))
            else:
                yawspeed_cmd = max(-0.35, min(0.35, 0.55 * yaw_err))

            # 纵向前推地速指令：下风偏移超过 5m 才温和顶风前推回心，否则零推力/借风免费归位
            if e_parallel > 5.0:
                v_rec_cap = 3.5 if e_parallel > 60.0 else 2.8
                v_fwd_sp = min(v_rec_cap, 0.10 * (e_parallel - 5.0))
            elif e_parallel >= -2.0:
                v_fwd_sp = 0.0
            else:
                v_fwd_sp = max(-1.2, 0.06 * e_parallel)

            # 大角度初始迎风掉头期间（|yaw_err| > 1.0 rad）仅给温和保舵空速（封顶 7.0 m/s，禁止 13 m/s 狂飙）
            if abs(yaw_err) > 1.0:
                if w_along > 0.5:
                    v_fwd_sp = min(7.0, max(v_fwd_sp, w_along + 2.5))
                else:
                    v_fwd_sp = max(v_fwd_sp, 1.2)

            if target_ned_z is None:
                dz_hold = cz_goal - cur_z
                if abs(dz_hold) <= self.airship_hold_z_deadband:
                    vz_ned_cmd = 0.0
                else:
                    dz_excess = dz_hold - math.copysign(self.airship_hold_z_deadband, dz_hold)
                    vz_ned_cmd = max(-0.45, min(0.45, 0.30 * dz_excess))
            else:
                vz_ned_cmd = max(-0.55, min(0.55, 0.45 * (cz_goal - cur_z)))

            offboard_msg = OffboardControlMode()
            offboard_msg.position = False
            offboard_msg.velocity = True
            offboard_msg.acceleration = False
            offboard_msg.attitude = False
            offboard_msg.body_rate = False
            offboard_msg.timestamp = now_us
            self.offboard_mode_pub.publish(offboard_msg)

            sp = TrajectorySetpoint()
            sp.position[0] = float('nan')
            sp.position[1] = float('nan')
            sp.position[2] = float('nan')
            sp.velocity[0] = float(v_fwd_sp * math.cos(cur_yaw))
            sp.velocity[1] = float(v_fwd_sp * math.sin(cur_yaw))
            sp.velocity[2] = float(vz_ned_cmd)
            sp.acceleration[0] = float('nan')
            sp.acceleration[1] = float('nan')
            sp.acceleration[2] = float('nan')
            sp.yaw = float('nan')
            sp.yawspeed = float(yawspeed_cmd)
            sp.timestamp = now_us
            self.setpoint_pub.publish(sp)

            # 发布真实前向指令速度（不再叠减估计风速 w_along，彻底杜绝无空速计时的自激正反馈假风）
            final_cmd_msg = TwistStamped()
            final_cmd_msg.header.stamp = self.get_clock().now().to_msg()
            final_cmd_msg.header.frame_id = 'base_link_3d'
            final_cmd_msg.twist.linear.x = float(max(0.0, v_fwd_sp))
            final_cmd_msg.twist.linear.z = float(-vz_ned_cmd)
            final_cmd_msg.twist.angular.z = float(-yawspeed_cmd)
            self.final_cmd_pub.publish(final_cmd_msg)
            return

        if pat == 'figure8':
            # 8 字形：沿主轴 _airship_loiter_heading 两侧布置两个相切圆环，穿越中心区域时平滑交替绕行
            axis = float(getattr(self, '_airship_loiter_heading', 0.0))
            dist_center = math.hypot(cur_x - cx_base, cur_y - cy_base)
            if dist_center < 0.55 * r_des:
                if not self._airship_fig8_in_center:
                    self._airship_fig8_in_center = True
                    self._airship_fig8_lobe = -self._airship_fig8_lobe
            elif dist_center > 0.85 * r_des:
                self._airship_fig8_in_center = False

            lobe = float(self._airship_fig8_lobe)
            cx_l = cx_base + lobe * r_des * math.cos(axis)
            cy_l = cy_base + lobe * r_des * math.sin(axis)
            spin_dir = 1.0 if lobe > 0 else -1.0  # +1 顺时针, -1 逆时针
        else:
            cx_l, cy_l = cx_base, cy_base
            spin_dir = 1.0  # O 形顺时针盘旋

        dx_l = cur_x - cx_l
        dy_l = cur_y - cy_l
        r_cur = math.hypot(dx_l, dy_l)
        theta = math.atan2(dy_l, dx_l) if r_cur > 1.0 else cur_yaw
        # 切向收敛矢量场：圆外向内收、圆内向外扩、圆上沿切线（远距偏离时加大向心收敛角，防止被风吹远兜大圈）
        radial_gain = 1.65 if r_cur > 1.6 * r_des else 1.0
        yaw_track_des = theta + spin_dir * (math.pi * 0.5 + math.atan2(radial_gain * (r_cur - r_des), r_des))

        # 实时侧风蟹行角补偿（Track-Angle Guidance）：
        # 直接利用当前地速航迹角与机头航向之差 (vel_yaw - cur_yaw) 反向修正机头朝向（限幅 ±35°），
        # 即使风向周期变化或风估计尚未完全收敛，也能让合地速矢量紧贴盘旋圆。
        crab_comp = 0.0
        if cur_spd_xy > 2.0:
            vel_yaw_ned = math.atan2(cur_ve, cur_vn)
            drift_ned = (vel_yaw_ned - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi
            if abs(drift_ned) < 1.35:
                crab_comp = max(-0.62, min(0.62, -0.85 * drift_ned))

        yaw_des = (yaw_track_des + crab_comp + math.pi) % (2.0 * math.pi) - math.pi
        yaw_err = (yaw_des - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi

        # 微风/过渡期盘旋保舵调度：
        # 1) 顺风段确保地速设定值高于当前前向地速与 (w_along + va_min)，防止 PX4 速度环因 vel_sp < v_cur 断油失舵；
        # 2) 远距回心限速在 11.0 m/s 以内，避免高空速立方律能耗飙升。
        va_min = max(4.5, float(self.airship_loiter_min_airspeed))
        v_eff = max(v_loiter, 5.5)
        yaw_kp = 1.35
        if self.airship_wind_energy_opt:
            if w_along > 0.5 or v_fwd_gnd > v_eff + 0.3:
                v_eff = min(13.0, max(v_eff, w_along + va_min, v_fwd_gnd + 0.35 * va_min))
            elif wind_mag > 0.5:
                v_eff = min(10.0, max(v_eff, 5.5 + 0.20 * abs(w_along)))

        yawspeed_cmd = max(-0.85, min(0.85, yaw_kp * yaw_err))
        vz_ned_cmd = max(-0.55, min(0.55, 0.45 * (cz_goal - cur_z)))
        if self.enable_envelope_pressure_control and self._envelope_governor is not None:
            p_dec = self._get_airship_pressure_decision()
            step_dt = 1.0 / max(1.0, float(self.publish_rate))
            vz_enu_reg = self._envelope_governor.regulate_vertical_velocity_enu(
                -vz_ned_cmd, self._airship_prev_vz_enu, step_dt, p_dec
            )
            self._airship_prev_vz_enu = vz_enu_reg
            vz_ned_cmd = -vz_enu_reg

        if r_cur > max(60.0, 1.8 * r_des) and abs(yaw_err) < 0.85:
            v_eff = min(11.0, v_eff + 0.05 * (r_cur - max(60.0, 1.8 * r_des)))
        # 速度矢量方向相对当前机头限幅 ±45°，确保任何大偏航掉头瞬间都不触发 heading_gate=0 断油失舵
        vel_dir = cur_yaw + max(-0.78, min(0.78, yaw_err))

        offboard_msg = OffboardControlMode()
        offboard_msg.position = False
        offboard_msg.velocity = True
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        offboard_msg.timestamp = now_us
        self.offboard_mode_pub.publish(offboard_msg)

        sp = TrajectorySetpoint()
        sp.position[0] = float('nan')
        sp.position[1] = float('nan')
        sp.position[2] = float('nan')
        sp.velocity[0] = float(v_eff * math.cos(vel_dir))
        sp.velocity[1] = float(v_eff * math.sin(vel_dir))
        sp.velocity[2] = float(vz_ned_cmd)
        sp.acceleration[0] = float('nan')
        sp.acceleration[1] = float('nan')
        sp.acceleration[2] = float('nan')
        sp.yaw = float('nan')
        sp.yawspeed = float(yawspeed_cmd)
        sp.timestamp = now_us
        self.setpoint_pub.publish(sp)

        # 发布闭环前向指令速度（硬件空速计可用时风估计器直接融合 TAS，不依赖此字段）
        final_cmd_msg = TwistStamped()
        final_cmd_msg.header.stamp = self.get_clock().now().to_msg()
        final_cmd_msg.header.frame_id = 'base_link_3d'
        final_cmd_msg.twist.linear.x = float(v_eff)
        final_cmd_msg.twist.linear.z = float(-vz_ned_cmd)
        final_cmd_msg.twist.angular.z = float(-yawspeed_cmd)
        self.final_cmd_pub.publish(final_cmd_msg)

    def _publish_idle_hold_setpoint(self):
        """
        空闲状态持续发布 Offboard 保活与驻留设定值（20Hz）：
        - 保证 PX4 始终收到有效 Offboard 信号，杜绝 `[FCU-EVENT] No offboard signal`
        - 允许地面站随时一键切换 OFFBOARD / 一键解锁
        - 到达目标或清除目标后平滑驻留（2D 差速船发零速驻留；3D 载体先沿当前航向平滑滑行减速，待水平速度收敛后再锁存悬停锚点，彻底杜绝惯性滑过到点圈瞬间被旧锚点反向 180° 急拉回弹）
        """
        if self.current_position is None or not bool(self.current_position.xy_valid):
            return

        is_armed = (
            self.vehicle_status is not None
            and int(self.vehicle_status.arming_state) == int(VehicleStatus.ARMING_STATE_ARMED)
        )
        cur_x = float(self.current_position.x)
        cur_y = float(self.current_position.y)
        cur_z = float(self.current_position.z) if bool(self.current_position.z_valid) else 0.0
        cur_yaw = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else 0.0
        vx_ned = float(self.current_position.vx) if math.isfinite(float(self.current_position.vx)) else 0.0
        vy_ned = float(self.current_position.vy) if math.isfinite(float(self.current_position.vy)) else 0.0
        cur_speed_xy = math.hypot(vx_ned, vy_ned)

        now_us = int(self.get_clock().now().nanoseconds / 1000)
        is_2d_rover = (self.vehicle_type in ('usv', 'usv_diff')) or (self.platform_mode == '2d')

        # 仿生飞艇起飞到位或到达目标点后：采用 O 形 / 8 字形抗风定高盘旋待命
        if is_armed and self.vehicle_type == 'bionic_airship' and self._airship_loiter_center is not None:
            self._publish_airship_loiter_setpoint(self._airship_loiter_center)
            return

        # 3D 载体已解锁刚进入空闲时：若仍在前向滑行（> 0.18 m/s）且尚未锁存静止锚点，
        # 使用零水平速度 + 当前高度保持平滑刹停，等速度自然衰减到 <= 0.18 m/s 再锁定实时悬停坐标！
        coasting_decel_3d = (
            is_armed
            and (not is_2d_rover)
            and (self._idle_hold_ned is None)
            and (cur_speed_xy > 0.18)
        )
        if not coasting_decel_3d:
            if (not is_armed) or (self._idle_hold_ned is None):
                hold_z = 0.0 if self.platform_mode == '2d' else cur_z
                self._idle_hold_ned = [cur_x, cur_y, hold_z, cur_yaw]

        offboard_msg = OffboardControlMode()
        if is_2d_rover or coasting_decel_3d:
            offboard_msg.position = False
            offboard_msg.velocity = True
        else:
            offboard_msg.position = True
            offboard_msg.velocity = False
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        offboard_msg.timestamp = now_us
        self.offboard_mode_pub.publish(offboard_msg)

        sp = TrajectorySetpoint()
        if is_2d_rover:
            sp.position[0] = float('nan')
            sp.position[1] = float('nan')
            sp.position[2] = float('nan')
            sp.velocity[0] = 0.0
            sp.velocity[1] = 0.0
            sp.velocity[2] = 0.0
            sp.yaw = float('nan')
            sp.yawspeed = 0.0
        elif coasting_decel_3d:
            sp.position[0] = float('nan')
            sp.position[1] = float('nan')
            sp.position[2] = float('nan')
            sp.velocity[0] = 0.0
            sp.velocity[1] = 0.0
            sp.velocity[2] = 0.0
            sp.yaw = float(cur_yaw)
            sp.yawspeed = 0.0
        else:
            sp.position[0] = float(self._idle_hold_ned[0])
            sp.position[1] = float(self._idle_hold_ned[1])
            sp.position[2] = float(self._idle_hold_ned[2])
            sp.velocity[0] = float('nan')
            sp.velocity[1] = float('nan')
            sp.velocity[2] = float('nan')
            sp.yaw = float(self._idle_hold_ned[3])
            sp.yawspeed = float('nan')

        sp.acceleration[0] = float('nan')
        sp.acceleration[1] = float('nan')
        sp.acceleration[2] = float('nan')
        sp.timestamp = now_us
        self.setpoint_pub.publish(sp)

    def publish_setpoint(self):
        """
        发布目标点到 PX4
        
        将选定的目标点（常规或避障）转换为 PX4 TrajectorySetpoint 格式并发布。
        同时发布 OffboardControlMode 以保持 OFFBOARD 模式。
        """
        # 降落电机保护锁止状态：仅维持空闲零速/当前点保活，严禁执行任何机动或攀升
        if self._protection_locked:
            self.target_active = False
            self._flight_action = None
            self._set_barrel_rolling_state(False, 0)
            self._publish_idle_hold_setpoint()
            return

        # 3D 垂直起飞 / 降落状态机最高优先级（屏蔽 RL 水平策略输出，保证纯 Z 向垂直动作）
        if self._flight_action in ('takeoff', 'land'):
            self._set_barrel_rolling_state(False, 0)
            self._execute_vertical_flight_action()
            return

        # 如果既没有导航目标也没有姿态动作指令，持续发送空闲驻留设定值保活 Offboard
        if (not self.target_active) and (not self._att_cmd_active):
            self._set_barrel_rolling_state(False, 0)
            self._publish_idle_hold_setpoint()
            return

        # 20Hz 实时到达判定：防止高速载具（如 60km/h 飞艇）在 1Hz 反馈间隙穿过目标圈被漏判
        if self.target_active and self._check_and_complete_goal_arrival():
            self._set_barrel_rolling_state(False, 0)
            self._publish_idle_hold_setpoint()
            return

        self._idle_hold_ned = None

        # 姿态动作过期判定
        if self._att_cmd_active and self._att_cmd_end_time is not None:
            try:
                if self.get_clock().now() >= self._att_cmd_end_time:
                    self._att_cmd_active = False
                    self._att_cmd_end_time = None
            except Exception:
                # 保守处理：异常时不让它一直卡住
                self._att_cmd_active = False
                self._att_cmd_end_time = None

        # 选择目标点（避障优先）
        target = None
        if self.target_active:
            target = self.avoidance_position if self.avoidance_active and self.avoidance_position else self.target_position

        # 判断是否使用 RL (v, omega) Offboard 速度模式
        rl_fresh = (
            self.nav_mode == 'rl'
            and self.target_active
            and target is not None
            and (not self._att_cmd_active)
            and self._rl_cmd_msg is not None
            and (time.monotonic() - self._rl_cmd_mono_time) <= self.rl_cmd_timeout
            and self.current_position is not None
        )

        if rl_fresh:
            cur_heading_ned = float(self.current_position.heading) if math.isfinite(float(self.current_position.heading)) else 0.0
            v_fwd = float(self._rl_cmd_msg.twist.linear.x)
            omega_enu = float(self._rl_cmd_msg.twist.angular.z)  # FLU/ENU 左转为正
            rl_frame_id = str(getattr(self._rl_cmd_msg.header, 'frame_id', '') or '').strip()
            is_rl_3d = rl_frame_id in ('base_link_3d', 'base_link_3d_6dof')
            is_rl_6dof = (
                rl_frame_id == 'base_link_3d_6dof'
                and self.platform_mode == '3d'
                and self.setpoint6dof_pub is not None
                and self.vehicle_type not in ('flying_sphere', 'vector_sphere', 'usv', 'usv_diff')
            )

            # 仅做机架物理动作极值边界安全钳位，保留机载 RL 策略对速度/转向/避让制动的原生控制权
            # 28m 户外高速飞艇 (60 km/h = 16.67 m/s) 放开执行层上限，避免把高速 RL 指令截断回 2.5 m/s / 0.40 rad/s
            if self.platform_mode == '3d' and is_rl_3d:
                v_max_exec = 22.0 if self.vehicle_type == 'bionic_airship' else float(self._airframe_spec.v_max)
                w_max_exec = 0.85 if self.vehicle_type == 'bionic_airship' else float(self._airframe_spec.omega_max)
                v_fwd = max(float(self._airframe_spec.v_min), min(v_max_exec, v_fwd))
                omega_enu = max(-w_max_exec, min(w_max_exec, omega_enu))

            yawspeed_ned = -omega_enu                            # FRD/NED 右转为正

            # 单向推进载体（飞艇/海豚/差速船）不允许负前向速度
            if self.is_forward_only_vehicle or self.vehicle_type in ('usv', 'usv_diff'):
                v_fwd = max(0.0, v_fwd)

            # 将前向线速度投影到 NED 水平面
            vn = v_fwd * math.cos(cur_heading_ned)
            ve = v_fwd * math.sin(cur_heading_ned)

            # 3D 载体垂向速度 vd (NED Down)：
            # - 若 RL 策略为真 3D 模型 (base_link_3d / base_link_3d_6dof)，直接透传 RL 输出的 linear.z (ENU Up -> NED Down)
            # - 若为旧 2D 模型兼容模式，回退为目标高度 P 跟踪；2D 差速船 vd=0
            vd = 0.0
            if self.platform_mode == '3d':
                vz_cap = max(float(self.rl_z_max_vel), 3.0) if self.vehicle_type == 'bionic_airship' else float(self.rl_z_max_vel)
                if is_rl_3d:
                    vz_enu = float(self._rl_cmd_msg.twist.linear.z)
                    if math.isfinite(vz_enu):
                        vz_enu = max(-vz_cap, min(vz_cap, vz_enu))
                        vd = -vz_enu
                else:
                    _, z_err = self._calculate_xy_distance_and_z_error()
                    if z_err is not None and math.isfinite(float(z_err)):
                        vd = max(-vz_cap, min(vz_cap, self.rl_z_kp * float(z_err)))

            # 飞艇专属：卫星定位三维地形高度错开避障 + 气囊气压升降速率耦合保护
            if self._is_airship:
                p_dec = self._get_airship_pressure_decision()
                t_dec = self._get_airship_terrain_decision(p_dec.max_safe_climb_speed)
                if t_dec.require_orbit_climb and self.current_position is not None:
                    # 前方障碍过近/过陡，当前囊压安全爬升速率不足以直飞越顶 -> 原地安全盘旋爬高
                    safe_enu_z = self._amsl_to_enu_z(t_dec.min_safe_alt_amsl)
                    if safe_enu_z is not None:
                        target_ned_z = self._enu_z_to_ned_z(safe_enu_z)
                        self._publish_airship_loiter_setpoint(
                            [float(self.current_position.x), float(self.current_position.y), float(target_ned_z)],
                            target_ned_z=float(target_ned_z),
                        )
                        return
                vz_enu_eff = -vd
                if t_dec.active and t_dec.recommended_climb_vz_enu > vz_enu_eff:
                    vz_enu_eff = float(t_dec.recommended_climb_vz_enu)
                # 顺地形节能前飞爬升：自动调度前向速度至最省能气动爬升速度 (既激发艇囊气动升力又避开 V^3 高阻区)
                if t_dec.active and (not t_dec.require_orbit_climb) and t_dec.recommended_max_ground_speed > 0.0:
                    wn_c = float(self.airship_wind_est_y)
                    we_c = float(self.airship_wind_est_x)
                    w_along_c = wn_c * math.cos(cur_heading_ned) + we_c * math.sin(cur_heading_ned)
                    # 顺风时保留最低保舵空速，防止 X 尾翼失速
                    min_steer_gnd = max(float(t_dec.recommended_max_ground_speed), w_along_c + 3.5)
                    v_fwd = min(v_fwd, min_steer_gnd)
                    vn = v_fwd * math.cos(cur_heading_ned)
                    ve = v_fwd * math.sin(cur_heading_ned)
                if self.enable_envelope_pressure_control and self._envelope_governor is not None:
                    step_dt = 1.0 / max(1.0, float(self.publish_rate))
                    vz_enu_eff = self._envelope_governor.regulate_vertical_velocity_enu(
                        vz_enu_eff, self._airship_prev_vz_enu, step_dt, p_dec
                    )
                    self._airship_prev_vz_enu = vz_enu_eff
                    if p_dec.thruster_authority_scale < 0.99:
                        v_fwd *= float(p_dec.thruster_authority_scale)
                        vn = v_fwd * math.cos(cur_heading_ned)
                        ve = v_fwd * math.sin(cur_heading_ned)
                vd = -vz_enu_eff

            now_us = int(self.get_clock().now().nanoseconds / 1000)
            offboard_msg = OffboardControlMode()
            offboard_msg.position = False
            offboard_msg.velocity = True
            offboard_msg.acceleration = False
            offboard_msg.attitude = bool(is_rl_6dof)
            offboard_msg.body_rate = False
            offboard_msg.timestamp = now_us
            self.offboard_mode_pub.publish(offboard_msg)

            sp = TrajectorySetpoint()
            sp.position[0] = float('nan')
            sp.position[1] = float('nan')
            sp.position[2] = float('nan')
            sp.velocity[0] = float(vn)
            sp.velocity[1] = float(ve)
            sp.velocity[2] = float(vd)
            sp.acceleration[0] = float('nan')
            sp.acceleration[1] = float('nan')
            sp.acceleration[2] = float('nan')

            if not is_rl_6dof:
                # PX4 RoverDifferential 与 3D 纯速度/偏航率 RL 载体均使用 yawspeed 直控偏航角速度（yaw=NaN）
                sp.yaw = float('nan')
                sp.yawspeed = float(yawspeed_ned)
                lead_yaw = cur_heading_ned
            else:
                # 6DoF 仿生海豚同时控制侧倾/仰头四元数，提供有界前瞻偏航角配合 yawspeed
                dt = 1.0 / max(1.0, float(self.publish_rate))
                lead_delta = max(-1.15, min(1.15, yawspeed_ned * max(dt * 4.0, 0.25)))
                lead_yaw = (cur_heading_ned + lead_delta + math.pi) % (2.0 * math.pi) - math.pi
                sp.yaw = float(lead_yaw)
                sp.yawspeed = float(yawspeed_ned)

            sp.timestamp = now_us
            self.setpoint_pub.publish(sp)

            # 若为 6DoF 仿生海豚策略，同步发布 TrajectorySetpoint6dof 承载侧身 (bank_roll)、仰头 (pitch_up) 与 360° 翻滚角速度 (roll_rate)
            if is_rl_6dof:
                bank_roll_raw = float(self._rl_cmd_msg.twist.linear.y)   # NaN 表示正在执行连续 360° 翻滚一周
                pitch_up_raw = float(self._rl_cmd_msg.twist.angular.y)   # >0 表示仰头 nose-up (PX4 FRD +theta 亦为抬头!)
                roll_rate_raw = float(self._rl_cmd_msg.twist.angular.x)  # rad/s, FLU/FRD 绕 +X 轴同号

                sp6 = TrajectorySetpoint6dof()
                sp6.timestamp = now_us
                sp6.position[0] = float('nan')
                sp6.position[1] = float('nan')
                sp6.position[2] = float('nan')
                sp6.velocity[0] = float(vn)
                sp6.velocity[1] = float(ve)
                sp6.velocity[2] = float(vd)
                sp6.acceleration[0] = float('nan')
                sp6.acceleration[1] = float('nan')
                sp6.acceleration[2] = float('nan')
                sp6.jerk[0] = float('nan')
                sp6.jerk[1] = float('nan')
                sp6.jerk[2] = float('nan')
                sp6.angular_velocity[0] = float(roll_rate_raw) if math.isfinite(roll_rate_raw) else 0.0
                sp6.angular_velocity[1] = 0.0
                sp6.angular_velocity[2] = float(yawspeed_ned)

                if math.isfinite(bank_roll_raw):
                    self._set_barrel_rolling_state(False, 0)
                    # 坐标系符号严格对齐 PX4 FRD（前 +X、右 +Y、下 +Z）：
                    #   - roll_frd  : 右倾为正 (+X 右手螺旋)，与 RL bank_roll_cmd 同号；
                    #   - pitch_frd : 绕右翼 +Y 右手螺旋正转 (+Z 转向 +X) 即为【仰头 nose-up > 0】，与 RL pitch_up_cmd 同号！
                    bank_frd = max(-0.52, min(0.52, 0.75 * float(bank_roll_raw)))
                    pitch_frd = max(-0.10, min(0.24, 0.60 * float(pitch_up_raw))) if math.isfinite(pitch_up_raw) else 0.0
                    qx, qy, qz, qw = self._rpy_to_quaternion(bank_frd, pitch_frd, float(lead_yaw))
                    sp6.quaternion[0] = qx
                    sp6.quaternion[1] = qy
                    sp6.quaternion[2] = qz
                    sp6.quaternion[3] = qw
                else:
                    # 连续 360° 翻滚一周模式：quaternion 置 NaN，触发 PX4 AirshipAttitudeControl 无符号翻转横滚角速度跟踪
                    roll_dir_now = 1 if (math.isfinite(roll_rate_raw) and roll_rate_raw >= 0.0) else -1
                    self._set_barrel_rolling_state(
                        math.isfinite(roll_rate_raw) and abs(roll_rate_raw) > 0.05,
                        roll_dir_now,
                    )
                    sp6.quaternion[0] = float('nan')
                    sp6.quaternion[1] = float('nan')
                    sp6.quaternion[2] = float('nan')
                    sp6.quaternion[3] = float('nan')
                self.setpoint6dof_pub.publish(sp6)
            else:
                self._set_barrel_rolling_state(False, 0)

            # 发布闭环 final_cmd 供 policy_inference_node 自洽跟踪
            fc_msg = TwistStamped()
            fc_msg.header.stamp = self.get_clock().now().to_msg()
            fc_msg.header.frame_id = 'base_link'
            fc_msg.twist.linear.x = float(v_fwd)
            fc_msg.twist.linear.z = float(-vd)
            fc_msg.twist.angular.z = float(omega_enu)
            self.final_cmd_pub.publish(fc_msg)
            return

        self._set_barrel_rolling_state(False, 0)

        # 姿态动作“叠加”策略：
        # - 有导航目标：继续按导航目标产生位置 setpoint（允许产生位移），同时叠加 roll/pitch（可选 yaw）
        # - 无导航目标：不做“保持当前位置”，仅发布姿态(6DoF quaternion)，位置字段置 NaN
        attitude_enabled = bool((self.use_setpoint_6dof or self._att_cmd_active) and self.platform_mode == '3d')
        attitude_only = bool(self._att_cmd_active and target is None)
        attitude_velocity_mode = bool(
            self._att_cmd_active
            and (target is not None)
            and (self.platform_mode == '3d')
            and attitude_enabled
            and (self.attitude_action_motion_mode == 'attitude_velocity')
        )

        # =====================================================================
        # 发布 OffboardControlMode（必须持续发送以保持 OFFBOARD 模式）
        # =====================================================================
        offboard_msg = OffboardControlMode()
        # 无导航目标且仅姿态动作时：不启用 position 控制，避免“锁在当前位置”
        offboard_msg.position = bool((target is not None) and (not attitude_velocity_mode))
        offboard_msg.velocity = bool(attitude_velocity_mode)
        offboard_msg.acceleration = False
        # 当发布 6DoF（含姿态）setpoint 时，开启 attitude 标志，避免 PX4 侧忽略姿态部分
        offboard_msg.attitude = bool(attitude_enabled)
        offboard_msg.body_rate = False
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_mode_pub.publish(offboard_msg)

        # =====================================================================
        # 姿态动作 + 导航目标：切到 velocity 控制，位移由速度承载（更确定地避免位置控制器覆盖 roll/pitch）
        # =====================================================================
        if attitude_velocity_mode:
            if self.current_position is None:
                return

            # 目标点转 NED
            if self.coordinate_system == 'NED':
                tgt_x = float(target.pose.position.x)
                tgt_y = float(target.pose.position.y)
                tgt_z = float(target.pose.position.z)
            else:
                tgt_x = float(target.pose.position.y)
                tgt_y = float(target.pose.position.x)
                tgt_z = -float(target.pose.position.z)

            cur_x = float(self.current_position.x)
            cur_y = float(self.current_position.y)
            cur_z = float(self.current_position.z)

            dx = tgt_x - cur_x
            dy = tgt_y - cur_y
            dz = tgt_z - cur_z

            xy_dist = math.hypot(dx, dy)
            z_err = abs(dz)
            if self.platform_mode == '2d':
                dz = 0.0
                z_err = 0.0

            dist = math.sqrt(dx * dx + dy * dy + dz * dz)

            # yaw 基准：来自导航目标姿态；姿态动作可选覆盖 yaw
            roll, pitch, yaw = 0.0, 0.0, 0.0
            try:
                roll, pitch, yaw = self._quaternion_to_rpy(target.pose.orientation)
            except Exception:
                yaw = self._quaternion_to_yaw(target.pose.orientation)

            roll = float(self._att_cmd_roll)
            pitch = float(self._att_cmd_pitch)
            if math.isfinite(float(self._att_cmd_yaw)):
                yaw = float(self._att_cmd_yaw)

            if self.coordinate_system != 'NED':
                yaw = math.pi / 2.0 - yaw

            # 到达阈值内：速度置 0
            eff_xy_thr, eff_z_thr = self._effective_reach_thresholds()
            if (xy_dist <= eff_xy_thr) and (self.platform_mode == '2d' or z_err <= eff_z_thr):
                vx = 0.0
                vy = 0.0
                vz = 0.0
            else:
                if dist < 1e-6:
                    vx = 0.0
                    vy = 0.0
                    vz = 0.0
                else:
                    # 幅值随距离增长并限幅
                    speed = min(float(self.max_velocity), max(float(self.attitude_action_min_velocity), 0.8 * dist))

                    # 方向选择：朝目标(to_goal) 或 沿机体前向(body_forward)
                    if self.attitude_action_velocity_direction == 'body_forward':
                        # PX4 Body FRD 中前向为 X；在 NED 中的单位前向向量由 yaw/pitch 决定。
                        # 说明：roll 不影响前向方向；pitch>0(抬头) 会让 NED 的 down 分量为负。
                        fx = math.cos(float(pitch)) * math.cos(float(yaw))
                        fy = math.cos(float(pitch)) * math.sin(float(yaw))
                        fz = -math.sin(float(pitch))
                        vx = speed * fx
                        vy = speed * fy
                        vz = speed * fz
                    else:
                        vx = speed * dx / dist
                        vy = speed * dy / dist
                        vz = speed * dz / dist

            # 发送 TrajectorySetpoint（velocity）
            sp = TrajectorySetpoint()
            sp.position[0] = float('nan')
            sp.position[1] = float('nan')
            sp.position[2] = float('nan')
            sp.velocity[0] = float(vx)
            sp.velocity[1] = float(vy)
            sp.velocity[2] = float(vz)
            sp.acceleration[0] = float('nan')
            sp.acceleration[1] = float('nan')
            sp.acceleration[2] = float('nan')
            sp.yaw = float(yaw)
            sp.yawspeed = float('nan')
            sp.timestamp = int(self.get_clock().now().nanoseconds / 1000)
            self.setpoint_pub.publish(sp)

            # 同时发送 6DoF quaternion（并携带同样的 velocity，便于 PX4 端选择性使用）
            sp6 = TrajectorySetpoint6dof()
            sp6.timestamp = int(self.get_clock().now().nanoseconds / 1000)
            sp6.position[0] = float('nan')
            sp6.position[1] = float('nan')
            sp6.position[2] = float('nan')
            sp6.velocity[0] = float(vx)
            sp6.velocity[1] = float(vy)
            sp6.velocity[2] = float(vz)
            sp6.acceleration[0] = float('nan')
            sp6.acceleration[1] = float('nan')
            sp6.acceleration[2] = float('nan')
            sp6.jerk[0] = float('nan')
            sp6.jerk[1] = float('nan')
            sp6.jerk[2] = float('nan')
            sp6.angular_velocity[0] = float('nan')
            sp6.angular_velocity[1] = float('nan')
            sp6.angular_velocity[2] = float('nan')

            qx, qy, qz, qw = self._rpy_to_quaternion(float(roll), float(pitch), float(yaw))
            sp6.quaternion[0] = qx
            sp6.quaternion[1] = qy
            sp6.quaternion[2] = qz
            sp6.quaternion[3] = qw
            self.setpoint6dof_pub.publish(sp6)
            return

        # =====================================================================
        # 仅姿态动作（无导航目标）：只发布 6DoF quaternion，不发布位置 setpoint
        # =====================================================================
        if attitude_only:
            # 2D 平台不支持 roll/pitch：直接忽略该姿态动作（不产生“定点保持”的副作用）
            if not attitude_enabled:
                self._att_cmd_active = False
                self._att_cmd_end_time = None
                return

            # yaw 基准：优先用当前 heading（可被指令覆盖）
            yaw = 0.0
            try:
                if self.current_position is not None and math.isfinite(float(self.current_position.heading)):
                    yaw = float(self.current_position.heading)
            except Exception:
                yaw = 0.0

            roll = float(self._att_cmd_roll)
            pitch = float(self._att_cmd_pitch)
            if math.isfinite(float(self._att_cmd_yaw)):
                yaw = float(self._att_cmd_yaw)

            # ENU 到 NED 偏航角转换（roll/pitch 不做隐式转换）
            if self.coordinate_system != 'NED':
                yaw = math.pi / 2.0 - yaw

            sp6 = TrajectorySetpoint6dof()
            sp6.timestamp = int(self.get_clock().now().nanoseconds / 1000)

            # 不控制位置：置 NaN
            sp6.position[0] = float('nan')
            sp6.position[1] = float('nan')
            sp6.position[2] = float('nan')

            # 其余量设为 NaN（由 PX4/控制器选择性使用）
            sp6.velocity[0] = float('nan')
            sp6.velocity[1] = float('nan')
            sp6.velocity[2] = float('nan')
            sp6.acceleration[0] = float('nan')
            sp6.acceleration[1] = float('nan')
            sp6.acceleration[2] = float('nan')
            sp6.jerk[0] = float('nan')
            sp6.jerk[1] = float('nan')
            sp6.jerk[2] = float('nan')
            sp6.angular_velocity[0] = float('nan')
            sp6.angular_velocity[1] = float('nan')
            sp6.angular_velocity[2] = float('nan')

            qx, qy, qz, qw = self._rpy_to_quaternion(float(roll), float(pitch), float(yaw))
            sp6.quaternion[0] = qx
            sp6.quaternion[1] = qy
            sp6.quaternion[2] = qz
            sp6.quaternion[3] = qw

            self.setpoint6dof_pub.publish(sp6)
            return

        # =====================================================================
        # 发布 TrajectorySetpoint
        # =====================================================================
        setpoint = TrajectorySetpoint()

        # 坐标转换：ROS 使用 ENU，PX4 使用 NED（扣除自身世界出生点偏移）
        # ENU -> NED: x_ned = y_enu, y_ned = x_enu, z_ned = -z_enu
        if target is not None:
            if self.coordinate_system == 'NED':
                # 如果输入已经是 NED，直接使用（扣除偏移）
                setpoint.position[0] = target.pose.position.x - self.spawn_offset_y  # North
                setpoint.position[1] = target.pose.position.y - self.spawn_offset_x  # East
                setpoint.position[2] = target.pose.position.z + self.spawn_offset_z  # Down
            else:
                # ENU 到 NED 转换（扣除 ENU 出生点偏移）
                tx_enu = float(target.pose.position.x) - self.spawn_offset_x
                ty_enu = float(target.pose.position.y) - self.spawn_offset_y
                tz_enu = float(target.pose.position.z) - self.spawn_offset_z
                setpoint.position[0] = ty_enu   # North = East_enu
                setpoint.position[1] = tx_enu   # East = North_enu
                setpoint.position[2] = -tz_enu  # Down = -Up_enu
        else:
            # 理论上不会到这里：target is None 且 attitude_only 已提前 return
            if self.current_position is None:
                return
            setpoint.position[0] = float(self.current_position.x)
            setpoint.position[1] = float(self.current_position.y)
            setpoint.position[2] = float(self.current_position.z)

        # 2D 平台：不下发高度，强制 z=0
        if self.platform_mode == '2d':
            setpoint.position[2] = 0.0
        elif self._is_airship and target is not None and self.current_position is not None:
            # 飞艇专属 Position 模式：卫星三维地形高度错开 + 囊压耦合高度斜坡（禁止大跨度 Z 跳变伤囊）
            p_dec = self._get_airship_pressure_decision()
            t_dec = self._get_airship_terrain_decision(p_dec.max_safe_climb_speed)
            tgt_enu_z = -float(setpoint.position[2]) + self.spawn_offset_z
            if t_dec.active and t_dec.min_safe_alt_amsl > -1e5:
                floor_enu_z = self._amsl_to_enu_z(t_dec.min_safe_alt_amsl)
                if floor_enu_z is not None:
                    tgt_enu_z = max(tgt_enu_z, floor_enu_z)
                if t_dec.require_orbit_climb and floor_enu_z is not None:
                    target_ned_z = self._enu_z_to_ned_z(floor_enu_z)
                    self._publish_airship_loiter_setpoint(
                        [float(self.current_position.x), float(self.current_position.y), float(target_ned_z)],
                        target_ned_z=float(target_ned_z),
                    )
                    return
            if self.enable_envelope_pressure_control and self._envelope_governor is not None:
                cur_enu_z = self._current_enu_z()
                if cur_enu_z is not None:
                    dt_pos = 1.0 / max(1.0, float(self.publish_rate))
                    self._pos_z_ramp_enu, self._airship_prev_vz_enu = self._envelope_governor.step_position_z_ramp_enu(
                        current_z_enu=cur_enu_z,
                        target_z_enu=tgt_enu_z,
                        ramp_z_enu=self._pos_z_ramp_enu,
                        prev_vz_enu=self._airship_prev_vz_enu,
                        dt=dt_pos,
                        decision=p_dec,
                    )
                    setpoint.position[2] = self._enu_z_to_ned_z(self._pos_z_ramp_enu)
                else:
                    setpoint.position[2] = self._enu_z_to_ned_z(tgt_enu_z)
            else:
                setpoint.position[2] = self._enu_z_to_ned_z(tgt_enu_z)
        
        # 速度设为 NaN（使用位置控制）
        setpoint.velocity[0] = float('nan')
        setpoint.velocity[1] = float('nan')
        setpoint.velocity[2] = float('nan')
        
        # 加速度设为 NaN
        setpoint.acceleration[0] = float('nan')
        setpoint.acceleration[1] = float('nan')
        setpoint.acceleration[2] = float('nan')
        
        # 从四元数计算目标姿态（roll/pitch/yaw）
        # 说明：
        # - 2D 平台：忽略 roll/pitch，仅保留 yaw
        # - 3D 平台：允许 roll/pitch/yaw（是否下发 6DoF 由 use_setpoint_6dof 控制）
        # 默认：来自导航目标姿态；若仅姿态动作则回退为当前 heading
        roll, pitch, yaw = 0.0, 0.0, 0.0
        if target is not None:
            try:
                roll, pitch, yaw = self._quaternion_to_rpy(target.pose.orientation)
            except Exception:
                roll, pitch, yaw = 0.0, 0.0, self._quaternion_to_yaw(target.pose.orientation)
        else:
            try:
                if self.current_position is not None and math.isfinite(float(self.current_position.heading)):
                    yaw = float(self.current_position.heading)
            except Exception:
                yaw = 0.0

        # 姿态动作指令：覆盖 roll/pitch，可选覆盖 yaw
        if self._att_cmd_active and self.platform_mode == '3d':
            roll = float(self._att_cmd_roll)
            pitch = float(self._att_cmd_pitch)
            if math.isfinite(float(self._att_cmd_yaw)):
                yaw = float(self._att_cmd_yaw)

        if self.platform_mode == '2d' or self.vehicle_type in ('flying_sphere', 'vector_sphere'):
            # 2D 平台与飞行球严禁翻滚和俯仰
            roll = 0.0
            pitch = 0.0

        # 当未显式启用目标航向约束 (not enable_yaw) 且无姿态动作覆盖时：
        # 远距离自动对准目标水平方位角（消除全系载具无横向推进器时的锁头漂移），近距离锁定当前航向防止近点打转
        if (not self.enable_yaw) and (not self._att_cmd_active) and (target is not None) and (self.current_position is not None):
            xy_dist, _ = self._calculate_xy_distance_and_z_error()
            xy_thr = float(self._goal_reach_xy_threshold) if self._goal_reach_xy_threshold is not None else float(self.reach_xy_threshold)
            dx_ned = float(setpoint.position[0]) - float(self.current_position.x)
            dy_ned = float(setpoint.position[1]) - float(self.current_position.y)
            if xy_dist is not None and xy_dist >= max(xy_thr, 0.35) and (abs(dx_ned) > 1e-4 or abs(dy_ned) > 1e-4):
                yaw_ned_auto = math.atan2(dy_ned, dx_ned)
                yaw = (math.pi / 2.0 - yaw_ned_auto) if self.coordinate_system != 'NED' else yaw_ned_auto
            elif math.isfinite(float(self.current_position.heading)):
                cur_h = float(self.current_position.heading)
                yaw = (math.pi / 2.0 - cur_h) if self.coordinate_system != 'NED' else cur_h
        
        # ENU 到 NED 偏航角转换
        if self.coordinate_system != 'NED':
            # ENU yaw: 0 = East, 增加逆时针
            # NED yaw: 0 = North, 增加顺时针
            yaw = math.pi / 2.0 - yaw

            # roll/pitch 的 ENU->NED 映射在不同约定下容易出错；这里不做隐式转换。
            # 如需要在 ENU 输入下执行 3D roll/pitch，请在边界层统一坐标系约定。
            if (not self._warned_enu_rpy) and self.platform_mode == '3d' and self.use_setpoint_6dof:
                self.get_logger().warn(
                    'platform_mode=3d 且 use_setpoint_6dof=true，但 coordinate_system=ENU：当前实现仅转换 yaw，未转换 roll/pitch。'
                )
                self._warned_enu_rpy = True
        
        setpoint.yaw = yaw
        setpoint.yawspeed = float('nan')  # 使用偏航角控制
        
        setpoint.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        
        self.setpoint_pub.publish(setpoint)

        # =====================================================================
        # 可选：发布 6DoF setpoint（仅当存在非零 roll/pitch 或显式姿态动作时发布，避免无意义覆盖飞控航向引导）
        # =====================================================================
        has_nonzero_rp = (abs(float(roll)) > 1e-4) or (abs(float(pitch)) > 1e-4)
        if (
            (TrajectorySetpoint6dof is not None)
            and (self.setpoint6dof_pub is not None)
            and (self._att_cmd_active or (self.use_setpoint_6dof and has_nonzero_rp))
            and self.platform_mode == '3d'
        ):
            sp6 = TrajectorySetpoint6dof()
            sp6.timestamp = int(self.get_clock().now().nanoseconds / 1000)

            sp6.position[0] = setpoint.position[0]
            sp6.position[1] = setpoint.position[1]
            sp6.position[2] = setpoint.position[2]

            # 其余量设为 NaN（由 PX4/控制器选择性使用）
            sp6.velocity[0] = float('nan')
            sp6.velocity[1] = float('nan')
            sp6.velocity[2] = float('nan')
            sp6.acceleration[0] = float('nan')
            sp6.acceleration[1] = float('nan')
            sp6.acceleration[2] = float('nan')
            sp6.jerk[0] = float('nan')
            sp6.jerk[1] = float('nan')
            sp6.jerk[2] = float('nan')
            sp6.angular_velocity[0] = float('nan')
            sp6.angular_velocity[1] = float('nan')
            sp6.angular_velocity[2] = float('nan')

            qx, qy, qz, qw = self._rpy_to_quaternion(float(roll), float(pitch), float(yaw))
            sp6.quaternion[0] = qx
            sp6.quaternion[1] = qy
            sp6.quaternion[2] = qz
            sp6.quaternion[3] = qw

            self.setpoint6dof_pub.publish(sp6)

    def _quaternion_to_yaw(self, q) -> float:
        """
        从四元数提取偏航角
        
        Args:
            q: 四元数 (geometry_msgs/Quaternion)
            
        Returns:
            float: 偏航角（弧度）
        """
        # 使用 atan2 计算偏航角
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return yaw

    def get_distance_to_target(self) -> float:
        """
        计算当前位置到目标点的距离
        
        Returns:
            float: 距离（米），如果数据无效返回 -1
        """
        if self.current_position is None or self.target_position is None:
            return -1.0
            
        target = self.avoidance_position if self.avoidance_active else self.target_position
        if target is None:
            return -1.0
        
        # 转换坐标系
        if self.coordinate_system == 'NED':
            dx = (target.pose.position.x - self.spawn_offset_y) - self.current_position.x
            dy = (target.pose.position.y - self.spawn_offset_x) - self.current_position.y
            dz = (target.pose.position.z + self.spawn_offset_z) - self.current_position.z
        else:
            # ENU 输入，当前位置是 NED
            tx_enu = target.pose.position.x - self.spawn_offset_x
            ty_enu = target.pose.position.y - self.spawn_offset_y
            tz_enu = target.pose.position.z - self.spawn_offset_z
            dx = ty_enu - self.current_position.x
            dy = tx_enu - self.current_position.y
            dz = -tz_enu - self.current_position.z
        
        if self.platform_mode == '2d':
            return math.hypot(dx, dy)
        return math.sqrt(dx*dx + dy*dy + dz*dz)

    def is_target_reached(self) -> bool:
        """
        检查是否到达目标点
        
        Returns:
            bool: 是否到达目标点
        """
        if self.target_active and self.current_goal_id is not None:
            return self._is_target_reached()
        distance = self.get_distance_to_target()
        if distance < 0:
            return False
        xy_thr, _ = self._effective_reach_thresholds()
        return distance < xy_thr


def main(args=None):
    """节点主函数"""
    rclpy.init(args=args)
    node = UsvControlPx4Node()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点被用户中断')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
