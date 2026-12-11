# 导航目标消息
# 用于发送导航目标到 USV

string task_name                       # 任务名称 (可选,用于日志记录)
uint32 goal_id                         # 目标唯一ID,用于匹配反馈和结果
geometry_msgs/PoseStamped target_pose  # 目标位置和姿态

# 扩展控制字段
bool enable_yaw                        # 是否启用偏航角控制 (false=忽略yaw, true=根据maneuver_type决定)

# ==================== 导航模式 (Navigation Mode) ====================
# 定义到达目标点后的行为模式
int8 NAV_MODE_ASYNC=0                  # 异步模式: 到达目标点后立即前往下一个目标点，不等待确认
int8 NAV_MODE_SYNC=1                   # 同步模式: 等待到达质量确认(80%到达判断)，超时自动切换异步
int8 NAV_MODE_ROTATE=2                 # 旋转模式: 到达目标点后原地旋转指定圈数
int8 NAV_MODE_TERMINAL=3               # 终止模式: 到达目标点后停止，没有后续任务

int8 nav_mode                          # 当前航点的导航模式
float32 sync_timeout                   # 同步模式超时时间(秒)，超时后自动切换为异步
float32 arrival_quality_threshold      # 到达质量阈值(0.0-1.0)，默认0.8表示80%

# ==================== 特殊机动 (Maneuver) 定义 ====================
int8 MANEUVER_TYPE_NONE=0              # 默认: 普通导航(GOTO)
int8 MANEUVER_TYPE_ROTATE=1            # 原地偏航旋转模式
int8 MANEUVER_TYPE_ROLL=2              # 巡航横滚(翻滚一周)模式: maneuver_param >0 为 roll正(右滚一周), <0 为 roll负(左滚一周)

int8 maneuver_type                     # 机动类型
float32 maneuver_param                 # 机动参数: ROTATE 时表示偏航圈数; ROLL 时表示横滚圈数与正负方向(默认 +1.0 / -1.0)
float32 maneuver_trigger_progress      # 机动触发航段进度 [0.0, 1.0]: 0.5(推荐默认)=航段正中间50%处且航向对正后触发; <0 表示走机载默认(0.5)
float32 maneuver_trigger_after_m       # 机动触发离开起点距离(米): >0 时优先按距离触发，<=0 时按 maneuver_trigger_progress 比例触发

float32 timeout                        # 超时时间(秒)

# 到达判定阈值（可选）：
# - reach_xy_threshold：水平距离阈值(米)
# - reach_z_threshold：高度误差阈值(米)
# 约定：<=0 表示不指定，由 USV 使用本地默认参数。
float32 reach_xy_threshold
float32 reach_z_threshold

# ==================== 全球经纬高航点扩展 (QGC 式定点飞行，可选) ====================
# 当 use_global_position=true 时，飞艇按 (target_lat, target_lon, target_alt_amsl) 结合自身 EKF 原点精确转换
bool use_global_position               # 是否使用 WGS84 经纬高目标
float64 target_lat                     # 目标纬度 [deg]
float64 target_lon                     # 目标经度 [deg]
float32 target_alt_amsl                # 目标海拔高度 AMSL [m]
bool enable_terrain_avoidance          # 是否启用飞艇三维地形/铁塔高度避障（仅飞艇机架生效）

builtin_interfaces/Time timestamp      # 发送时间戳
