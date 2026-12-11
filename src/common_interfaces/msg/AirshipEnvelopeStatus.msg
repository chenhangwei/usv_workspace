# AirshipEnvelopeStatus.msg
# 28m 仿生飞艇（bionic_airship）专属气囊气压与升降稳压控制状态消息
# 仅在飞艇机架启用，其他机架不启动相关节点

std_msgs/Header header

# 载具标识符
string usv_id

# ==================== 气囊气压实测与估计 ====================
float32 differential_pressure_pa     # 气囊内外差压 ΔP = P_in - P_atm [Pa]
float32 pressure_rate_pa_s           # 差压变化率 d(ΔP)/dt [Pa/s]
float32 internal_pressure_pa         # 气囊内部绝对气压 [Pa]
float32 ambient_pressure_pa          # 外部环境大气压 [Pa]
float32 envelope_temperature_c       # 囊内气体温度 [°C]

# ==================== 囊压安全状态枚举 ====================
uint8 STATE_UNKNOWN = 0
uint8 STATE_NORMAL = 1               # 囊压处于标称安全带
uint8 STATE_WARN_LOW = 2             # 低压预警（限制下降速度，提前补气）
uint8 STATE_CRIT_LOW = 3             # 危急低压（禁止下降+限推力，防推进器耷拉打坏气囊）
uint8 STATE_WARN_HIGH = 4            # 高压预警（限制爬升速度，提前排气）
uint8 STATE_CRIT_HIGH = 5            # 危急高压（禁止爬升/微降泄压，防涨破气囊）
uint8 STATE_SENSOR_FAULT = 6         # 传感器故障/超龄（保守限速保护）

uint8 pressure_state

# ==================== 升降速率与变化率(加速度)耦合输出 ====================
# 说明：囊压由专用独立压力控制系统自主维持，本系统不输出任何阀门/风机控制指令，
# 仅依据实时压强与压变率动态调节飞艇爬升/下降速度及其变化率 (dvz/dt)。
float32 max_safe_climb_speed         # 当前允许最大爬升速度 [m/s, >=0]
float32 max_safe_descent_speed       # 当前允许最大下降速度 [m/s, >=0]
float32 max_climb_accel              # 当前允许最大爬升速度变化率(加速度) [m/s^2, >=0]
float32 max_descent_accel            # 当前允许最大下降速度变化率(加速度) [m/s^2, >=0]
float32 thruster_authority_scale     # 推进器推力安全缩放系数 [0.0 ~ 1.0]

bool sensor_valid                    # 外部恒压系统实时压强数据是否有效
string status_text                   # 人类可读状态说明
