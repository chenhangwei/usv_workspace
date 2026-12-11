#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
地面站中英文双语资源模块 (zh / en)

支持运行期热切换与 QSettings 持久化记忆。
"""

from typing import Dict, Optional

SUPPORTED_LANGUAGES = ("zh", "en")

_CURRENT_LANG: str = "zh"


def get_language() -> str:
    """获取当前全局界面语言 ('zh' 或 'en')。"""
    return _CURRENT_LANG


def set_language(lang: str) -> str:
    """设置当前全局界面语言 ('zh' 或 'en')。"""
    global _CURRENT_LANG
    _CURRENT_LANG = lang if lang in SUPPORTED_LANGUAGES else "zh"
    return _CURRENT_LANG


def is_english(lang: Optional[str] = None) -> bool:
    return (lang or _CURRENT_LANG) == "en"


def t(zh_text: str, en_text: str, lang: Optional[str] = None) -> str:
    """轻量双语选择：中文模式返回 zh_text，英文模式返回 en_text。"""
    return en_text if is_english(lang) else zh_text

TRANSLATIONS: Dict[str, Dict[str, str]] = {
    "zh": {
        "app_title": "地面站",
        # 菜单栏
        "menu_file": "文件(&F)",
        "menu_view": "弹性视图(&V)",
        "menu_usv": "USV控制(&U)",
        "menu_coord": "坐标系设置",
        "menu_led": "LED设置",
        "menu_sound": "声音设置",
        "menu_sound_vol": "🔊 音量调节",
        "menu_formation": "编队控制(&F)",
        "menu_formation_type": "切换队形",
        "menu_tools": "工具(&T)",
        "menu_settings": "设置(&S)",
        "menu_theme": "主题(&T)",
        "menu_help": "帮助(&H)",
        "menu_language": "🌐 语言选择 (Language)",
        "lang_zh": "🇨🇳 中文 (简体)",
        "lang_en": "🇺🇸 English",
        # 菜单项
        "act_fleet_panel": "☷ 集群与离群控制列表 (弹性窗口)",
        "act_feedback_panel": "📊 实时导航反馈表 (弹性窗口)",
        "act_inspector_panel": "🗂 详情 / 队列 / 编舞 / 日志 (弹性窗口)",
        "act_toggle_chrome": "☰ 显示/隐藏菜单与控制按钮栏 (沉浸模式)",
        "act_fullscreen": "⛶ 切换全屏幕模式",
        "act_exit_fullscreen": "❐ 退出全屏幕模式",
        "act_hide_all": "▾ 一键收起所有弹性面板 (沉浸3D视图)",
        "act_launch_fleet": "🚀 启动 USV 集群",
        "act_area_offset": "设置任务坐标系偏移量",
        "act_led_infection": "LED传染模式",
        "act_sound_random": "🔊 随机自然鸣叫",
        "act_sound_chorus": "🎼 集群和弦齐鸣 (同步)",
        "act_sound_domino": "🌊 多米诺声浪接力",
        "act_sound_spatial": "📡 3D 空间声浪",
        "act_sound_dolphin": "🐬 海豚欢呼 (单次)",
        "act_sound_vol_30": "🔈 30% 柔和",
        "act_sound_vol_60": "🔉 60% 标准",
        "act_sound_vol_100": "🔊 100% 满音量",
        "act_sound_stop": "🔇 全部静音",
        "act_start_formation": "🔱 启动编队模式...",
        "act_stop_formation": "⏹ 停止编队",
        "act_fmt_v": "人字形 (V-Shape)",
        "act_fmt_line": "横排一字形 (Line)",
        "act_fmt_col": "纵列一字形 (Column)",
        "act_fmt_diamond": "菱形 (Diamond)",
        "act_fmt_tri": "三角形 (Triangle)",
        "act_fmt_s": "S形 (S-Shape)",
        "act_fmt_escort": "护卫队形 (Escort)",
        "act_fmt_spacing": "📏 调整编队间距...",
        "act_set_home": "🏠 设置 Home Position",
        "act_geofence": "🚧 电子围栏设置...",
        "act_nav_report": "📊 生成最新航行日志报告 (HTML)",
        "act_theme_dark": "🌙 Dark Mode",
        "act_theme_light": "☀ Light Mode",
        "act_license": "📄 查看许可证",
        "act_privacy": "🔒 隐私说明",
        "act_about": "ℹ 关于",
        # 顶部 HUD 分组与按钮
        "hud_grp_view": "视图面板",
        "hud_grp_flight": "武装与模式",
        "hud_grp_vtol": "3D 起降",
        "hud_grp_mission": "集群任务",
        "hud_btn_fleet": "☷ 集群/离群 ({n})",
        "hud_btn_table": "📊 导航反馈",
        "hud_btn_inspector": "🗂 详情/日志",
        "hud_btn_arm": "🔓 解锁",
        "hud_btn_disarm": "🔒 加锁",
        "hud_btn_stab": "⚖️ STABILIZED",
        "hud_btn_hold": "⚓ HOLD",
        "hud_btn_takeoff": "🛫 起飞",
        "hud_btn_land": "🛬 降落",
        "hud_btn_load": "📂 加载任务",
        "hud_btn_start": "▶ 启动集群任务",
        "hud_btn_stop": "⏹ 停止",
        "hud_btn_report": "📈 航行报告",
        # 悬浮控制胶囊
        "cap_controls_show": "☰ 控制",
        "cap_controls_hide": "✕ 收起",
        "cap_fs_enter": "⛶ 全屏",
        "cap_fs_exit": "❐ 退出",
        # 态势图工具栏
        "plot_3d": "🌐 3D 立体态势",
        "plot_2d": "🗺️ 2D 平面视图",
        "plot_iso": "斜视",
        "plot_top": "俯视XY",
        "plot_xz": "正视XZ",
        "plot_fit": "🔍 全景",
        "plot_goal": "🎯 下发三维目标",
        "plot_symbols": "❖ 状态符号",
        "plot_legend": "❔ 符号图例",
        # 弹性面板与 Tab
        "panel_fleet": "☷ 集群 / 离群列表与控制面板",
        "panel_table": "📊 实时导航反馈表",
        "panel_inspector": "🗂 详情 / 导航 / 队列 / 编舞 / 日志",
        "tab_details": "📋 详情",
        "tab_nav": "🧭 导航",
        "tab_queue": "📋 任务队列",
        "tab_choreo": "🎭 编舞",
        "tab_info": "ℹ 信息",
        "tab_warn": "⚠ 警告",
        "lang_switched_msg": "界面语言已切换为：中文（简体）",
    },
    "en": {
        "app_title": "Ground Station",
        # Menu bar
        "menu_file": "File(&F)",
        "menu_view": "Elastic View(&V)",
        "menu_usv": "USV Control(&U)",
        "menu_coord": "Coordinates",
        "menu_led": "LED",
        "menu_sound": "Sound",
        "menu_sound_vol": "🔊 Volume",
        "menu_formation": "Formation(&F)",
        "menu_formation_type": "Switch Shape",
        "menu_tools": "Tools(&T)",
        "menu_settings": "Settings(&S)",
        "menu_theme": "Theme(&T)",
        "menu_help": "Help(&H)",
        "menu_language": "🌐 Language (语言选择)",
        "lang_zh": "🇨🇳 中文 (简体)",
        "lang_en": "🇺🇸 English",
        # Menu actions
        "act_fleet_panel": "☷ Fleet & Departed List (Floating)",
        "act_feedback_panel": "📊 Live Nav Feedback Table (Floating)",
        "act_inspector_panel": "🗂 Details / Queue / Choreo / Logs (Floating)",
        "act_toggle_chrome": "☰ Show/Hide Menu & Control Bars (Immersive)",
        "act_fullscreen": "⛶ Toggle Fullscreen",
        "act_exit_fullscreen": "❐ Exit Fullscreen",
        "act_hide_all": "▾ Hide All Panels (Pure 3D View)",
        "act_launch_fleet": "🚀 Launch USV Fleet",
        "act_area_offset": "Set Mission Coordinate Offset",
        "act_led_infection": "LED Infection Mode",
        "act_sound_random": "🔊 Ambient Random",
        "act_sound_chorus": "🎼 Swarm Chorus (Synced)",
        "act_sound_domino": "🌊 Domino Sound Wave",
        "act_sound_spatial": "📡 3D Spatial Sound Wave",
        "act_sound_dolphin": "🐬 Dolphin Cheer (Once)",
        "act_sound_vol_30": "🔈 30% Soft",
        "act_sound_vol_60": "🔉 60% Normal",
        "act_sound_vol_100": "🔊 100% Full",
        "act_sound_stop": "🔇 Mute All",
        "act_start_formation": "🔱 Start Formation Mode...",
        "act_stop_formation": "⏹ Stop Formation",
        "act_fmt_v": "V-Shape",
        "act_fmt_line": "Line (Lateral)",
        "act_fmt_col": "Column (Trail)",
        "act_fmt_diamond": "Diamond",
        "act_fmt_tri": "Triangle",
        "act_fmt_s": "S-Shape",
        "act_fmt_escort": "Escort",
        "act_fmt_spacing": "📏 Adjust Formation Spacing...",
        "act_set_home": "🏠 Set Home Position",
        "act_geofence": "🚧 Geofence Settings...",
        "act_nav_report": "📊 Generate Latest Nav Report (HTML)",
        "act_theme_dark": "🌙 Dark Mode",
        "act_theme_light": "☀ Light Mode",
        "act_license": "📄 View License",
        "act_privacy": "🔒 Privacy Notice",
        "act_about": "ℹ About",
        # Top HUD groups & buttons
        "hud_grp_view": "Panels",
        "hud_grp_flight": "Arm & Mode",
        "hud_grp_vtol": "3D VTOL",
        "hud_grp_mission": "Cluster Mission",
        "hud_btn_fleet": "☷ Fleet ({n})",
        "hud_btn_table": "📊 Nav Table",
        "hud_btn_inspector": "🗂 Inspector",
        "hud_btn_arm": "🔓 Arm",
        "hud_btn_disarm": "🔒 Disarm",
        "hud_btn_stab": "⚖️ STABILIZED",
        "hud_btn_hold": "⚓ HOLD",
        "hud_btn_takeoff": "🛫 Takeoff",
        "hud_btn_land": "🛬 Land",
        "hud_btn_load": "📂 Load Task",
        "hud_btn_start": "▶ Start Mission",
        "hud_btn_stop": "⏹ Stop",
        "hud_btn_report": "📈 Nav Report",
        # Floating chrome capsule
        "cap_controls_show": "☰ Controls",
        "cap_controls_hide": "✕ Hide",
        "cap_fs_enter": "⛶ Fullscreen",
        "cap_fs_exit": "❐ Exit",
        # Plot toolbar
        "plot_3d": "🌐 3D View",
        "plot_2d": "🗺️ 2D Map",
        "plot_iso": "Iso",
        "plot_top": "Top XY",
        "plot_xz": "Front XZ",
        "plot_fit": "🔍 Fit",
        "plot_goal": "🎯 Send 3D Goal",
        "plot_symbols": "❖ Symbols",
        "plot_legend": "❔ Legend",
        # Elastic panels & Tabs
        "panel_fleet": "☷ Fleet / Departed & Controls",
        "panel_table": "📊 Live Navigation Feedback",
        "panel_inspector": "🗂 Details / Nav / Queue / Choreo / Logs",
        "tab_details": "📋 Details",
        "tab_nav": "🧭 Navigation",
        "tab_queue": "📋 Queue",
        "tab_choreo": "🎭 Choreo",
        "tab_info": "ℹ Info",
        "tab_warn": "⚠ Warnings",
        "lang_switched_msg": "UI language switched to: English",
    },
}


def tr(key: str, lang: Optional[str] = None, **kwargs) -> str:
    """获取指定语言的字符串，缺失时自动回退中文或 key 本身。"""
    use_lang = lang if lang is not None else _CURRENT_LANG
    norm_lang = use_lang if use_lang in TRANSLATIONS else "zh"
    text = TRANSLATIONS[norm_lang].get(key) or TRANSLATIONS["zh"].get(key) or key
    if kwargs:
        try:
            return text.format(**kwargs)
        except Exception:
            return text
    return text


# 常用固定中 -> 英精确/短语映射表（供控件树批量热切换，保留原中文到 widget 属性以支持无损切回）
PHRASE_ZH_TO_EN: Dict[str, str] = {
    # 弹性面板按钮
    "📌 停靠主窗": "📌 Dock",
    "❐ 独立悬浮": "❐ Float",
    "❐ 独立弹出": "❐ Float",
    "✕ 隐藏": "✕ Hide",
    # 集群/离群控制面板 (groupBox_7)
    "起飞Z:": "Takeoff Z:",
    "降落Z:": "Land Z:",
    "彩虹循环": "Rainbow Cycle",
    "当前没有加载任务": "No Mission Loaded",
    "🛡️ 启用电子围栏保护": "🛡️ Enable Geofence Protection",
    # ChoreographerWidget
    "🤖 LLM 设置": "🤖 LLM Settings",
    "服务地址:": "Server URL:",
    "模型:": "Model:",
    "参演 USV:": "Vehicles:",
    "同步已连接": "Sync Online",
    "📋 计划": "📋 Plan",
    "📝 日志": "📝 Log",
    "🎭 表演描述:": "🎭 Show Description:",
    "圆形": "Circle",
    "椭圆": "Ellipse",
    "五角星": "Star",
    "多边形": "Polygon",
    "8字形": "Figure-8",
    "心形": "Heart",
    "🚀 AI 生成": "🚀 AI Generate",
    "✨ 四幕海空大秀": "✨ 4-Act Air-Sea Show",
    "🛡️ 安全体检": "🛡️ Safety Audit",
    "⏹ 停止": "⏹ Stop",
    "💾 保存 XML": "💾 Save XML",
    "📂 加载到任务": "📂 Load to Mission",
    "➕ 加入队列": "➕ Add to Queue",
    # MissionQueueWidget
    "⏩ 开始": "⏩ Start",
    "⏸ 暂停": "⏸ Pause",
    "⏭ 跳过": "⏭ Skip",
    "⏳ 当前任务已完成，等待确认开始下一个任务": "⏳ Current mission finished, awaiting confirmation for next",
    "✅ 确认开始下一个": "✅ Confirm Next",
    "队列空闲": "Queue Idle",
    # UsvNavigationPanel
    "🚤 速度信息": "🚤 Velocity",
    "地速:": "Ground Speed:",
    "垂直速度:": "Vertical Speed:",
    "总速度:": "Total Speed:",
    "🧭 航向信息": "🧭 Heading",
    "当前航向:": "Current Yaw:",
    "目标航向:": "Target Yaw:",
    "📋 任务信息": "📋 Mission Info",
    "当前 Step:": "Current Step:",
    "目标 X:": "Target X:",
    "目标 Y:": "Target Y:",
    "目标 Z:": "Target Z:",
    "到达阈值(设定):": "Reach Threshold:",
    "📡 导航反馈": "📡 Nav Feedback",
    "距离目标:": "Distance to Goal:",
    "预计时间:": "ETA:",
    "导航状态:": "Nav Status:",
    # UsvInfoPanel
    "📝 基本信息": "📝 Basic Info",
    "📋 模式:": "📋 Mode:",
    "📋 状态:": "📋 Status:",
    "📋 解锁:": "📋 Armed:",
    "📋 位置信息": "📋 Position",
    "📋 电池信息": "📋 Battery",
    "电压:": "Voltage:",
    "电流:": "Current:",
    "温度:": "Temp:",
    "在线时间:": "Uptime:",
    "📋 GPS 信息": "📋 GPS Info",
    "卫星数:": "Satellites:",
    "精度:": "Accuracy:",
    "🎯 Ready 检查": "🎯 Pre-Flight Ready",
    "等待数据…": "Waiting for data…",
    "未接收到预检数据": "No pre-arm telemetry received",
    "传感器状态": "Sensor Status",
    "PreArm 警告": "PreArm Warnings",
    "📋 飞控消息": "📋 FCU Messages",
    # 其余按钮/菜单 Tooltips
    "折叠 / 展开任务进度悬浮卡片": "Collapse / Expand Mission Progress HUD",
    "在『独立悬浮弹性窗口』与『停靠主窗口侧栏』之间切换": "Toggle Floating Window vs. Docked Sidebar",
    "隐藏此弹性面板（不中断后台状态更新，随时可再次弹出）": "Hide Panel (Background Telemetry Continues)",
    "离群3D载体垂直起飞（若手动Z>0则使用手动Z高度，否则使用设定起飞预高度/机型默认预高度）": "Departed 3D Vehicle Vertical Takeoff (Manual Z if >0, else Preset Altitude)",
    "离群3D载体垂直降落并进入电机保护锁止状态（需再次手动Arming解锁）": "Departed 3D Vehicle Vertical Land with Auto Prop-Lock",
    "3D载体（飞行球/海豚/飞艇）垂直起飞：Z升至设定预高度，到位后方可启动路径程序集群动作": "3D Fleet Vertical Takeoff to Preset Altitude Before Mission Start",
    "3D载体（飞行球/海豚/飞艇）垂直降落：Z降至设定降落高度后电机进入保护锁止状态，需手动Arming解锁恢复": "3D Fleet Vertical Landing with Auto Prop-Lock (Re-arm to Recover)",
    "开启后，若USV超出设定矩形范围将自动锁定(HOLD)": "Auto-HOLD When Vehicle Exceeds Geofence Bounds",
    "添加 XML 任务文件": "Add XML Mission File",
    "移除选中任务": "Remove Selected Mission",
    "上移": "Move Up",
    "下移": "Move Down",
    "开始执行任务队列": "Start Mission Queue",
    "暂停/恢复当前任务": "Pause / Resume Current Mission",
    "停止队列执行": "Stop Mission Queue",
    "跳过当前任务": "Skip Current Mission",
    "保存队列": "Save Queue",
    "加载队列": "Load Queue",
    "清除已完成的任务": "Clear Completed Missions",
    "运行中调整编队前后/左右间距": "Adjust Formation Along/Cross/Vertical Spacing Live",
    # Tooltips
    "弹出或隐藏『集群与离群列表及全套控制按钮』弹性窗口 (F2)": "Show/Hide Fleet & Departed Control Panel (F2)",
    "弹出或隐藏『实时导航距离/航向/3D避碰反馈表』弹性窗口 (F3)": "Show/Hide Live Navigation & 3D Avoidance Table (F3)",
    "弹出或隐藏『单机详情、导航、任务队列、编舞与系统日志』弹性窗口 (F4)": "Show/Hide Details, Nav, Queue, Choreo & Logs Panel (F4)",
    "集群一键解锁 (Arm)": "Arm All Cluster Vehicles",
    "集群一键加锁 (Disarm)": "Disarm All Cluster Vehicles",
    "切换集群至 STABILIZED 稳态模式": "Switch Cluster to STABILIZED Mode",
    "切换集群至 HOLD 原地驻留模式": "Switch Cluster to HOLD Mode",
    "3D载体垂直起飞至设定预高度（到位后方可触发路径程序集群动作）": "3D Vehicles Vertical Takeoff to Preset Altitude",
    "3D载体垂直降落至设定降落高度并自动锁桨保护（需再次手动解锁恢复）": "3D Vehicles Vertical Landing with Auto Prop-Lock",
    "加载 XML/JSON 三维或二维集群任务文件": "Load XML/JSON 2D or 3D Cluster Mission File",
    "启动或暂停/恢复当前集群任务": "Start / Pause / Resume Cluster Mission",
    "立即停止当前集群任务 / 编队": "Stop Current Cluster Mission / Formation",
    "分析 ~/usv_logs 最新异构 2D/3D 会话并打开交互式 HTML 报告 (Ctrl+R)": "Analyze Latest ~/usv_logs Session & Open HTML Report (Ctrl+R)",
    "展开或隐藏顶部菜单栏与控制按钮栏 (F1 / Alt+M)": "Show/Hide Top Menu & Control Bars (F1 / Alt+M)",
    "切换全屏幕 / 最大化模式 (F11)": "Toggle Fullscreen / Maximized Mode (F11)",
    "恢复标准 3D 斜视透视角": "Reset to Standard 3D Isometric View",
    "正交俯视水面 (XY)": "Orthographic Top View (XY)",
    "观察东西-高度分层剖面 (XZ)": "East-Altitude Profile View (XZ)",
    "自适应包含所有在线载具与三维航线": "Auto-Fit All Online Vehicles & 3D Routes",
    "直接向选中或指定个体发送 (X, Y, Z, Yaw) 三维导航目标": "Send Direct (X, Y, Z, Yaw) 3D Goal to Vehicle",
    "显示/隐藏载具小锁(解锁/加锁/保护锁)、飞控模式、起降、编队、外设及机架到达阈值圈": "Toggle Vehicle Lock, Mode, VTOL, Formation & Reach-Radius Symbols",
    "展开/收起右上角图形状态符号与机架到达阈值速查图例": "Toggle Top-Right Symbol & Threshold Legend",
    "通过分布式 launch 启动所有 USV 节点": "Launch All USV Nodes via Distributed Launch",
    "配置并启动 Leader-Follower 编队模式": "Configure & Start Leader-Follower Formation",
    "停止当前编队，所有跟随者切换到 HOLD": "Stop Formation & Switch Followers to HOLD",
    "设置 USV 的 Home Position（RTL 返航点）": "Set USV Home Position (RTL Point)",
    "设置矩形活动区域，越界自动HOLD": "Configure Geofence Boundary (Auto-HOLD on Breach)",
    "自动分析 ~/usv_logs 最新会话 (2D/3D) 并打开交互式 HTML 报告": "Analyze Latest ~/usv_logs Session & Open HTML Report",
    "一键生成四幕海空异构立体声光电示范剧目（无需LLM）": "Generate 4-Act Air-Sea Light & Formation Showcase (No LLM)",
    "对当前 XML 执行 3D 碰撞包络、翻滚门控与 LED 协议体检": "Run Offline 3D Collision, Roll-Gate & LED Safety Audit",
    "将当前悬浮窗停靠回主窗口": "Dock Floating Panel into Main Window",
    "将面板拆出为可拖动独立窗口": "Pop Out Panel as Floating Window",
    "隐藏此弹性窗口": "Hide This Panel",
    "启用后，当载具越界时自动切换至 HOLD": "Auto-Switch to HOLD When Vehicle Exits Geofence",
    "点击折叠/展开任务进度 HUD": "Collapse/Expand Mission Progress HUD",
    # Placeholders
    (
        "用自然语言描述你想要的表演...\n\n"
        "示例:\n"
        "• 3艘USV画一个五角星，半径6米，速度0.5，彩虹灯光\n"
        "• 先排成V字形，然后展开成圆形队列，最后一起画8字\n"
        "• usv_01和usv_02画心形，usv_03在中心旋转3圈"
    ): (
        "Describe your desired swarm performance in natural language...\n\n"
        "Examples:\n"
        "• 3 USVs trace a 6m star at 0.5 m/s with rainbow lights\n"
        "• Form a V-shape, morph into a circle, then trace a figure-8\n"
        "• usv_01 & usv_02 trace a heart while usv_03 spins 3 turns at center"
    ),
    # 常见按钮/控件短语（涵盖 FormationDialog 等子弹窗）
    "多编队配置": "Multi-Formation Configuration",
    "请先配置编队": "Configure formation first",
    "请选择至少一个跟随者": "Select at least one follower",
    "领队:": "Leader:",
    "跟随者:": "Followers:",
    "全选": "Select All",
    "取消全选": "Deselect All",
    "队形:": "Shape:",
    "间距设置": "Spacing / 3D Dynamics",
    "前后间距 (m):": "Along Spacing (m):",
    "左右间距 (m):": "Cross Spacing (m):",
    "垂直分层间距 (m):": "Vertical Spacing (m):",
    "平滑变阵时长 (s):": "Morph Duration (s):",
    "公转角速度 (rad/s):": "Orbit Angular Vel (rad/s):",
    "呼吸伸缩振幅 (比例):": "Breathing Amp (ratio):",
    "3D波浪振幅 (m):": "3D Wave Amp (m):",
    "航向演绎:": "Yaw Styling:",
    "高级参数 (全部组共用)": "Advanced Parameters (Shared)",
    "更新频率 (Hz):": "Update Rate (Hz):",
    "领队超时 (s):": "Leader Timeout (s):",
    "跟随者速度 (m/s):": "Follower Speed (m/s):",
    "0 = 使用默认巡航速度": "0 = Use Default Cruise Speed",
    "3D立体编队高度分层差（2D水面船自动忽略）": "Vertical Layer Offset for 3D Vehicles (Ignored by 2D Boats)",
    "✅ 确认启动所有编队": "✅ Start All Formations",
    "+ 添加编队组": "+ Add Group",
    "领队选择": "Leader Selection",
    "领队 USV:": "Leader USV:",
    "💡 领队导航由集群任务控制，编队跟随者将自动排除在集群任务之外": "💡 Leader follows cluster mission; followers are auto-excluded from cluster tasks.",
    "跟随者列表 (拖拽排序)": "Followers (Drag to Reorder)",
    "队形选择": "Formation Shape",
    "队形预览": "Formation Preview",
    "选择跟随者后更新预览": "Select followers to preview",
    "取消": "Cancel",
    "确定": "OK",
    "关闭": "Close",
    "应用": "Apply",
    "重置": "Reset",
}


def translate_text(text: str, lang: Optional[str] = None) -> str:
    """将已知中文短语翻译为英文（或原样返回）。"""
    if not text or not is_english(lang):
        return text
    if text in PHRASE_ZH_TO_EN:
        return PHRASE_ZH_TO_EN[text]
    # 处理动态模式，如 "快速插入 圆形 描述"
    if text.startswith("快速插入 ") and text.endswith(" 描述"):
        shape = text[len("快速插入 "):-len(" 描述")]
        return f"Insert {PHRASE_ZH_TO_EN.get(shape, shape)} template"
    return text


def apply_widget_tree_language(root_widget, lang: Optional[str] = None) -> None:
    """
    递归遍历 Qt 控件树，自动保存每个控件的中文原文到动态属性，
    并根据目标语言 ('zh' / 'en') 无损热切换 text / title / tabText / placeholder / toolTip / QAction。
    """
    from PyQt5.QtWidgets import (
        QAction,
        QCheckBox,
        QGroupBox,
        QLabel,
        QLineEdit,
        QPushButton,
        QRadioButton,
        QTabWidget,
        QTextEdit,
        QWidget,
    )

    use_lang = lang if lang is not None else _CURRENT_LANG

    def _sync_prop(obj, prop_name: str, getter, setter):
        orig = obj.property(prop_name)
        cur = getter()
        if orig is None:
            if cur:
                obj.setProperty(prop_name, cur)
                orig = cur
            else:
                return
        if use_lang == "zh":
            if cur != orig:
                setter(orig)
        else:
            translated = translate_text(str(orig), "en")
            if translated != cur:
                setter(translated)

    def _walk(w):
        if isinstance(w, (QLabel, QPushButton, QCheckBox, QRadioButton)):
            _sync_prop(w, "_i18n_orig_text", w.text, w.setText)
        if isinstance(w, QGroupBox):
            _sync_prop(w, "_i18n_orig_title", w.title, w.setTitle)
        if isinstance(w, (QLineEdit, QTextEdit)):
            _sync_prop(w, "_i18n_orig_ph", w.placeholderText, w.setPlaceholderText)
        if isinstance(w, QTabWidget):
            orig_tabs = w.property("_i18n_orig_tabs")
            if orig_tabs is None:
                orig_tabs = [w.tabText(i) for i in range(w.count())]
                w.setProperty("_i18n_orig_tabs", orig_tabs)
            for i in range(min(w.count(), len(orig_tabs))):
                target = orig_tabs[i] if use_lang == "zh" else translate_text(orig_tabs[i], "en")
                if w.tabText(i) != target:
                    w.setTabText(i, target)
        if hasattr(w, "toolTip") and hasattr(w, "setToolTip"):
            _sync_prop(w, "_i18n_orig_tip", w.toolTip, w.setToolTip)

        for child in w.children():
            if isinstance(child, QWidget):
                _walk(child)

    if root_widget is not None:
        _walk(root_widget)
        for act in root_widget.findChildren(QAction):
            tip = act.toolTip()
            txt = act.text()
            # Qt 默认当未显式设 tooltip 时返回去掉 & 的 text；只在显式独立 tooltip 时翻译
            if tip:
                orig_tip = act.property("_i18n_orig_act_tip")
                if orig_tip is None:
                    # 若当前 tip 等于未翻译前的 text 去掉加速键，跳过保存，交由 text 同步
                    if tip == txt.replace("&", ""):
                        continue
                    act.setProperty("_i18n_orig_act_tip", tip)
                    orig_tip = tip
                if use_lang == "zh":
                    if tip != orig_tip:
                        act.setToolTip(orig_tip)
                else:
                    translated = translate_text(str(orig_tip), "en")
                    if translated != tip:
                        act.setToolTip(translated)
