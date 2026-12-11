#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Implementation of main gui app.
#
# Author: chenhangwei
# Date: 2026-01-26
"""
Ground Station主窗口应用
重构后的版本,使用模块化设计
"""
from http.client import UNAVAILABLE_FOR_LEGAL_REASONS
import sys
import threading
import os
import math
import yaml
import logging
import subprocess
from logging.handlers import RotatingFileHandler

import rclpy
from rclpy.parameter import Parameter
from PyQt5.QtCore import QEvent, QProcess, QTimer, Qt, QSettings, QPropertyAnimation, QEasingCurve, pyqtSignal
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QAbstractItemView, QMessageBox, QAction, QDialog, QMenu,
    QTabWidget, QWidget, QVBoxLayout, QHBoxLayout, QTableWidget, QTableWidgetItem, 
    QHeaderView, QProgressBar, QFrame, QLabel, QActionGroup, QInputDialog,
    QPushButton, QSplitter, QShortcut
)
from PyQt5.QtGui import QFont, QColor, QLinearGradient, QGradient, QPalette, QBrush, QKeySequence
from PyQt5.QtWidgets import QGraphicsOpacityEffect, QGraphicsDropShadowEffect
from gs_gui.ros_signal import ROSSignal
from gs_gui.ground_station_node import GroundStationNode
from gs_gui.i18n import SUPPORTED_LANGUAGES, apply_widget_tree_language, set_language, t, tr
from gs_gui.ui import Ui_MainWindow

# 导入新创建的模块
from gs_gui.table_manager import TableManager
from gs_gui.usv_commands import USVCommandHandler
from gs_gui.cluster_task_manager import ClusterTaskManager
from gs_gui.usv_list_manager import USVListManager
from gs_gui.state_handler import StateHandler
from gs_gui.ui_utils import UIUtils
from gs_gui.area_offset_dialog import AreaOffsetDialog
from gs_gui.usv_info_panel import UsvInfoPanel
from gs_gui.usv_navigation_panel import UsvNavigationPanel
from gs_gui.style_manager import StyleManager
from gs_gui.geofence_manager import GeofenceManager
from gs_gui.geofence_dialog import GeofenceDialog
from gs_gui.nav_settings_dialog import NavSettingsDialog
from gs_gui.velocity_settings_dialog import VelocitySettingsDialog
# 使用性能优化版本的集群启动器（异步检测 + 并行 ping）
from gs_gui.usv_fleet_launcher_optimized import UsvFleetLauncher
from gs_gui.mission_queue_manager import MissionQueueManager
from gs_gui.mission_queue_widget import MissionQueueWidget
from gs_gui.choreographer_widget import ChoreographerWidget
from gs_gui.airship_waypoint_widget import AirshipWaypointWidget


class ElasticPanelWindow(QDialog):
    """弹性面板窗口：支持独立悬浮弹出、一键停靠到主界面分栏、需要时弹出、不需要时隐藏。"""

    visibility_changed = pyqtSignal(str, bool)

    def __init__(self, panel_key: str, title: str, content_widget: QWidget,
                 dock_splitter: QSplitter, dock_index: int = -1,
                 default_size=(540, 720), parent=None):
        super().__init__(
            parent,
            Qt.Window | Qt.WindowTitleHint | Qt.WindowSystemMenuHint
            | Qt.WindowMinMaxButtonsHint | Qt.WindowCloseButtonHint
        )
        self.panel_key = panel_key
        self.panel_title = title
        self.content_widget = content_widget
        self.dock_splitter = dock_splitter
        self.dock_index = dock_index
        self._is_docked = False
        self._saved_float_geometry = None

        self.setWindowTitle(title)
        self.resize(*default_size)

        # 承载容器（可在悬浮窗与主界面 Splitter 之间无损迁移）
        self.container = QFrame()
        self.container.setObjectName(f"elasticContainer_{panel_key}")
        c_layout = QVBoxLayout(self.container)
        c_layout.setContentsMargins(4, 4, 4, 4)
        c_layout.setSpacing(4)

        # 弹性面板顶部控制条
        self.header_bar = QFrame()
        self.header_bar.setObjectName("elasticHeaderBar")
        self.header_bar.setFixedHeight(32)
        h_layout = QHBoxLayout(self.header_bar)
        h_layout.setContentsMargins(8, 2, 6, 2)
        h_layout.setSpacing(6)

        self.title_label = QLabel(title)
        self.title_label.setStyleSheet("font-weight: bold; font-size: 10pt;")
        h_layout.addWidget(self.title_label)
        h_layout.addStretch(1)

        self.btn_dock_toggle = QPushButton("📌 停靠主窗")
        self.btn_dock_toggle.setToolTip("在『独立悬浮弹性窗口』与『停靠主窗口侧栏』之间切换")
        self.btn_dock_toggle.setFixedHeight(24)
        self.btn_dock_toggle.clicked.connect(self.toggle_dock_mode)
        h_layout.addWidget(self.btn_dock_toggle)

        self.btn_hide = QPushButton("✕ 隐藏")
        self.btn_hide.setToolTip("隐藏此弹性面板（不中断后台状态更新，随时可再次弹出）")
        self.btn_hide.setFixedHeight(24)
        self.btn_hide.clicked.connect(self.hide_panel)
        h_layout.addWidget(self.btn_hide)

        c_layout.addWidget(self.header_bar)

        if self.content_widget.parent() is not None:
            self.content_widget.setParent(None)
        self.content_widget.show()
        c_layout.addWidget(self.content_widget, 1)

        dlg_layout = QVBoxLayout(self)
        dlg_layout.setContentsMargins(0, 0, 0, 0)
        dlg_layout.addWidget(self.container)

        self.set_theme('modern_dark')

    @property
    def is_panel_open(self) -> bool:
        if self._is_docked:
            return self.container.isVisible()
        return self.isVisible()

    def popup_panel(self):
        """弹出或显示弹性面板"""
        if self._is_docked:
            self.container.show()
        else:
            if self._saved_float_geometry is not None:
                self.restoreGeometry(self._saved_float_geometry)
            elif self.parentWidget() is not None:
                parent_geo = self.parentWidget().frameGeometry()
                if self.panel_key == 'fleet':
                    self.move(parent_geo.left() + 24, parent_geo.top() + 86)
                elif self.panel_key == 'feedback_table':
                    self.move(
                        parent_geo.center().x() - self.width() // 2,
                        max(parent_geo.top() + 80, parent_geo.bottom() - self.height() - 32),
                    )
                else:
                    self.move(
                        max(parent_geo.left() + 40, parent_geo.right() - self.width() - 24),
                        parent_geo.top() + 86,
                    )
            self.show()
            self.raise_()
            self.activateWindow()
        self.visibility_changed.emit(self.panel_key, True)

    def hide_panel(self):
        """隐藏弹性面板（保留所有内部控件与状态）"""
        if self._is_docked:
            self.container.hide()
        else:
            self._saved_float_geometry = self.saveGeometry()
            self.hide()
        self.visibility_changed.emit(self.panel_key, False)

    def set_panel_visible(self, visible: bool):
        if visible:
            self.popup_panel()
        else:
            self.hide_panel()

    def toggle_panel(self):
        self.set_panel_visible(not self.is_panel_open)

    def toggle_dock_mode(self):
        """在独立悬浮弹窗与停靠主窗口分栏之间弹性切换"""
        if not self._is_docked:
            self._saved_float_geometry = self.saveGeometry()
            self.hide()
            self._is_docked = True
            self.btn_dock_toggle.setText("❐ 独立弹出")
            if self.dock_index >= 0:
                self.dock_splitter.insertWidget(self.dock_index, self.container)
            else:
                self.dock_splitter.addWidget(self.container)
            self.container.show()
            self.visibility_changed.emit(self.panel_key, True)
        else:
            self.container.hide()
            self.container.setParent(None)
            self.layout().addWidget(self.container)
            self.container.show()
            self._is_docked = False
            self.btn_dock_toggle.setText("📌 停靠主窗")
            if self._saved_float_geometry is not None:
                self.restoreGeometry(self._saved_float_geometry)
            self.show()
            self.raise_()
            self.activateWindow()
            self.visibility_changed.emit(self.panel_key, True)

    def set_theme(self, theme_name: str):
        is_dark = (theme_name != 'light')
        if is_dark:
            self.container.setStyleSheet("""
                QFrame[objectName^="elasticContainer_"] {
                    background-color: #161b22;
                    border: 1px solid #2b4c6f;
                    border-radius: 5px;
                }
                QFrame#elasticHeaderBar {
                    background-color: #0d1b2a;
                    border-bottom: 1px solid #00b4d8;
                    border-top-left-radius: 4px;
                    border-top-right-radius: 4px;
                }
                QFrame#elasticHeaderBar QLabel {
                    color: #00f2ff;
                }
                QFrame#elasticHeaderBar QPushButton {
                    background-color: #1b2838;
                    color: #ffffff;
                    border: 1px solid #355270;
                    border-radius: 4px;
                    padding: 1px 8px;
                    font-size: 10pt;
                }
                QFrame#elasticHeaderBar QPushButton:hover {
                    border-color: #00f2ff;
                    color: #ffffff;
                }
            """)
        else:
            self.container.setStyleSheet("""
                QFrame[objectName^="elasticContainer_"] {
                    background-color: #ffffff;
                    border: 1px solid #b8cfe5;
                    border-radius: 5px;
                }
                QFrame#elasticHeaderBar {
                    background-color: #eaf3fc;
                    border-bottom: 1px solid #0078d7;
                    border-top-left-radius: 4px;
                    border-top-right-radius: 4px;
                }
                QFrame#elasticHeaderBar QLabel {
                    color: #005a9e;
                }
                QFrame#elasticHeaderBar QPushButton {
                    background-color: #ffffff;
                    color: #203850;
                    border: 1px solid #b0c4de;
                    border-radius: 4px;
                    padding: 1px 8px;
                    font-size: 10pt;
                }
                QFrame#elasticHeaderBar QPushButton:hover {
                    border-color: #0078d7;
                    color: #0078d7;
                }
            """)

    def closeEvent(self, event):
        """拦截窗口关闭为隐藏，防止销毁底层列表/操作控件"""
        self._saved_float_geometry = self.saveGeometry()
        event.ignore()
        self.hide()
        self.visibility_changed.emit(self.panel_key, False)


class MainWindow(QMainWindow):
    """主窗口类"""
    
    def __init__(self, ros_signal):
        super().__init__()
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        self.setWindowTitle("地面站")
        
        # 恢复窗口大小和位置（Wayland/WSLg 下清除残留的 Maximized 标志，防止 Weston xdg_surface error 4）
        self.settings = QSettings("USV_Team", "GroundStation")
        saved_lang = str(self.settings.value("language", "zh") or "zh").lower()
        self.current_lang = set_language(saved_lang)
        geometry = self.settings.value("geometry")
        if geometry:
            self.restoreGeometry(geometry)
            if os.environ.get("WAYLAND_DISPLAY") or "wayland" in (QApplication.platformName() or "").lower():
                if self.windowState() & (Qt.WindowMaximized | Qt.WindowFullScreen):
                    self.setWindowState(Qt.WindowNoState)
        else:
            self.resize(1380, 840)
            self.setGeometry(80, 60, 1380, 840)

        # 更新按钮文本以匹配新的彩虹循环行为
        try:
            self.ui.led1_pushButton.setText("彩虹循环")
        except Exception:
            pass
        
        # 设置离群目标点输入框允许负数（默认最小值为0，改为-9999）
        try:
            self.ui.set_departed_x_doubleSpinBox.setMinimum(-9999.0)
            self.ui.set_departed_x_doubleSpinBox.setMaximum(9999.0)
            self.ui.set_departed_y_doubleSpinBox.setMinimum(-9999.0)
            self.ui.set_departed_y_doubleSpinBox.setMaximum(9999.0)
            self.ui.set_departed_z_doubleSpinBox.setMinimum(-9999.0)
            self.ui.set_departed_z_doubleSpinBox.setMaximum(9999.0)
        except Exception:
            pass
        
        self.ros_signal = ros_signal
        
        # 优雅关闭标志：避免重复发送关闭命令
        self._shutdown_commands_sent = False
        
        # 初始化样式管理器并加载现代化主题
        self.style_manager = StyleManager(self)
        self.style_manager.load_theme('modern_dark')
        
        # 设置全局字体大小（统一所有文字、符号及菜单为 10pt）
        # 必须在 StyleManager 之后设置，以避免被主题覆盖
        from PyQt5.QtGui import QFont
        app_font = QFont()
        app_font.setPointSize(10)
        QApplication.instance().setFont(app_font)
        if hasattr(self.ui, 'menubar'):
            self.ui.menubar.setFont(app_font)
        
        # 初始化UI工具
        self.ui_utils = UIUtils(self.ui, self)

        # 初始化额外菜单
        self._init_custom_menu()
        
        # 初始化消息框右键菜单
        self._init_text_edit_context_menus()
        
        # 初始化表格管理器
        self.table_manager = TableManager(
            self.ui.cluster_tableView,
            self.ui.departed_tableView
        )

        # 导航反馈进度条高亮配置
        self.NAV_HIGHLIGHT_DURATION_MS = 3000
        # 颜色可根据主题调整；使用浅橙->暖橙渐变作为默认（提高不透明度以增强可见性）
        self.NAV_HIGHLIGHT_START = QColor(255, 220, 100, 230)
        self.NAV_HIGHLIGHT_END = QColor(255, 120, 0, 220)

        # 导航反馈进度条高亮状态映射：usv_id -> {'anim': QPropertyAnimation, 'overlay': QWidget}
        self._nav_feedback_highlight = {}
        
        # 设置表格为单行选择模式
        self.ui.cluster_tableView.setSelectionMode(QAbstractItemView.SingleSelection)
        self.ui.departed_tableView.setSelectionMode(QAbstractItemView.SingleSelection)
        
        # 设置表格为行选择模式
        self.ui.cluster_tableView.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.ui.departed_tableView.setSelectionBehavior(QAbstractItemView.SelectRows)
        
        # 设置表格为只读
        self.ui.cluster_tableView.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.ui.departed_tableView.setEditTriggers(QAbstractItemView.NoEditTriggers)
        
        # 初始化USV列表管理器
        self.list_manager = USVListManager(self.ui_utils.append_info)

        # 初始化右侧侧边栏综合选项卡（合并详情、导航、反馈、日志）
        # 注意：这需要用到 list_manager 初始化 2D 绘图窗口
        self._init_side_tab_panel()
        
        # 初始化状态处理器（传入信息面板和导航面板更新回调）
        self.state_handler = StateHandler(
            self.table_manager,
            self.list_manager,
            self.ui_utils.append_warning,
            self._refresh_selected_usv_info,  # 传入USV信息面板更新回调
            self._refresh_selected_usv_navigation  # 传入USV导航面板更新回调
        )
        
        # 初始化命令处理器
        self.command_handler = USVCommandHandler(
            self.ros_signal,
            self.ui_utils.append_info
        )
        
        # 初始化集群任务管理器
        self.task_manager = ClusterTaskManager(
            self.ros_signal,
            self.ui_utils.append_info,
            self.ui_utils.append_warning,
            self
        )
        
        # 初始化多任务队列管理器
        self.mission_queue_manager = MissionQueueManager(
            self.ros_signal,
            self.task_manager,
            self.ui_utils.append_info,
            self.ui_utils.append_warning
        )
        # 设置任务切换时的预览路径更新回调
        self.mission_queue_manager.set_preview_callback(self.update_plot_preview)

        # 初始化多任务队列 GUI 并添加到侧边栏选项卡
        self.mission_queue_widget = MissionQueueWidget(self.mission_queue_manager)
        self.mission_queue_widget.task_selected.connect(self.update_plot_preview)
        self.right_tab_widget.addTab(self.mission_queue_widget, "📋 任务队列")

        # 初始化表演编排组件
        self.choreographer_widget = ChoreographerWidget(
            task_manager=self.task_manager,
            list_manager=self.list_manager,
        )
        self.choreographer_widget.status_message.connect(self.ui_utils.append_info)
        self.right_tab_widget.addTab(self.choreographer_widget, "🎭 编舞")

        # 初始化飞艇专属 QGC 经纬高定点航点规划与离线三维地形管理面板
        self.airship_waypoint_widget = AirshipWaypointWidget(
            get_usv_list_func=lambda: self.list_manager.usv_online_list,
            send_global_goal_func=self._dispatch_airship_global_waypoint,
            stop_vehicle_func=lambda uid: self.ros_signal.hold_command.emit([uid]),
            arm_vehicle_func=lambda uid: self.ros_signal.arm_command.emit([uid]),
            takeoff_vehicle_func=lambda uid, alt: self.ros_signal.takeoff_command.emit({'usv_ids': [uid], 'altitude': float(alt)}),
        )
        self.airship_waypoint_widget.status_message.connect(self.ui_utils.append_info)
        self.airship_waypoint_widget.terrain_overlay_changed.connect(self._on_airship_terrain_overlay_toggled)
        self.airship_waypoint_widget.preview_waypoints_changed.connect(self._on_airship_qgc_preview_changed)
        self.right_tab_widget.addTab(self.airship_waypoint_widget, "🎈 飞艇航点")

        # 初始化电子围栏管理器
        self.geofence_manager = GeofenceManager(
            self.ros_signal,
            self.ui_utils.append_warning  # 使用warning通道输出围栏警告
        )
        
        # 初始化初始化界面控件
        self._init_task_status_label()
        self._init_geofence_checkbox()
        
        # 连接ROS信号
        self._connect_ros_signals()
        
        # 连接UI按钮信号
        self._connect_ui_signals()
        
        # 连接任务进度与列表计数到顶部 3D HUD 状态条
        self.ros_signal.receive_state_list.connect(self._update_hud_fleet_badges)

        # 在初始化最后刷新表格表头
        self.table_manager.refresh_table_header()
        self._update_hud_fleet_badges()
    
    def _init_task_status_label(self):
        """初始化集群任务状态标签"""
        # 创建标签
        self.cluster_status_label = QLabel("当前没有加载任务")
        self.cluster_status_label.setAlignment(Qt.AlignCenter)
        self.cluster_status_label.setMinimumHeight(30)
        
        # 初始样式（根据主题）
        self._update_cluster_status_style(self.style_manager.current_theme)
        
        # 将标签插入到verticalLayout_5的最上方 (集群控制区域)
        # verticalLayout_5 是右侧面板中"集群控制"GroupBox的布局
        self.ui.verticalLayout_5.insertWidget(0, self.cluster_status_label)
        
        # 将更新回调函数传递给Task Manager
        if hasattr(self, 'task_manager'):
            self.task_manager.set_update_status_callback(self.update_cluster_status)
            self.task_manager.set_task_loaded_callback(self.update_plot_preview)

    def _init_geofence_checkbox(self):
        """初始化电子围栏复选框到主界面"""
        from PyQt5.QtWidgets import QCheckBox
        self.geofence_checkbox = QCheckBox("🛡️ 启用电子围栏保护")
        self.geofence_checkbox.setToolTip("开启后，若USV超出设定矩形范围将自动锁定(HOLD)")
        self._update_geofence_checkbox_style(self.style_manager.current_theme)
        
        # 插入到集群控制区域 (在状态标签下面)
        self.ui.verticalLayout_5.insertWidget(1, self.geofence_checkbox)
        
        # 连接信号
        self.geofence_checkbox.clicked.connect(self._on_geofence_checkbox_toggled)

    def _on_geofence_checkbox_toggled(self, checked):
        """主界面复选框切换处理"""
        # 更新管理器
        if hasattr(self, 'geofence_manager'):
            self.geofence_manager.set_enabled(checked)
        # 同步菜单
        if hasattr(self, 'action_geofence_toggle'):
            self.action_geofence_toggle.blockSignals(True)
            self.action_geofence_toggle.setChecked(checked)
            self.action_geofence_toggle.blockSignals(False)

    def update_plot_preview(self, task_data):
        """当任务加载后，更新 3D/2D 主界面的预览路径"""
        # 保存当前任务数据，以便在修改坐标原点时重新计算
        self.current_task_data = task_data

        # 3D 反馈画布现为主界面常驻视图，直接更新三维路径
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
            offset_x = 0.0
            offset_y = 0.0
            offset_z = 0.0
            offset_angle = 0.0
            if hasattr(self, 'current_area_offset') and self.current_area_offset:
                offset_x = float(self.current_area_offset.get('x', 0.0))
                offset_y = float(self.current_area_offset.get('y', 0.0))
                offset_z = float(self.current_area_offset.get('z', 0.0))
                offset_angle = float(self.current_area_offset.get('angle', 0.0))

            self.usv_plot_window.set_preview_path(
                task_data, offset=(offset_x, offset_y, offset_z), angle=offset_angle
            )
            self.usv_plot_window.draw_area_center_marker(offset_x, offset_y)
        self._sync_hud_task_buttons()

    def update_cluster_status(self, text, style_sheet=None):
        """更新集群任务状态标签及主界面 HUD 状态"""
        if hasattr(self, 'cluster_status_label'):
            self.cluster_status_label.setText(text)
            if style_sheet:
                self.cluster_status_label.setStyleSheet(style_sheet)
        if hasattr(self, 'hud_status_hint_label'):
            self.hud_status_hint_label.setText(text)
        self._sync_hud_task_buttons()
    
    def _connect_ros_signals(self):
        """连接ROS信号到处理函数"""
        # 状态更新信号
        self.ros_signal.receive_state_list.connect(self.state_handler.receive_state_callback)
        # 连接电子围栏检查
        if hasattr(self, 'geofence_manager'):
            self.ros_signal.receive_state_list.connect(self.geofence_manager.check_usv_states)

        # 连接 Area Center 更新信号
        if hasattr(self.ros_signal, 'update_area_center'):
            self.ros_signal.update_area_center.connect(self.on_area_center_updated)
            
        # 集群任务进度信号
        self.ros_signal.cluster_progress_update.connect(self._handle_cluster_progress_update)
        
        # 导航状态更新信号
        self.ros_signal.nav_status_update.connect(self.state_handler.update_nav_status)
        # 导航状态更新时，如果是 "已停止"，从反馈表格中移除该 USV
        self.ros_signal.nav_status_update.connect(self._handle_nav_status_for_feedback_table)
        
        # 导航反馈信号（连接到 StateHandler 进行缓存）
        self.ros_signal.navigation_feedback.connect(self.state_handler.update_navigation_feedback)
        
        # 导航反馈信号（连接到主窗口进行日志显示）
        self.ros_signal.navigation_feedback.connect(self.handle_navigation_feedback)
        
        # 编队状态更新信号
        self.ros_signal.formation_status_update.connect(self._handle_formation_status_update)

        # 飞艇 QGC 连续航点推进信号与在线飞艇列表同步
        if hasattr(self, 'airship_waypoint_widget'):
            self.ros_signal.navigation_result.connect(self.airship_waypoint_widget.on_navigation_result)
            self.ros_signal.receive_state_list.connect(lambda _lst: self.airship_waypoint_widget.refresh_airship_list())

    def on_area_center_updated(self, offset_dict):
        """处理 Area Center 更新信号"""
        self.current_area_offset = offset_dict
        # 实时刷新 Plot Window 的 Area Center 标记
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
            offset_x = float(offset_dict.get('x', 0.0))
            offset_y = float(offset_dict.get('y', 0.0))
            offset_z = float(offset_dict.get('z', 0.0))
            # 获取偏转角度, 默认0
            offset_angle = float(offset_dict.get('angle', 0.0))

            # 传递角度给 plot window 绘制中心点
            self.usv_plot_window.draw_area_center_marker(offset_x, offset_y)

            # 如果当前有加载的任务，重新计算三维预览偏移
            if hasattr(self, 'current_task_data') and self.current_task_data:
                self.usv_plot_window.set_preview_path(
                    self.current_task_data,
                    offset=(offset_x, offset_y, offset_z),
                    angle=offset_angle,
                )
                if hasattr(self.usv_plot_window, 'canvas'):
                    self.usv_plot_window.canvas.draw_idle()

    def _dispatch_airship_global_waypoint(self, **kwargs) -> bool:
        """飞艇专属：通过 ROS 信号线程安全发送 QGC 经纬高航点至 GroundStationNode。"""
        try:
            self.ros_signal.airship_global_waypoint_command.emit(dict(kwargs))
            return True
        except Exception as exc:
            self.ui_utils.append_warning(f"下发飞艇经纬高航点失败: {exc}")
            return False

    def _on_airship_terrain_overlay_toggled(self, enabled: bool):
        """飞艇专属：开关 3D 态势画布上的离线三维地形与高塔/铁塔叠加渲染。"""
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
            canvas3d = getattr(self.usv_plot_window, 'canvas_3d', None)
            if canvas3d is not None:
                canvas3d.set_airship_terrain_overlay(
                    enabled,
                    self.airship_waypoint_widget.terrain if hasattr(self, 'airship_waypoint_widget') else None,
                )

    def _on_airship_qgc_preview_changed(self, pts: list):
        """飞艇专属：将 QGC 经纬高连续航线同步到主界面 3D 与 2D 态势画布完整预览。"""
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
            if hasattr(self.usv_plot_window, 'set_airship_qgc_waypoints'):
                self.usv_plot_window.set_airship_qgc_waypoints(pts)
            else:
                canvas3d = getattr(self.usv_plot_window, 'canvas_3d', None)
                if canvas3d is not None:
                    canvas3d.set_airship_qgc_waypoints(pts)

    def _handle_plot_send_3d_target(self, payload: dict):
        """处理来自 3D/2D 态势主界面的三维目标下发请求"""
        if not isinstance(payload, dict):
            return
        usv_ids = payload.get('usv_ids', [])
        if not usv_ids:
            self.ui_utils.append_warning("⚠️ 未选择目标载具，无法下发三维目标点")
            return
        x = float(payload.get('x', 0.0))
        y = float(payload.get('y', 0.0))
        z = float(payload.get('z', 0.0))
        frame = payload.get('coord_frame', 'local')
        for uid in usv_ids:
            self.ros_signal.nav_status_update.emit(uid, "执行中")
        self.ros_signal.single_target_point_command.emit(payload)
        frame_cn = "任务区相对坐标" if frame == 'area' else "局部ENU坐标"
        self.ui_utils.append_info(
            f"🎯 已下发三维目标 [{frame_cn}] ({x:.2f}, {y:.2f}, {z:.2f})m → {', '.join(usv_ids)}"
        )

    def _handle_plot_fill_departed(self, x: float, y: float, z: float):
        """将 3D 画布拾取的坐标填入离群目标框并弹出集群/离群弹性面板"""
        try:
            self.ui.set_departed_x_doubleSpinBox.setValue(float(x))
            self.ui.set_departed_y_doubleSpinBox.setValue(float(y))
            if hasattr(self.ui, 'set_departed_z_doubleSpinBox'):
                self.ui.set_departed_z_doubleSpinBox.setValue(float(z))
            if hasattr(self, 'elastic_panels') and 'fleet' in self.elastic_panels:
                self.elastic_panels['fleet'].popup_panel()
            self.ui_utils.append_info(
                f"📌 已填入离群三维目标点: X={x:.2f}m, Y={y:.2f}m, Z={z:.2f}m"
            )
        except Exception as e:
            self.ui_utils.append_warning(f"填入离群目标点失败: {e}")

    def _handle_plot_usv_selected(self, usv_id: str, _usv_dict: dict):
        """在 3D 画布单击载具时，同步选中表格行并刷新详情/导航面板"""
        if not usv_id:
            return
        try:
            # 尝试在集群表或离群表中定位对应行
            for is_cluster, table_view, model_list in (
                (True, self.ui.cluster_tableView, self.list_manager.usv_cluster_list),
                (False, self.ui.departed_tableView, self.list_manager.usv_departed_list),
            ):
                for row_idx, item in enumerate(model_list):
                    ns = item.get('namespace') if isinstance(item, dict) else None
                    if ns == usv_id:
                        if table_view.selectionModel():
                            table_view.selectionModel().clearSelection()
                            table_view.selectRow(row_idx)
                        self._current_selected_table = 'cluster' if is_cluster else 'departed'
                        self._refresh_selected_usv_info()
                        self._refresh_selected_usv_navigation()
                        return
            # 若尚未分配表格行，直接用缓存状态刷新详情面板
            state = self.state_handler.get_usv_state(usv_id)
            if state is not None:
                self.usv_info_panel.update_state(state)
                feedback = self.state_handler.get_usv_navigation_feedback(usv_id)
                nav_status = self.state_handler.usv_nav_status.get(usv_id, "空闲")
                self.usv_navigation_panel.update_navigation_state(state, feedback, nav_status)
        except Exception:
            pass
    

    def _handle_plot_set_home_request(self, x, y):
        """处理来自 2D 地图的 Set Home 请求"""
        coords = {'x': x, 'y': y, 'z': 0.0}
        
        # 1. 尝试对选中的 USV 发送（目前无法从 Plot 获取选中状态，所以广播给所有在线的）
        online_usvs = self.list_manager.usv_online_list
        if not online_usvs:
            self.ui_utils.append_info("⚠️ 无在线 USV，Home 点已更新但无法发送命令。")
            return
            
        # 2. 简单的策略：发送给所有在线 USV
        # 或者 弹窗询问？为了操作流畅，这里假定地图上的 Home 是全局的
        count = 0
        for usv_data in online_usvs:
             # Extract namespace from dict if necessary
             usv_ns = usv_data.get('namespace') if isinstance(usv_data, dict) else usv_data
             
             if usv_ns and isinstance(usv_ns, str):
                 self.ros_signal.set_home_position.emit(usv_ns, False, coords)
                 count += 1
        
        self.ui_utils.append_info(
            f"📍 Map Set Home: 已向 {count} 个在线 USV 发送 Home Position 更新命令\n"
            f"    坐标 (XYZ): {x:.2f}, {y:.2f}, 0.00m"
        )

    def _connect_ui_signals(self):
        """连接UI按钮信号到处理函数"""
        # ============== 集群控制按钮 (PX4: Arming / Disarming / STABILIZED / HOLD / Takeoff / Land) ==============
        self.ui.arming_pushButton.clicked.connect(self.set_cluster_arming_command)
        self.ui.disarming_pushButton.clicked.connect(self.cluster_disarming_command)
        self.ui.set_stabilized_pushButton.clicked.connect(self.set_cluster_stabilized_command)
        self.ui.set_hold_pushButton.clicked.connect(self.set_cluster_hold_command)
        if hasattr(self.ui, 'takeoff_pushButton'):
            self.ui.takeoff_pushButton.setToolTip(
                "3D载体（飞行球/海豚/飞艇）垂直起飞：Z升至设定预高度，到位后方可启动路径程序集群动作"
            )
            self.ui.takeoff_pushButton.clicked.connect(self.cluster_takeoff_command)
        if hasattr(self.ui, 'land_pushButton'):
            self.ui.land_pushButton.setToolTip(
                "3D载体（飞行球/海豚/飞艇）垂直降落：Z降至设定降落高度后电机进入保护锁止状态，需手动Arming解锁恢复"
            )
            self.ui.land_pushButton.clicked.connect(self.cluster_land_command)
        self.ui.send_cluster_point_pushButton.clicked.connect(self.toggle_cluster_task)
        self.ui.stop_cluster_task_pushButton.clicked.connect(self.stop_cluster_task)
        
        # ============== 离群控制按钮 (PX4: Arming / Disarming / STABILIZED / HOLD / Takeoff / Land) ==============
        self.ui.departed_arming_pushButton.clicked.connect(self.departed_arming_command)
        self.ui.departed_disarming_pushButton.clicked.connect(self.departed_disarming_command)
        self.ui.set_departed_stabilized_pushButton.clicked.connect(self.set_departed_stabilized_command)
        self.ui.set_departed_hold_pushButton.clicked.connect(self.set_departed_hold_command)
        if hasattr(self.ui, 'departed_takeoff_pushButton'):
            self.ui.departed_takeoff_pushButton.setToolTip(
                "离群3D载体垂直起飞（若手动Z>0则使用手动Z高度，否则使用设定起飞预高度/机型默认预高度）"
            )
            self.ui.departed_takeoff_pushButton.clicked.connect(self.departed_takeoff_command)
        if hasattr(self.ui, 'departed_land_pushButton'):
            self.ui.departed_land_pushButton.setToolTip(
                "离群3D载体垂直降落并进入电机保护锁止状态（需再次手动Arming解锁）"
            )
            self.ui.departed_land_pushButton.clicked.connect(self.departed_land_command)
        self.ui.send_departed_point_pushButton.clicked.connect(self.send_departed_point_command)
        
        # ============== 集群列表管理按钮 ==============
        self.ui.add_cluster_pushButton.clicked.connect(self.add_cluster_command)
        self.ui.quit_cluster_pushButton.clicked.connect(self.quit_cluster_command)
        
        # ============== 声音和颈部按钮 ==============
        self.ui.sound_start_pushButton.clicked.connect(self.command_handler.sound_start)
        self.ui.sound_stop_pushButton.clicked.connect(self.command_handler.sound_stop)
        self.ui.neck_swinging_pushButton.clicked.connect(self.command_handler.neck_swinging)
        self.ui.neck_stop_pushButton.clicked.connect(self.command_handler.neck_stop)
        
        # ============== LED按钮 ==============
        self.ui.led1_pushButton.clicked.connect(self.toggle_led_rainbow_cycle)
        self.ui.led2_pushButton.clicked.connect(self.trigger_led_random_color)
        self.ui.led3_pushButton.clicked.connect(self.trigger_led_select_color)
        self.ui.light_stop_pushButton.clicked.connect(self.stop_all_led_effects)
        
        # ============== 菜单操作 ==============
        self.ui.actionopen.triggered.connect(self.task_manager.read_data_from_file)
        # 空闲时预热任务文件对话框，避免首次打开时卡顿/闪烁
        QTimer.singleShot(1500, self.task_manager._ensure_task_file_dialog)
        
        # ============== 表格选择信号 ==============
        # 连接集群表格和离群表格的选择改变信号
        self.ui.cluster_tableView.selectionModel().selectionChanged.connect(
            lambda: self.update_usv_info_display(is_cluster=True)
        )
        self.ui.departed_tableView.selectionModel().selectionChanged.connect(
            lambda: self.update_usv_info_display(is_cluster=False)
        )
        self.ui.cluster_tableView.clicked.connect(
            lambda index: self._handle_table_clicked(index, is_cluster=True)
        )
        self.ui.departed_tableView.clicked.connect(
            lambda index: self._handle_table_clicked(index, is_cluster=False)
        )
        self.action_launch_usv_fleet.triggered.connect(self.launch_usv_fleet)
        self.action_set_area_offset.triggered.connect(self.set_area_offset_command)
        # self.action_set_uwb_offset.triggered.connect(self.open_uwb_offset_dialog)  # 已弃用
        self.action_led_infection_mode.triggered.connect(self.toggle_led_infection_mode)
        self.action_set_home.triggered.connect(self.open_set_home_dialog)
        self.action_geofence_settings.triggered.connect(self.open_geofence_dialog)
        # removed geofence toggle and nav arrival threshold menu items

        # ============== 编队控制菜单 ==============
        self.action_start_formation.triggered.connect(self.open_formation_dialog)
        self.action_stop_formation.triggered.connect(self.stop_formation_mode)
        self.action_formation_v.triggered.connect(lambda: self._switch_formation_type(0))
        self.action_formation_line.triggered.connect(lambda: self._switch_formation_type(1))
        self.action_formation_column.triggered.connect(lambda: self._switch_formation_type(4))
        self.action_formation_diamond.triggered.connect(lambda: self._switch_formation_type(2))
        self.action_formation_triangle.triggered.connect(lambda: self._switch_formation_type(3))
        self.action_formation_s_shape.triggered.connect(lambda: self._switch_formation_type(5))
        self.action_formation_escort.triggered.connect(lambda: self._switch_formation_type(6))
        self.action_adjust_spacing.triggered.connect(self._adjust_formation_spacing)

    def _init_custom_menu(self):
        """在菜单栏中增加弹性面板视图菜单、坐标偏移设置入口、LED传染模式开关和工具菜单"""
        # 视图与弹性面板菜单
        self.menu_view = self.ui.menubar.addMenu("弹性视图(&V)")
        view_menu = self.menu_view
        self.action_toggle_fleet_panel = QAction("☷ 集群与离群控制列表 (弹性窗口)", self)
        self.action_toggle_fleet_panel.setCheckable(True)
        self.action_toggle_fleet_panel.setShortcut("F2")
        self.action_toggle_fleet_panel.triggered.connect(
            lambda checked: self.set_elastic_panel_visible('fleet', checked)
        )
        view_menu.addAction(self.action_toggle_fleet_panel)

        self.action_toggle_feedback_table = QAction("📊 实时导航反馈表 (弹性窗口)", self)
        self.action_toggle_feedback_table.setCheckable(True)
        self.action_toggle_feedback_table.setShortcut("F3")
        self.action_toggle_feedback_table.triggered.connect(
            lambda checked: self.set_elastic_panel_visible('feedback_table', checked)
        )
        view_menu.addAction(self.action_toggle_feedback_table)

        self.action_toggle_inspector_panel = QAction("🗂 详情 / 队列 / 编舞 / 日志 (弹性窗口)", self)
        self.action_toggle_inspector_panel.setCheckable(True)
        self.action_toggle_inspector_panel.setShortcut("F4")
        self.action_toggle_inspector_panel.triggered.connect(
            lambda checked: self.set_elastic_panel_visible('inspector', checked)
        )
        view_menu.addAction(self.action_toggle_inspector_panel)

        view_menu.addSeparator()
        self.action_toggle_ui_chrome = QAction("☰ 显示/隐藏菜单与控制按钮栏 (沉浸模式)", self)
        self.action_toggle_ui_chrome.setCheckable(True)
        self.action_toggle_ui_chrome.setChecked(False)
        self.action_toggle_ui_chrome.setShortcut("F1")
        self.action_toggle_ui_chrome.triggered.connect(self.set_ui_chrome_visible)
        view_menu.addAction(self.action_toggle_ui_chrome)

        self.action_toggle_fullscreen = QAction("⛶ 切换全屏幕模式", self)
        self.action_toggle_fullscreen.setCheckable(True)
        self.action_toggle_fullscreen.setChecked(False)
        self.action_toggle_fullscreen.setShortcut("F11")
        self.action_toggle_fullscreen.triggered.connect(self.toggle_fullscreen)
        view_menu.addAction(self.action_toggle_fullscreen)

        view_menu.addSeparator()
        self.action_hide_all_elastic = QAction("▾ 一键收起所有弹性面板 (沉浸3D视图)", self)
        self.action_hide_all_elastic.setShortcut("Esc")
        self.action_hide_all_elastic.triggered.connect(self.hide_all_elastic_panels)
        view_menu.addAction(self.action_hide_all_elastic)

        # USV控制菜单
        self.menu_usv = self.ui.menubar.addMenu("USV控制(&U)")
        usv_menu = self.menu_usv
        self.action_launch_usv_fleet = QAction("🚀 启动 USV 集群", self)
        self.action_launch_usv_fleet.setShortcut("Ctrl+L")
        self.action_launch_usv_fleet.setToolTip("通过分布式 launch 启动所有 USV 节点")
        usv_menu.addAction(self.action_launch_usv_fleet)
        
        # 坐标系设置菜单
        self.menu_coord = self.ui.menubar.addMenu("坐标系设置")
        coord_menu = self.menu_coord
        self.action_set_area_offset = QAction("设置任务坐标系偏移量", self)
        coord_menu.addAction(self.action_set_area_offset)
        
        # UWB 坐标系偏移角设置 - 已弃用
        # 说明：使用飞控 EKF 速度向量估计航向后，坐标系自动对齐，不再需要手动设置偏移角
        # self.action_set_uwb_offset = QAction("🧭 UWB坐标系偏移角...", self)
        # self.action_set_uwb_offset.setToolTip("设置 UWB/伪卫星坐标系与地磁坐标系的偏移角")
        # coord_menu.addAction(self.action_set_uwb_offset)
        
        # LED设置菜单
        self.menu_led = self.ui.menubar.addMenu("LED设置")
        led_menu = self.menu_led
        self.action_led_infection_mode = QAction("LED传染模式", self)
        self.action_led_infection_mode.setCheckable(True)
        self.action_led_infection_mode.setChecked(False)  # 默认关闭
        led_menu.addAction(self.action_led_infection_mode)

        # 声音设置菜单（集群时空声场 + 音量控制）
        self.menu_sound = self.ui.menubar.addMenu("声音设置")
        sound_menu = self.menu_sound
        self.action_sound_random = QAction("🔊 随机自然鸣叫", self)
        self.action_sound_random.triggered.connect(lambda: self.command_handler.sound_start())
        sound_menu.addAction(self.action_sound_random)

        self.action_sound_chorus = QAction("🎼 集群和弦齐鸣 (同步)", self)
        self.action_sound_chorus.triggered.connect(lambda: self.command_handler.sound_chorus())
        sound_menu.addAction(self.action_sound_chorus)

        self.action_sound_domino = QAction("🌊 多米诺声浪接力", self)
        self.action_sound_domino.triggered.connect(lambda: self.command_handler.sound_domino_wave())
        sound_menu.addAction(self.action_sound_domino)

        self.action_sound_spatial = QAction("📡 3D 空间声浪", self)
        self.action_sound_spatial.triggered.connect(lambda: self.command_handler.sound_spatial_wave())
        sound_menu.addAction(self.action_sound_spatial)

        self.action_sound_dolphin = QAction("🐬 海豚欢呼 (单次)", self)
        self.action_sound_dolphin.triggered.connect(lambda: self.command_handler.sound_play_once('synth_dolphin'))
        sound_menu.addAction(self.action_sound_dolphin)

        sound_menu.addSeparator()
        self.menu_sound_vol = sound_menu.addMenu("🔊 音量调节")
        self.action_sound_vol_30 = QAction("🔈 30% 柔和", self)
        self.action_sound_vol_30.triggered.connect(lambda: self.command_handler.sound_set_volume(0.3))
        self.menu_sound_vol.addAction(self.action_sound_vol_30)

        self.action_sound_vol_60 = QAction("🔉 60% 标准", self)
        self.action_sound_vol_60.triggered.connect(lambda: self.command_handler.sound_set_volume(0.6))
        self.menu_sound_vol.addAction(self.action_sound_vol_60)

        self.action_sound_vol_100 = QAction("🔊 100% 满音量", self)
        self.action_sound_vol_100.triggered.connect(lambda: self.command_handler.sound_set_volume(1.0))
        self.menu_sound_vol.addAction(self.action_sound_vol_100)

        sound_menu.addSeparator()
        self.action_sound_stop = QAction("🔇 全部静音", self)
        self.action_sound_stop.triggered.connect(lambda: self.command_handler.sound_stop())
        sound_menu.addAction(self.action_sound_stop)
        
        # 编队控制菜单
        self.menu_formation = self.ui.menubar.addMenu("编队控制(&F)")
        formation_menu = self.menu_formation
        self.action_start_formation = QAction("🔱 启动编队模式...", self)
        self.action_start_formation.setShortcut("Ctrl+F")
        self.action_start_formation.setToolTip("配置并启动 Leader-Follower 编队模式")
        formation_menu.addAction(self.action_start_formation)
        
        self.action_stop_formation = QAction("⏹ 停止编队", self)
        self.action_stop_formation.setToolTip("停止当前编队，所有跟随者切换到 HOLD")
        formation_menu.addAction(self.action_stop_formation)
        
        formation_menu.addSeparator()
        
        # 快速切换队形子菜单
        self.formation_type_menu = formation_menu.addMenu("切换队形")
        self.action_formation_v = QAction("人字形 (V-Shape)", self)
        self.action_formation_line = QAction("横排一字形 (Line)", self)
        self.action_formation_column = QAction("纵列一字形 (Column)", self)
        self.action_formation_diamond = QAction("菱形 (Diamond)", self)
        self.action_formation_triangle = QAction("三角形 (Triangle)", self)
        self.action_formation_s_shape = QAction("S形 (S-Shape)", self)
        self.action_formation_escort = QAction("护卫队形 (Escort)", self)
        self.formation_type_menu.addAction(self.action_formation_v)
        self.formation_type_menu.addAction(self.action_formation_line)
        self.formation_type_menu.addAction(self.action_formation_column)
        self.formation_type_menu.addAction(self.action_formation_diamond)
        self.formation_type_menu.addAction(self.action_formation_triangle)
        self.formation_type_menu.addAction(self.action_formation_s_shape)
        self.formation_type_menu.addAction(self.action_formation_escort)
        
        # 间距调整
        self.action_adjust_spacing = QAction("📏 调整编队间距...", self)
        self.action_adjust_spacing.setToolTip("运行中调整编队前后/左右间距")
        formation_menu.addAction(self.action_adjust_spacing)
        
        # 工具菜单
        self.menu_tools = self.ui.menubar.addMenu("工具(&T)")
        tools_menu = self.menu_tools
        
        # Home Position 设置
        self.action_set_home = QAction("🏠 设置 Home Position", self)
        self.action_set_home.setShortcut("Ctrl+H")
        self.action_set_home.setToolTip("设置 USV 的 Home Position（RTL 返航点）")
        tools_menu.addAction(self.action_set_home)

        # 电子围栏设置
        self.action_geofence_settings = QAction("🚧 电子围栏设置...", self)
        self.action_geofence_settings.setToolTip("设置矩形活动区域，越界自动HOLD")
        tools_menu.addAction(self.action_geofence_settings)

        tools_menu.addSeparator()

        # 异构导航与避让日志报告生成
        self.action_generate_nav_report = QAction("📊 生成最新航行日志报告 (HTML)", self)
        self.action_generate_nav_report.setShortcut("Ctrl+R")
        self.action_generate_nav_report.setToolTip("自动分析 ~/usv_logs 最新会话 (2D/3D) 并打开交互式 HTML 报告")
        self.action_generate_nav_report.triggered.connect(self.generate_latest_nav_report)
        tools_menu.addAction(self.action_generate_nav_report)

        # 设置菜单
        self.menu_settings = self.ui.menubar.addMenu("设置(&S)")
        settings_menu = self.menu_settings
        
        # 主题子菜单
        self.menu_theme = settings_menu.addMenu("主题(&T)")
        theme_menu = self.menu_theme
        
        # Dark Mode
        self.action_theme_dark = QAction("🌙 Dark Mode", self)
        self.action_theme_dark.setCheckable(True)
        self.action_theme_dark.setChecked(True)  # 默认为 Dark
        self.action_theme_dark.triggered.connect(lambda: self.switch_theme('modern_dark'))
        theme_menu.addAction(self.action_theme_dark)
        
        # Light Mode
        self.action_theme_light = QAction("☀ Light Mode", self)
        self.action_theme_light.setCheckable(True)
        self.action_theme_light.setChecked(False)
        self.action_theme_light.triggered.connect(lambda: self.switch_theme('light'))
        theme_menu.addAction(self.action_theme_light)
        
        # 创建互斥组，确保一次只能选择一个主题
        self.theme_action_group =  QActionGroup(self)
        self.theme_action_group.addAction(self.action_theme_dark)
        self.theme_action_group.addAction(self.action_theme_light)

        # 帮助菜单
        self.menu_help = self.ui.menubar.addMenu("帮助(&H)")
        help_menu = self.menu_help

        # 语言选择子菜单 (中/英文切换)
        self.menu_language = help_menu.addMenu("🌐 语言选择 (Language)")
        self.action_lang_zh = QAction("🇨🇳 中文 (简体)", self)
        self.action_lang_zh.setCheckable(True)
        self.action_lang_zh.triggered.connect(lambda: self.switch_language("zh"))
        self.menu_language.addAction(self.action_lang_zh)

        self.action_lang_en = QAction("🇺🇸 English", self)
        self.action_lang_en.setCheckable(True)
        self.action_lang_en.triggered.connect(lambda: self.switch_language("en"))
        self.menu_language.addAction(self.action_lang_en)

        self.lang_action_group = QActionGroup(self)
        self.lang_action_group.addAction(self.action_lang_zh)
        self.lang_action_group.addAction(self.action_lang_en)
        self.action_lang_zh.setChecked(getattr(self, 'current_lang', 'zh') == 'zh')
        self.action_lang_en.setChecked(getattr(self, 'current_lang', 'zh') == 'en')

        help_menu.addSeparator()
        
        # 查看许可证
        self.action_view_license = QAction("📄 查看许可证", self)
        self.action_view_license.triggered.connect(self.show_license_dialog)
        help_menu.addAction(self.action_view_license)
        
        # 隐私说明
        self.action_view_privacy = QAction("🔒 隐私说明", self)
        self.action_view_privacy.triggered.connect(self.show_privacy_dialog)
        help_menu.addAction(self.action_view_privacy)
        
        # 关于
        self.action_about = QAction("ℹ 关于", self)
        self.action_about.triggered.connect(self.show_about_dialog)
        help_menu.addAction(self.action_about)

    def _resolve_analyze_nav_log_script(self):
        """定位 tools/analyze_nav_log.py 脚本路径"""
        from pathlib import Path
        here = Path(__file__).resolve()
        candidates = [
            here.parents[2] / 'tools' / 'analyze_nav_log.py',
            Path.home() / 'usv_workspace' / 'src' / 'tools' / 'analyze_nav_log.py',
        ]
        for c in candidates:
            if c.is_file():
                return c
        return None

    def _open_local_html_report(self, html_file) -> str:
        """在 WSL2 / Linux 桌面环境中打开本地 HTML 报告，返回打开方式说明"""
        import os
        import shutil
        import subprocess
        import tempfile
        import threading
        import webbrowser
        from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
        from pathlib import Path

        resolved = Path(html_file).resolve()

        # 1) WSL2 环境优先通过 Windows 宿主默认浏览器打开（避免容器内无 xdg-open 浏览器报错）
        is_wsl = bool(os.environ.get('WSL_DISTRO_NAME') or os.environ.get('WSL_INTEROP'))
        if not is_wsl:
            try:
                is_wsl = 'microsoft' in Path('/proc/sys/kernel/osrelease').read_text(encoding='utf-8').lower()
            except OSError:
                is_wsl = False

        if is_wsl:
            # 启动轻量本地只读静态服务，避免浏览器拦截 \\wsl.localhost 本地文件路径或脚本资源
            report_dir = str(resolved.parent)
            srv_info = getattr(self, '_nav_report_http', None)
            if srv_info is None or srv_info[0] != report_dir:
                if srv_info is not None:
                    try:
                        srv_info[1].shutdown()
                    except Exception:
                        pass

                class _QuietHandler(SimpleHTTPRequestHandler):
                    def __init__(self, *args, **kwargs):
                        super().__init__(*args, directory=report_dir, **kwargs)

                    def log_message(self, _fmt, *_args):
                        pass

                httpd = ThreadingHTTPServer(('127.0.0.1', 0), _QuietHandler)
                port = httpd.server_address[1]
                threading.Thread(target=httpd.serve_forever, daemon=True).start()
                self._nav_report_http = (report_dir, httpd, port)
            else:
                port = srv_info[2]

            report_url = f'http://127.0.0.1:{port}/{resolved.name}'
            ps_exe = shutil.which('powershell.exe') or '/mnt/c/WINDOWS/System32/WindowsPowerShell/v1.0/powershell.exe'
            explorer_exe = shutil.which('explorer.exe') or '/mnt/c/WINDOWS/explorer.exe'
            cmd_exe = shutil.which('cmd.exe') or '/mnt/c/WINDOWS/system32/cmd.exe'

            if Path(ps_exe).is_file():
                subprocess.Popen(
                    [ps_exe, '-NoProfile', '-NonInteractive', '-WindowStyle', 'Hidden',
                     '-Command', f'Start-Process "{report_url}"'],
                    cwd=tempfile.gettempdir(),
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return f'Windows 默认浏览器 ({report_url})'
            if Path(explorer_exe).is_file():
                subprocess.Popen(
                    [explorer_exe, report_url],
                    cwd=tempfile.gettempdir(),
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return f'Windows Explorer ({report_url})'
            if Path(cmd_exe).is_file():
                subprocess.Popen(
                    [cmd_exe, '/c', 'start', '', report_url],
                    cwd='/mnt/c',
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return f'Windows CMD ({report_url})'

        # 2) 原生 Linux 桌面环境检测真实可用的 GUI 浏览器（不盲调缺失 MIME 的 xdg-open）
        for browser_bin in ('wslview', 'google-chrome', 'microsoft-edge', 'chromium', 'chromium-browser', 'firefox'):
            found = shutil.which(browser_bin)
            if found:
                subprocess.Popen(
                    [found, str(resolved)],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return browser_bin

        # 3) 兜底
        if shutil.which('xdg-open'):
            res = subprocess.run(
                ['xdg-open', str(resolved)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                check=False,
            )
            if res.returncode == 0:
                return 'xdg-open'
        try:
            if webbrowser.open(resolved.as_uri()):
                return 'webbrowser'
        except Exception:
            pass
        return ''

    def generate_latest_nav_report(self):
        """后台运行 analyze_nav_log.py --latest-session 并在完成后打开 HTML 报告"""
        import sys
        from pathlib import Path
        from PyQt5.QtCore import QProcess

        script_path = self._resolve_analyze_nav_log_script()
        if script_path is None:
            self.ui_utils.append_info(t("❌ 未找到日志报告脚本 tools/analyze_nav_log.py", "❌ Report script tools/analyze_nav_log.py not found"))
            return

        if getattr(self, '_nav_report_proc', None) is not None and self._nav_report_proc.state() != QProcess.NotRunning:
            self.ui_utils.append_info(t("⏳ 航行报告正在生成中，请稍候...", "⏳ Generating navigation report, please wait..."))
            return

        cur_lang = getattr(self, 'current_lang', 'zh')
        self.ui_utils.append_info(t(
            "📊 正在分析 ~/usv_logs 最新会话并生成交互式 HTML 报告...",
            "📊 Analyzing latest ~/usv_logs session and generating interactive HTML report...",
        ))
        if hasattr(self, 'btn_hud_nav_report'):
            self.btn_hud_nav_report.setEnabled(False)
            self.btn_hud_nav_report.setText(t("⏳ 生成中...", "⏳ Generating..."))

        proc = QProcess(self)
        self._nav_report_proc = proc

        def _on_finished(exit_code, _exit_status):
            if hasattr(self, 'btn_hud_nav_report'):
                self.btn_hud_nav_report.setEnabled(True)
                self.btn_hud_nav_report.setText(tr('hud_btn_report', getattr(self, 'current_lang', 'zh')))
            out_txt = bytes(proc.readAllStandardOutput()).decode('utf-8', errors='replace')
            err_txt = bytes(proc.readAllStandardError()).decode('utf-8', errors='replace')
            html_file = None
            for line in out_txt.splitlines():
                if 'HTML报告:' in line:
                    cand = line.split('HTML报告:', 1)[1].strip()
                    if Path(cand).is_file():
                        html_file = Path(cand)
            if exit_code == 0 and html_file is not None:
                opener = self._open_local_html_report(html_file)
                if opener:
                    self.ui_utils.append_info(f"✅ 航行报告已生成并由 {opener} 打开: {html_file}")
                else:
                    self.ui_utils.append_info(f"✅ 航行报告已生成（请手动用浏览器打开）: {html_file}")
            else:
                tail = (err_txt or out_txt).strip().splitlines()[-3:]
                self.ui_utils.append_info(f"⚠️ 航行报告生成异常 (code={exit_code}): {' | '.join(tail)}")

        proc.finished.connect(_on_finished)
        proc.start(sys.executable, [str(script_path), '--latest-session', '--lang', cur_lang])

    def _is_dark_theme(self):
        """判断当前是否为深色主题"""
        return self.style_manager.current_theme != 'light'

    def switch_theme(self, theme_name):
        """切换应用主题"""
        if self.style_manager.load_theme(theme_name):
            # 1. 更新主窗口样式
            # self.settings.setValue("theme", theme_name)
            
            # 2. 更新 Matplotlib 绘图窗口样式 (如果已初始化)
            if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
                self.usv_plot_window.set_theme(theme_name)
            
            # 3. 更新反馈页面的上部面板样式
            self._update_feedback_tab_style(theme_name)

            # 4. 更新 USV 集群启动器样式 (如果已打开)
            if hasattr(self, '_usv_fleet_launcher') and self._usv_fleet_launcher is not None:
                try:
                    self._usv_fleet_launcher.set_theme(theme_name)
                except Exception:
                    pass

            # 5. 更新侧边栏选项卡样式
            self._update_side_tab_style(theme_name)

            # 6. 更新集群状态标签样式
            self._update_cluster_status_style(theme_name)

            # 7. 更新电子围栏复选框样式
            self._update_geofence_checkbox_style(theme_name)

            # 8. 更新任务队列组件样式
            if hasattr(self, 'mission_queue_widget'):
                try:
                    self.mission_queue_widget.set_theme(theme_name)
                except Exception:
                    pass

            # 8.5 更新编舞组件样式
            if hasattr(self, 'choreographer_widget'):
                try:
                    self.choreographer_widget.set_theme(theme_name)
                except Exception:
                    pass

            # 9. 刷新导航反馈表格中的前景色
            self._refresh_nav_feedback_colors()

            # 10. 更新 USV 信息面板样式
            if hasattr(self, 'usv_info_panel'):
                try:
                    self.usv_info_panel.set_theme(theme_name)
                except Exception:
                    pass

            # 11. 更新 USV 导航面板样式
            if hasattr(self, 'usv_navigation_panel'):
                try:
                    self.usv_navigation_panel.set_theme(theme_name)
                except Exception:
                    pass

            # 12. 更新弹性面板与顶部 3D HUD 栏样式
            if hasattr(self, 'elastic_panels'):
                for panel in self.elastic_panels.values():
                    try:
                        panel.set_theme(theme_name)
                    except Exception:
                        pass
            self._update_hud_bar_style(theme_name)
            self._update_floating_chrome_style(theme_name)
        else:
            QMessageBox.warning(self, "主题切换失败", f"无法加载主题: {theme_name}")
            # 回滚Checkbox状态
            if theme_name == 'modern_dark':
                self.action_theme_light.setChecked(True)
            else:
                self.action_theme_dark.setChecked(True)
    
    def _update_feedback_tab_style(self, theme_name):
        """更新反馈页面的上部面板样式"""
        if not hasattr(self, 'mission_dashboard'):
            return
            
        is_dark = (theme_name == 'modern_dark')
        
        if is_dark:
            # ============ DARK THEME ============
            
            # Mission Dashboard Style (半透明玻璃质感悬浮 HUD)
            dashboard_style = """
                QFrame#missionDashboard {
                    background-color: rgba(8, 18, 32, 192);
                    border: 1px solid rgba(0, 242, 255, 135);
                    border-radius: 8px;
                }
                QLabel#dbTitle {
                    font-family: "DejaVu Sans", "Segoe UI", sans-serif;
                    font-size: 8.5pt;
                    color: #04131f;
                    background-color: rgba(0, 242, 255, 225);
                    border-radius: 3px;
                    padding: 1px 6px;
                    font-weight: bold;
                }
                QLabel#dbState {
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 9pt;
                    color: #00f2ff;
                    background: transparent;
                    font-weight: bold;
                }
                QLabel#dbPercent {
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 10.5pt;
                    color: #e6fbff;
                    background: transparent;
                    font-weight: bold;
                }
                QLabel#dbInfo {
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 8.5pt;
                    color: rgba(168, 232, 255, 235);
                    background-color: rgba(18, 38, 62, 130);
                    border: 1px solid rgba(0, 242, 255, 45);
                    border-radius: 4px;
                    padding: 2px 5px;
                }
                QPushButton#dbCollapseBtn {
                    background-color: rgba(255, 255, 255, 18);
                    color: #9beeff;
                    border: 1px solid rgba(0, 242, 255, 70);
                    border-radius: 4px;
                    font-size: 9pt;
                    font-weight: bold;
                    padding: 0px;
                }
                QPushButton#dbCollapseBtn:hover {
                    background-color: rgba(0, 242, 255, 55);
                    color: #ffffff;
                }
                QProgressBar#dbProgress {
                    border: 1px solid rgba(0, 242, 255, 120);
                    border-radius: 4px;
                    background-color: rgba(2, 12, 24, 175);
                }
                QProgressBar#dbProgress::chunk {
                    border-radius: 3px;
                    background-color: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #0077b6, stop:1 #00f2ff);
                }
            """
            
            # Table Style
            table_style = """
                QTableWidget {
                    background-color: #1a1a1a;
                    alternate-background-color: #222222;
                    color: #ffffff;
                    gridline-color: transparent;
                    border: none;
                    font-family: 'Consolas', 'Monaco', monospace;
                    font-size: 10pt;
                }
                QTableWidget::item {
                    padding: 5px;
                }
                QTableWidget::item:selected {
                    background-color: rgba(0, 242, 255, 0.15);
                    color: #00f2ff;
                    border-left: 2px solid #00f2ff;
                }
                QHeaderView::section {
                    background-color: #0d1b2a;
                    color: #00f2ff;
                    padding: 8px;
                    border: none;
                    border-bottom: 1px solid #00f2ff;
                    font-weight: bold;
                    text-transform: uppercase;
                    font-size: 10pt;
                }
            """
        else:
            # ============ LIGHT THEME ============
            
            # Blue accent: #0078d7
            # Backgrounds: White (#ffffff) or Light Gray (#f5f5f5)
            
            # Mission Dashboard Style (浅色半透明玻璃悬浮 HUD)
            dashboard_style = """
                QFrame#missionDashboard {
                    background-color: rgba(255, 255, 255, 212);
                    border: 1px solid rgba(0, 120, 215, 150);
                    border-radius: 8px;
                }
                QLabel#dbTitle {
                    font-family: "DejaVu Sans", "Segoe UI", sans-serif;
                    font-size: 8.5pt;
                    color: #ffffff;
                    background-color: rgba(0, 120, 215, 235);
                    border-radius: 3px;
                    padding: 1px 6px;
                    font-weight: bold;
                }
                QLabel#dbState {
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 9pt;
                    color: #0078d7;
                    background: transparent;
                    font-weight: bold;
                }
                QLabel#dbPercent {
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 10.5pt;
                    color: #0d2b45;
                    background: transparent;
                    font-weight: bold;
                }
                QLabel#dbInfo {
                    font-family: "Consolas", "DejaVu Sans Mono", monospace;
                    font-size: 8.5pt;
                    color: #1f364d;
                    background-color: rgba(230, 242, 255, 175);
                    border: 1px solid rgba(0, 120, 215, 55);
                    border-radius: 4px;
                    padding: 2px 5px;
                }
                QPushButton#dbCollapseBtn {
                    background-color: rgba(0, 120, 215, 18);
                    color: #005a9e;
                    border: 1px solid rgba(0, 120, 215, 85);
                    border-radius: 4px;
                    font-size: 9pt;
                    font-weight: bold;
                    padding: 0px;
                }
                QPushButton#dbCollapseBtn:hover {
                    background-color: rgba(0, 120, 215, 45);
                    color: #003a6b;
                }
                QProgressBar#dbProgress {
                    border: 1px solid rgba(0, 120, 215, 130);
                    border-radius: 4px;
                    background-color: rgba(232, 240, 248, 195);
                }
                QProgressBar#dbProgress::chunk {
                    border-radius: 3px;
                    background-color: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #4da6ff, stop:1 #0078d7);
                }
            """
            
            # Table Style
            table_style = """
                QTableWidget {
                    background-color: #ffffff;
                    alternate-background-color: #f9f9f9;
                    color: #333333;
                    gridline-color: #eeeeee;
                    border: 1px solid #e0e0e0;
                    font-family: 'Consolas', 'Monaco', monospace;
                    font-size: 10pt;
                }
                QTableWidget::item {
                    padding: 5px;
                }
                QTableWidget::item:selected {
                    background-color: #e6f7ff;
                    color: #0078d7;
                    border-left: 3px solid #0078d7;
                }
                QHeaderView::section {
                    background-color: #f0f0f0;
                    color: #0078d7;
                    padding: 8px;
                    border: none;
                    border-bottom: 2px solid #0078d7;
                    font-weight: bold;
                    text-transform: uppercase;
                    font-size: 10pt;
                }
            """

        self.mission_dashboard.setStyleSheet(dashboard_style)
        self.nav_feedback_table.setStyleSheet(table_style)

    def _update_side_tab_style(self, theme_name):
        """更新侧边栏选项卡样式"""
        if not hasattr(self, 'right_tab_widget'):
            return
        is_dark = (theme_name == 'modern_dark')
        if is_dark:
            self.right_tab_widget.setStyleSheet("""
                QTabWidget::pane {
                    border: 1px solid #444;
                    background: #1e1e1e;
                    top: -1px;
                }
                QTabBar::tab {
                    background: #2d2d2d;
                    color: #aaa;
                    padding: 8px 20px;
                    border-top-left-radius: 4px;
                    border-top-right-radius: 4px;
                    margin-right: 2px;
                    font-family: "Segoe UI", sans-serif;
                    font-size: 10pt;
                }
                QTabBar::tab:selected {
                    background: #1e1e1e;
                    color: #00f2ff;
                    border-bottom: 2px solid #00f2ff;
                }
                QTabBar::tab:hover {
                    background: #3d3d3d;
                    color: #fff;
                }
            """)
        else:
            self.right_tab_widget.setStyleSheet("""
                QTabWidget::pane {
                    border: 1px solid #d0d0d0;
                    background: #ffffff;
                    top: -1px;
                }
                QTabBar::tab {
                    background: #f0f0f0;
                    color: #666666;
                    padding: 8px 20px;
                    border-top-left-radius: 4px;
                    border-top-right-radius: 4px;
                    margin-right: 2px;
                    font-family: "Segoe UI", sans-serif;
                    font-size: 10pt;
                    border: 1px solid #e0e0e0;
                    border-bottom: none;
                }
                QTabBar::tab:selected {
                    background: #ffffff;
                    color: #0078d7;
                    border-bottom: 2px solid #0078d7;
                }
                QTabBar::tab:hover {
                    background: #e6e6e6;
                    color: #333333;
                }
            """)

    def _update_cluster_status_style(self, theme_name):
        """更新集群状态标签默认样式"""
        if not hasattr(self, 'cluster_status_label'):
            return
        is_dark = (theme_name == 'modern_dark')
        if is_dark:
            self.cluster_status_label.setStyleSheet("""
                QLabel {
                    background-color: #2D2D2D;
                    color: #e0e6ed;
                    border: 1px solid #444444;
                    border-radius: 4px;
                    padding: 4px;
                    font-weight: bold;
                    font-size: 10pt;
                }
            """)
        else:
            self.cluster_status_label.setStyleSheet("""
                QLabel {
                    background-color: #f0f0f0;
                    color: #666666;
                    border: 1px solid #d0d0d0;
                    border-radius: 4px;
                    padding: 4px;
                    font-weight: bold;
                    font-size: 10pt;
                }
            """)

    def _update_geofence_checkbox_style(self, theme_name):
        """更新电子围栏复选框样式"""
        if not hasattr(self, 'geofence_checkbox'):
            return
        is_dark = (theme_name == 'modern_dark')
        if is_dark:
            self.geofence_checkbox.setStyleSheet("""
                QCheckBox {
                    color: #CCCCCC;
                    spacing: 5px;
                    margin-top: 5px;
                    margin-bottom: 5px;
                }
                QCheckBox::indicator {
                    width: 18px;
                    height: 18px;
                }
            """)
        else:
            self.geofence_checkbox.setStyleSheet("""
                QCheckBox {
                    color: #333333;
                    spacing: 5px;
                    margin-top: 5px;
                    margin-bottom: 5px;
                }
                QCheckBox::indicator {
                    width: 18px;
                    height: 18px;
                }
            """)

    def _get_theme_fg_color(self, color_type='text'):
        """获取当前主题的前景色"""
        is_dark = self._is_dark_theme()
        if color_type == 'cyan':
            return "#00f2ff" if is_dark else "#0078d7"
        elif color_type == 'gray':
            return "#9e9e9e" if is_dark else "#888888"
        return "#e0e0e0" if is_dark else "#333333"

    def _refresh_nav_feedback_colors(self):
        """刷新导航反馈表格中已有行的前景色"""
        if not hasattr(self, 'nav_feedback_table'):
            return
        table = self.nav_feedback_table
        for row in range(table.rowCount()):
            id_item = table.item(row, 1)
            if id_item:
                id_item.setForeground(QColor(self._get_theme_fg_color('cyan')))
            eta_item = table.item(row, 5)
            if eta_item:
                eta_item.setForeground(QColor(self._get_theme_fg_color('cyan')))

    def show_license_dialog(self):
        """显示许可证对话框"""
        license_text = """
Apache License
Version 2.0, January 2004
http://www.apache.org/licenses/

TERMS AND CONDITIONS FOR USE, REPRODUCTION, AND DISTRIBUTION

1. Definitions.
"License" shall mean the terms and conditions for use, reproduction, and distribution as defined by Sections 1 through 9 of this document.

(See full license in LICENSE file)

Copyright 2026 USV Team

Licensed under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License.
You may obtain a copy of the License at

    http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
"""
        QMessageBox.about(self, t("许可证 (License)", "License"), license_text)

    def show_privacy_dialog(self):
        """显示隐私说明对话框"""
        privacy_text = t(
            """
隐私说明 (Privacy Policy)

1. 数据收集：
   本软件（Ground Station GUI）作为本地控制端，仅通过本地 ROS (Robot Operating System) 网络与无人船（USV）进行通信。我们不收集、存储或上传您的任何个人数据、任务数据或遥测数据到外部服务器。

2. 数据使用：
   所有产生的日志文件、航点数据和配置参数均存储在您的本地计算机上。这些数据仅用于任务回放、故障诊断和系统配置。

3. 通信安全：
   本软件使用标准的 ROS 通信协议。建议在受保护的局域网（LAN）或 VPN 环境下运行，以防止未授权的控制指令接入。

4. 权限：
   本软件可能需要读取本地文件的权限以加载地图配置、任务文件和保存日志。

如果您对数据安全有任何疑问，请联系 USV 开发团队。
""",
            """
Privacy Policy

1. Data Collection:
   Ground Station GUI operates as a local control terminal communicating only with vehicles over your local ROS 2 network. No personal, mission, or telemetry data is uploaded to any external server.

2. Data Usage:
   All logs, mission waypoints, and parameters are stored strictly on your local computer for playback, diagnostics, and system configuration.

3. Communication Security:
   Standard ROS 2 protocols are used. Running within a protected LAN or VPN is recommended to prevent unauthorized command injection.

4. Permissions:
   Local filesystem access is used solely for loading mission files, configurations, and saving logs.

For any security inquiries, please contact the USV Team.
""",
        )
        QMessageBox.about(self, t("隐私说明", "Privacy Policy"), privacy_text)

    def show_about_dialog(self):
        """显示关于对话框"""
        about_text = t(
            """
<h3>Ground Station GUI</h3>
<p>Version 2.0.0 (2026)</p>
<p>Developed by <b>USV Team</b></p>
<hr>
<p>这是一个专为无人船集群（USV Swarm）设计的高级地面站控制软件。</p>
<p><b>主要功能：</b></p>
<ul>
    <li>多机状态实时监控</li>
    <li>集群任务规划与下发</li>
    <li>电子围栏与安全保护</li>
    <li>实时路径回放与数据分析</li>
    <li>远程参数配置与诊断</li>
</ul>
<p>基于 ROS 2 和 PyQt5 构建。</p>
<p>Copyright © 2026 USV Team. All rights reserved.</p>
""",
            """
<h3>Ground Station GUI</h3>
<p>Version 2.0.0 (2026)</p>
<p>Developed by <b>USV Team</b></p>
<hr>
<p>An advanced ground control station designed for heterogeneous air-sea vehicle swarms.</p>
<p><b>Key Features:</b></p>
<ul>
    <li>Real-time 3D/2D multi-vehicle telemetry &amp; visualization</li>
    <li>Cluster mission planning, choreography &amp; dispatch</li>
    <li>Geofence safety &amp; 3D collision avoidance</li>
    <li>Live trajectory playback &amp; flight analytics</li>
    <li>Remote parameter configuration &amp; diagnostics</li>
</ul>
<p>Built with ROS 2 and PyQt5.</p>
<p>Copyright © 2026 USV Team. All rights reserved.</p>
""",
        )
        QMessageBox.about(self, t("关于 Ground Station", "About Ground Station"), about_text)

    def _init_text_edit_context_menus(self):
        """初始化消息框的右键清空功能"""
        
        # 定义通用的上下文菜单策略处理函数
        def setup_context_menu(text_edit):
            text_edit.setContextMenuPolicy(Qt.CustomContextMenu)
            text_edit.customContextMenuRequested.connect(
                lambda pos: show_context_menu(text_edit, pos)
            )

        def show_context_menu(text_edit, pos):
            # 创建标准菜单（包含复制/全选等）
            menu = text_edit.createStandardContextMenu()
            menu.addSeparator()
            # 添加清空动作
            clear_action = QAction("🗑️ 清除内容", menu)
            clear_action.triggered.connect(text_edit.clear)
            menu.addAction(clear_action)
            # 显示菜单
            menu.exec_(text_edit.mapToGlobal(pos))

        # 为三个文本框应用策略
        setup_context_menu(self.ui.cluster_navigation_feedback_info_textEdit)
        setup_context_menu(self.ui.info_textEdit)
        setup_context_menu(self.ui.warning_textEdit)
    
    def _init_side_tab_panel(self):
        """
        构建『3D 态势反馈为主界面 + 列表/详情/反馈表弹性窗口』架构：
        - 主窗口中央全幅承载：顶部紧凑型 HUD 控制条 + 3D/2D 态势反馈视图 (UsvPlotWindow)
        - 原有的集群/离群列表与全部集群控制按钮 (ui.groupBox)、导航反馈表、详情/队列/编舞/日志
          全部无损封装进 ElasticPanelWindow，默认隐藏，需要时一键弹出或停靠，不需要时隐藏。
        """
        from gs_gui.usv_plot_window import UsvPlotWindow

        # 1. 初始化详情/导航/日志综合选项卡（供右侧弹性面板使用）
        self.right_tab_widget = QTabWidget()
        self.right_tab_widget.setTabPosition(QTabWidget.North)
        self.right_tab_widget.setDocumentMode(True)

        self.usv_info_panel = UsvInfoPanel()
        self.right_tab_widget.addTab(self.usv_info_panel, "📋 详情")

        self.usv_navigation_panel = UsvNavigationPanel()
        self.right_tab_widget.addTab(self.usv_navigation_panel, "🧭 导航")

        if self.ui.info_textEdit.parent():
            self.ui.info_textEdit.setParent(None)
        self.right_tab_widget.addTab(self.ui.info_textEdit, "ℹ 信息")

        if self.ui.warning_textEdit.parent():
            self.ui.warning_textEdit.setParent(None)
        self.right_tab_widget.addTab(self.ui.warning_textEdit, "⚠ 警告")

        # 隐藏旧 Designer 残留分组框
        self.ui.groupBox_usv_details.hide()
        self.ui.groupBox_2.hide()

        # 2. 初始化实时导航反馈表容器（供底部/悬浮弹性面板使用）
        self.feedback_table_container = self._init_feedback_tab()

        # 3. 重组主窗口中央布局：左中右水平 Splitter + 中央垂直 Splitter
        self.ui.centralLayout.setContentsMargins(4, 4, 4, 4)
        self.ui.centralLayout.setSpacing(4)

        # 将原有左侧集群列表与操作面板 (ui.groupBox) 从旧 mainSplitter 剥离，准备放入弹性窗口
        self.ui.groupBox.setParent(None)
        self.ui.mainSplitter.hide()

        self.workspace_h_splitter = QSplitter(Qt.Horizontal, self.ui.centralwidget)
        self.workspace_v_splitter = QSplitter(Qt.Vertical, self.workspace_h_splitter)

        # 构建 3D 主态势工作区 (顶部 HUD 条 + 全幅 3D UsvPlotWindow)
        self.main_3d_stage = QWidget()
        stage_layout = QVBoxLayout(self.main_3d_stage)
        stage_layout.setContentsMargins(0, 0, 0, 0)
        stage_layout.setSpacing(0)

        self._init_top_hud_bar(stage_layout)

        self.usv_plot_window = UsvPlotWindow(self.list_manager.get_usv_list, self)
        self.usv_plot_window.request_set_home_callback = self._handle_plot_set_home_request
        self.usv_plot_window.request_send_3d_target_callback = self._handle_plot_send_3d_target
        self.usv_plot_window.request_fill_departed_callback = self._handle_plot_fill_departed
        self.usv_plot_window.usv_selected_callback = self._handle_plot_usv_selected
        stage_layout.addWidget(self.usv_plot_window, stretch=1)

        # 零边距铺满主窗口
        self.ui.centralLayout.setContentsMargins(0, 0, 0, 0)
        self.ui.centralLayout.setSpacing(0)

        # 将任务总进度 HUD（右上角）与极简沉浸控制胶囊（左上角）叠加在运动画布之上
        self._init_mission_dashboard(self.usv_plot_window.view_stack)
        self._init_floating_chrome_capsule(self.usv_plot_window.view_stack)

        self.workspace_v_splitter.addWidget(self.main_3d_stage)
        self.workspace_v_splitter.setStretchFactor(0, 1)
        self.workspace_h_splitter.addWidget(self.workspace_v_splitter)
        self.workspace_h_splitter.setStretchFactor(0, 1)
        self.ui.centralLayout.addWidget(self.workspace_h_splitter)

        # 4. 创建三大弹性窗口（默认全部隐藏，主界面 100% 聚焦 3D 态势反馈）
        self.elastic_panels = {
            'fleet': ElasticPanelWindow(
                panel_key='fleet',
                title='☷ 集群 / 离群列表与控制面板',
                content_widget=self.ui.groupBox,
                dock_splitter=self.workspace_h_splitter,
                dock_index=0,
                default_size=(540, 760),
                parent=self,
            ),
            'feedback_table': ElasticPanelWindow(
                panel_key='feedback_table',
                title='📊 实时导航与避碰反馈表 (3D CPA/TCPA)',
                content_widget=self.feedback_table_container,
                dock_splitter=self.workspace_v_splitter,
                dock_index=-1,
                default_size=(960, 280),
                parent=self,
            ),
            'inspector': ElasticPanelWindow(
                panel_key='inspector',
                title='🗂 载具详情 / 导航 / 任务队列 / 编舞 / 日志',
                content_widget=self.right_tab_widget,
                dock_splitter=self.workspace_h_splitter,
                dock_index=-1,
                default_size=(560, 720),
                parent=self,
            ),
        }
        for panel in self.elastic_panels.values():
            panel.visibility_changed.connect(self._on_elastic_panel_visibility_changed)

        # 5. 应用主题样式
        self._update_side_tab_style(self.style_manager.current_theme)
        self._update_feedback_tab_style(self.style_manager.current_theme)
        self._update_hud_bar_style(self.style_manager.current_theme)
        self._update_floating_chrome_style(self.style_manager.current_theme)

        # 6. 注册窗口级快捷键（确保菜单栏隐藏时 F1/F2/F3/F4/F11/Esc 依然 100% 灵敏响应）
        self._init_immersive_shortcuts()

        # 7. 默认隐藏菜单栏、顶部控制按钮条、态势图工具条和状态栏，让运动窗口最大化
        self.set_ui_chrome_visible(False)

        # 8. 应用持久化语言设置 (zh / en)
        self.apply_language(getattr(self, 'current_lang', 'zh'))

    def _init_top_hud_bar(self, parent_layout):
        """初始化 3D 主界面顶部分组式快捷工具栏（有层次、有分类、语义配色清晰）"""
        from PyQt5.QtWidgets import QScrollArea
        self.hud_scroll_area = QScrollArea()
        self.hud_scroll_area.setFrameShape(QFrame.NoFrame)
        self.hud_scroll_area.setWidgetResizable(True)
        self.hud_scroll_area.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.hud_scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.hud_scroll_area.setFixedHeight(64)
        self.hud_scroll_area.setStyleSheet("QScrollArea { background: transparent; border: none; }")

        self.hud_bar = QFrame()
        self.hud_bar.setObjectName("main3DHudBar")
        hud_layout = QHBoxLayout(self.hud_bar)
        hud_layout.setContentsMargins(6, 4, 6, 4)
        hud_layout.setSpacing(8)

        self._hud_group_labels = []

        def _make_group(title: str):
            box = QFrame()
            box.setObjectName("hudGroup")
            vbox = QVBoxLayout(box)
            vbox.setContentsMargins(6, 2, 6, 4)
            vbox.setSpacing(2)
            lbl = QLabel(title)
            lbl.setObjectName("hudGroupTitle")
            vbox.addWidget(lbl)
            self._hud_group_labels.append(lbl)
            row = QHBoxLayout()
            row.setContentsMargins(0, 0, 0, 0)
            row.setSpacing(4)
            vbox.addLayout(row)
            hud_layout.addWidget(box)
            return row

        def _make_inner_sep():
            sep = QFrame()
            sep.setObjectName("hudInnerSep")
            sep.setFrameShape(QFrame.VLine)
            sep.setFixedWidth(1)
            sep.setFixedHeight(20)
            return sep

        def _cfg_btn(btn: QPushButton, role: str = "neutral"):
            btn.setFixedHeight(28)
            btn.setProperty("hudRole", role)
            return btn

        # ── 分组 1：视图面板 ──
        view_row = _make_group("视图面板")
        self.btn_elastic_fleet = _cfg_btn(QPushButton("☷ 集群/离群 (0)"), "view")
        self.btn_elastic_fleet.setCheckable(True)
        self.btn_elastic_fleet.setToolTip("弹出或隐藏『集群与离群列表及全套控制按钮』弹性窗口 (F2)")
        self.btn_elastic_fleet.clicked.connect(
            lambda checked: self.set_elastic_panel_visible('fleet', checked)
        )
        view_row.addWidget(self.btn_elastic_fleet)

        self.btn_elastic_table = _cfg_btn(QPushButton("📊 导航反馈"), "view")
        self.btn_elastic_table.setCheckable(True)
        self.btn_elastic_table.setToolTip("弹出或隐藏『实时导航距离/航向/3D避碰反馈表』弹性窗口 (F3)")
        self.btn_elastic_table.clicked.connect(
            lambda checked: self.set_elastic_panel_visible('feedback_table', checked)
        )
        view_row.addWidget(self.btn_elastic_table)

        self.btn_elastic_inspector = _cfg_btn(QPushButton("🗂 详情/日志"), "view")
        self.btn_elastic_inspector.setCheckable(True)
        self.btn_elastic_inspector.setToolTip("弹出或隐藏『单机详情、导航、任务队列、编舞与系统日志』弹性窗口 (F4)")
        self.btn_elastic_inspector.clicked.connect(
            lambda checked: self.set_elastic_panel_visible('inspector', checked)
        )
        view_row.addWidget(self.btn_elastic_inspector)

        # ── 分组 2：武装与模式 ──
        flight_row = _make_group("武装与模式")
        self.btn_hud_cluster_arm = _cfg_btn(QPushButton("🔓 解锁"), "arm")
        self.btn_hud_cluster_arm.setToolTip("集群一键解锁 (Arm)")
        self.btn_hud_cluster_arm.clicked.connect(self.set_cluster_arming_command)
        flight_row.addWidget(self.btn_hud_cluster_arm)

        self.btn_hud_cluster_disarm = _cfg_btn(QPushButton("🔒 加锁"), "disarm")
        self.btn_hud_cluster_disarm.setToolTip("集群一键加锁 (Disarm)")
        self.btn_hud_cluster_disarm.clicked.connect(self.cluster_disarming_command)
        flight_row.addWidget(self.btn_hud_cluster_disarm)

        flight_row.addWidget(_make_inner_sep())

        self.btn_hud_cluster_stabilized = _cfg_btn(QPushButton("⚖️ STABILIZED"), "mode")
        self.btn_hud_cluster_stabilized.setToolTip("切换集群至 STABILIZED 稳态模式")
        self.btn_hud_cluster_stabilized.clicked.connect(self.set_cluster_stabilized_command)
        flight_row.addWidget(self.btn_hud_cluster_stabilized)

        self.btn_hud_cluster_hold = _cfg_btn(QPushButton("⚓ HOLD"), "mode")
        self.btn_hud_cluster_hold.setToolTip("切换集群至 HOLD 原地驻留模式")
        self.btn_hud_cluster_hold.clicked.connect(self.set_cluster_hold_command)
        flight_row.addWidget(self.btn_hud_cluster_hold)

        # ── 分组 3：3D 起降 ──
        vtol_row = _make_group("3D 起降")
        self.btn_hud_cluster_takeoff = _cfg_btn(QPushButton("🛫 起飞"), "vtol")
        self.btn_hud_cluster_takeoff.setToolTip("3D载体垂直起飞至设定预高度（到位后方可触发路径程序集群动作）")
        self.btn_hud_cluster_takeoff.clicked.connect(self.cluster_takeoff_command)
        vtol_row.addWidget(self.btn_hud_cluster_takeoff)

        self.btn_hud_cluster_land = _cfg_btn(QPushButton("🛬 降落"), "vtol")
        self.btn_hud_cluster_land.setToolTip("3D载体垂直降落至设定降落高度并自动锁桨保护（需再次手动解锁恢复）")
        self.btn_hud_cluster_land.clicked.connect(self.cluster_land_command)
        vtol_row.addWidget(self.btn_hud_cluster_land)

        # ── 分组 4：集群任务 ──
        mission_row = _make_group("集群任务")
        self.btn_hud_load_task = _cfg_btn(QPushButton("📂 加载任务"), "neutral")
        self.btn_hud_load_task.setToolTip("加载 XML/JSON 三维或二维集群任务文件")
        self.btn_hud_load_task.clicked.connect(lambda: self.task_manager.read_data_from_file())
        mission_row.addWidget(self.btn_hud_load_task)

        self.btn_hud_cluster_start = _cfg_btn(QPushButton("▶ 启动集群任务"), "primary")
        self.btn_hud_cluster_start.setToolTip("启动或暂停/恢复当前集群任务")
        self.btn_hud_cluster_start.clicked.connect(self.toggle_cluster_task)
        mission_row.addWidget(self.btn_hud_cluster_start)

        self.btn_hud_cluster_stop = _cfg_btn(QPushButton("⏹ 停止"), "danger")
        self.btn_hud_cluster_stop.setToolTip("立即停止当前集群任务 / 编队")
        self.btn_hud_cluster_stop.clicked.connect(self.stop_cluster_task)
        mission_row.addWidget(self.btn_hud_cluster_stop)

        mission_row.addWidget(_make_inner_sep())

        self.btn_hud_nav_report = _cfg_btn(QPushButton("📈 航行报告"), "neutral")
        self.btn_hud_nav_report.setToolTip("分析 ~/usv_logs 最新异构 2D/3D 会话并打开交互式 HTML 报告 (Ctrl+R)")
        self.btn_hud_nav_report.clicked.connect(self.generate_latest_nav_report)
        mission_row.addWidget(self.btn_hud_nav_report)

        hud_layout.addStretch(1)

        self.hud_scroll_area.setWidget(self.hud_bar)
        parent_layout.addWidget(self.hud_scroll_area)

    def _update_hud_bar_style(self, theme_name):
        """更新 3D 主界面顶部分组快捷工具栏样式（层次分组 + 语义配色）"""
        if not hasattr(self, 'hud_bar'):
            return
        is_dark = (theme_name != 'light')
        if is_dark:
            self.hud_bar.setStyleSheet("""
                QFrame#main3DHudBar {
                    background-color: #0b1422;
                    border: 1px solid #1b324e;
                    border-radius: 6px;
                }
                QFrame#hudGroup {
                    background-color: rgba(18, 33, 52, 165);
                    border: 1px solid #223f63;
                    border-radius: 6px;
                }
                QLabel#hudGroupTitle {
                    color: #6ea8d6;
                    font-size: 8pt;
                    font-weight: 700;
                    letter-spacing: 0.5px;
                    background: transparent;
                    padding-left: 2px;
                }
                QFrame#hudInnerSep {
                    background-color: #2c4c70;
                    border: none;
                }
                QFrame#main3DHudBar QPushButton {
                    background-color: #16263a;
                    color: #dcebf7;
                    border: 1px solid #2b4c6f;
                    border-radius: 4px;
                    padding: 2px 9px;
                    font-size: 9.5pt;
                    font-weight: 600;
                }
                QFrame#main3DHudBar QPushButton:hover {
                    background-color: #1f3652;
                    border-color: #4fc3f7;
                    color: #ffffff;
                }
                QFrame#main3DHudBar QPushButton:pressed {
                    background-color: #112031;
                }
                QFrame#main3DHudBar QPushButton:checked {
                    background-color: #005f73;
                    color: #00f2ff;
                    border: 1px solid #00f2ff;
                }
                QFrame#main3DHudBar QPushButton[hudRole="arm"] {
                    background-color: rgba(27, 94, 32, 110);
                    border: 1px solid #2e7d32;
                    color: #b9f6ca;
                }
                QFrame#main3DHudBar QPushButton[hudRole="arm"]:hover {
                    background-color: rgba(46, 125, 50, 175);
                    border-color: #69f0ae;
                    color: #ffffff;
                }
                QFrame#main3DHudBar QPushButton[hudRole="disarm"] {
                    background-color: rgba(130, 74, 14, 110);
                    border: 1px solid #b26a00;
                    color: #ffe082;
                }
                QFrame#main3DHudBar QPushButton[hudRole="disarm"]:hover {
                    background-color: rgba(178, 106, 0, 170);
                    border-color: #ffd54f;
                    color: #ffffff;
                }
                QFrame#main3DHudBar QPushButton[hudRole="vtol"] {
                    background-color: rgba(30, 60, 108, 140);
                    border: 1px solid #3969a8;
                    color: #cfe4ff;
                }
                QFrame#main3DHudBar QPushButton[hudRole="vtol"]:hover {
                    background-color: rgba(44, 88, 152, 200);
                    border-color: #7cc4ff;
                    color: #ffffff;
                }
                QFrame#main3DHudBar QPushButton[hudRole="primary"] {
                    background-color: #0077a8;
                    border: 1px solid #00d4ff;
                    color: #ffffff;
                    font-weight: 700;
                }
                QFrame#main3DHudBar QPushButton[hudRole="primary"]:hover {
                    background-color: #0092cc;
                    border-color: #66f7ff;
                }
                QFrame#main3DHudBar QPushButton[hudRole="danger"] {
                    background-color: #b71c1c;
                    border: 1px solid #ef5350;
                    color: #ffffff;
                    font-weight: 700;
                }
                QFrame#main3DHudBar QPushButton[hudRole="danger"]:hover {
                    background-color: #d32f2f;
                    border-color: #ff8a80;
                }
            """)
        else:
            self.hud_bar.setStyleSheet("""
                QFrame#main3DHudBar {
                    background-color: #eef4fb;
                    border: 1px solid #c3d6ea;
                    border-radius: 6px;
                }
                QFrame#hudGroup {
                    background-color: #f9fcff;
                    border: 1px solid #cddff2;
                    border-radius: 6px;
                }
                QLabel#hudGroupTitle {
                    color: #4f6d8a;
                    font-size: 8pt;
                    font-weight: 700;
                    letter-spacing: 0.5px;
                    background: transparent;
                    padding-left: 2px;
                }
                QFrame#hudInnerSep {
                    background-color: #c5d6e8;
                    border: none;
                }
                QFrame#main3DHudBar QPushButton {
                    background-color: #ffffff;
                    color: #1f364d;
                    border: 1px solid #b8cfe5;
                    border-radius: 4px;
                    padding: 2px 9px;
                    font-size: 9.5pt;
                    font-weight: 600;
                }
                QFrame#main3DHudBar QPushButton:hover {
                    background-color: #edf5ff;
                    border-color: #0078d7;
                    color: #005a9e;
                }
                QFrame#main3DHudBar QPushButton:checked {
                    background-color: #d9ecff;
                    color: #005a9e;
                    border: 1px solid #0078d7;
                }
                QFrame#main3DHudBar QPushButton[hudRole="arm"] {
                    background-color: #e8f5e9;
                    border: 1px solid #66bb6a;
                    color: #1b5e20;
                }
                QFrame#main3DHudBar QPushButton[hudRole="arm"]:hover {
                    background-color: #c8e6c9;
                    border-color: #2e7d32;
                }
                QFrame#main3DHudBar QPushButton[hudRole="disarm"] {
                    background-color: #fff8e1;
                    border: 1px solid #ffb74d;
                    color: #8d4e00;
                }
                QFrame#main3DHudBar QPushButton[hudRole="disarm"]:hover {
                    background-color: #ffecb3;
                    border-color: #f57c00;
                }
                QFrame#main3DHudBar QPushButton[hudRole="vtol"] {
                    background-color: #e3f2fd;
                    border: 1px solid #64b5f6;
                    color: #0d47a1;
                }
                QFrame#main3DHudBar QPushButton[hudRole="vtol"]:hover {
                    background-color: #bbdefb;
                    border-color: #1976d2;
                }
                QFrame#main3DHudBar QPushButton[hudRole="primary"] {
                    background-color: #0078d7;
                    border: 1px solid #005a9e;
                    color: #ffffff;
                    font-weight: 700;
                }
                QFrame#main3DHudBar QPushButton[hudRole="primary"]:hover {
                    background-color: #106ebe;
                }
                QFrame#main3DHudBar QPushButton[hudRole="danger"] {
                    background-color: #d32f2f;
                    border: 1px solid #b71c1c;
                    color: #ffffff;
                    font-weight: 700;
                }
                QFrame#main3DHudBar QPushButton[hudRole="danger"]:hover {
                    background-color: #e53935;
                }
            """)

    def set_elastic_panel_visible(self, panel_key: str, visible: bool):
        """按需弹出或隐藏指定弹性窗口"""
        panel = getattr(self, 'elastic_panels', {}).get(panel_key)
        if panel is not None:
            panel.set_panel_visible(visible)

    def toggle_elastic_panel(self, panel_key: str):
        panel = getattr(self, 'elastic_panels', {}).get(panel_key)
        if panel is not None:
            panel.toggle_panel()

    def hide_all_elastic_panels(self):
        """一键收起所有弹性窗口及顶部菜单/按钮栏，回到纯净全屏 3D 态势反馈界面"""
        for panel in getattr(self, 'elastic_panels', {}).values():
            panel.hide_panel()
        if getattr(self, '_ui_chrome_visible', False):
            self.set_ui_chrome_visible(False)

    # ==================== 沉浸式运动窗口：隐藏菜单/按钮 + 全屏控制 ====================

    def _init_immersive_shortcuts(self):
        """绑定窗口级快捷键，确保菜单栏隐藏时所有快捷控制仍可直接触发"""
        self._sc_toggle_chrome = QShortcut(QKeySequence("F1"), self)
        self._sc_toggle_chrome.activated.connect(self.toggle_ui_chrome)

        self._sc_toggle_chrome_alt = QShortcut(QKeySequence("Alt+M"), self)
        self._sc_toggle_chrome_alt.activated.connect(self.toggle_ui_chrome)

        self._sc_toggle_fullscreen = QShortcut(QKeySequence("F11"), self)
        self._sc_toggle_fullscreen.activated.connect(self.toggle_fullscreen)

        self._sc_fleet = QShortcut(QKeySequence("F2"), self)
        self._sc_fleet.activated.connect(lambda: self.toggle_elastic_panel('fleet'))

        self._sc_table = QShortcut(QKeySequence("F3"), self)
        self._sc_table.activated.connect(lambda: self.toggle_elastic_panel('feedback_table'))

        self._sc_inspector = QShortcut(QKeySequence("F4"), self)
        self._sc_inspector.activated.connect(lambda: self.toggle_elastic_panel('inspector'))

        self._sc_esc = QShortcut(QKeySequence("Escape"), self)
        self._sc_esc.activated.connect(self.hide_all_elastic_panels)

    def _init_floating_chrome_capsule(self, overlay_parent: QWidget):
        """在运动窗口左上角叠加极简半透明悬浮胶囊（一键呼出/隐藏菜单与按钮、切换全屏）"""
        self._chrome_capsule_host = overlay_parent
        self.chrome_capsule = QFrame(overlay_parent)
        self.chrome_capsule.setObjectName("floatingChromeCapsule")
        self.chrome_capsule.setAttribute(Qt.WA_StyledBackground, True)

        cap_layout = QHBoxLayout(self.chrome_capsule)
        cap_layout.setContentsMargins(4, 3, 4, 3)
        cap_layout.setSpacing(4)

        self.btn_capsule_chrome = QPushButton("☰ 控制")
        self.btn_capsule_chrome.setObjectName("capsuleBtn")
        self.btn_capsule_chrome.setCheckable(True)
        self.btn_capsule_chrome.setChecked(False)
        self.btn_capsule_chrome.setFixedHeight(22)
        self.btn_capsule_chrome.setToolTip("展开或隐藏顶部菜单栏与控制按钮栏 (F1 / Alt+M)")
        self.btn_capsule_chrome.clicked.connect(self.set_ui_chrome_visible)
        cap_layout.addWidget(self.btn_capsule_chrome)

        self.btn_capsule_fullscreen = QPushButton("⛶ 全屏")
        self.btn_capsule_fullscreen.setObjectName("capsuleBtn")
        self.btn_capsule_fullscreen.setCheckable(True)
        self.btn_capsule_fullscreen.setChecked(False)
        self.btn_capsule_fullscreen.setFixedHeight(22)
        self.btn_capsule_fullscreen.setToolTip("切换全屏幕 / 最大化模式 (F11)")
        self.btn_capsule_fullscreen.clicked.connect(self.toggle_fullscreen)
        cap_layout.addWidget(self.btn_capsule_fullscreen)

        self._reposition_floating_chrome_capsule()

    def _reposition_floating_chrome_capsule(self):
        """将悬浮控制胶囊精准锚定在运动画布右下角（与左下角提示条齐平，完全避开左上/右上 HUD）"""
        if not hasattr(self, 'chrome_capsule') or not hasattr(self, '_chrome_capsule_host'):
            return
        host = self._chrome_capsule_host
        w = host.width()
        h = host.height()
        if w <= 0 or h <= 0:
            return
        cap_w, cap_h = 138, 28
        x = max(10, w - cap_w - 12)
        y = max(10, h - cap_h - 8)
        self.chrome_capsule.setGeometry(x, y, cap_w, cap_h)
        self.chrome_capsule.raise_()

    def _update_floating_chrome_style(self, theme_name):
        """同步悬浮控制胶囊的深浅主题样式"""
        if not hasattr(self, 'chrome_capsule'):
            return
        is_dark = (theme_name != 'light')
        if is_dark:
            self.chrome_capsule.setStyleSheet("""
                QFrame#floatingChromeCapsule {
                    background-color: rgba(11, 20, 34, 150);
                    border: 1px solid rgba(56, 128, 186, 110);
                    border-radius: 14px;
                }
                QFrame#floatingChromeCapsule:hover {
                    background-color: rgba(11, 20, 34, 225);
                    border: 1px solid rgba(0, 229, 255, 180);
                }
                QPushButton#capsuleBtn {
                    background-color: transparent;
                    color: #cfe8ff;
                    border: none;
                    border-radius: 10px;
                    padding: 0 7px;
                    font-size: 8.5pt;
                    font-weight: 600;
                }
                QPushButton#capsuleBtn:hover {
                    background-color: rgba(0, 180, 255, 60);
                    color: #ffffff;
                }
                QPushButton#capsuleBtn:checked {
                    background-color: rgba(0, 160, 220, 130);
                    color: #ffffff;
                }
            """)
        else:
            self.chrome_capsule.setStyleSheet("""
                QFrame#floatingChromeCapsule {
                    background-color: rgba(245, 248, 252, 185);
                    border: 1px solid rgba(100, 130, 165, 140);
                    border-radius: 14px;
                }
                QFrame#floatingChromeCapsule:hover {
                    background-color: rgba(255, 255, 255, 240);
                    border: 1px solid #1976D2;
                }
                QPushButton#capsuleBtn {
                    background-color: transparent;
                    color: #1f3347;
                    border: none;
                    border-radius: 10px;
                    padding: 0 7px;
                    font-size: 8.5pt;
                    font-weight: 600;
                }
                QPushButton#capsuleBtn:hover {
                    background-color: rgba(25, 118, 210, 35);
                }
                QPushButton#capsuleBtn:checked {
                    background-color: rgba(25, 118, 210, 190);
                    color: #ffffff;
                }
            """)

    def is_ui_chrome_visible(self) -> bool:
        """返回顶部菜单栏与控制按钮栏当前是否可见"""
        return bool(getattr(self, '_ui_chrome_visible', False))

    def set_ui_chrome_visible(self, visible: bool):
        """统一显示或隐藏顶部菜单栏、大按钮控制条、态势图工具条与底部状态栏"""
        vis = bool(visible)
        self._ui_chrome_visible = vis

        if hasattr(self.ui, 'menubar') and self.ui.menubar is not None:
            self.ui.menubar.setVisible(vis)
        if hasattr(self, 'hud_scroll_area') and self.hud_scroll_area is not None:
            self.hud_scroll_area.setVisible(vis)
        if hasattr(self, 'usv_plot_window') and hasattr(self.usv_plot_window, 'set_toolbar_visible'):
            self.usv_plot_window.set_toolbar_visible(vis)
        if hasattr(self.ui, 'statusbar') and self.ui.statusbar is not None:
            self.ui.statusbar.setVisible(vis)

        lang = getattr(self, 'current_lang', 'zh')
        if hasattr(self, 'btn_capsule_chrome'):
            self.btn_capsule_chrome.blockSignals(True)
            self.btn_capsule_chrome.setChecked(vis)
            self.btn_capsule_chrome.setText(tr('cap_controls_hide' if vis else 'cap_controls_show', lang))
            self.btn_capsule_chrome.blockSignals(False)
        if hasattr(self, 'action_toggle_ui_chrome'):
            self.action_toggle_ui_chrome.blockSignals(True)
            self.action_toggle_ui_chrome.setChecked(vis)
            self.action_toggle_ui_chrome.blockSignals(False)

        self._reposition_floating_chrome_capsule()
        self._reposition_mission_dashboard()

    def toggle_ui_chrome(self):
        """切换顶部菜单与按钮栏显示/隐藏状态"""
        self.set_ui_chrome_visible(not self.is_ui_chrome_visible())

    def fit_to_screen_safely(self):
        """
        安全铺满屏幕工作区（兼容 WSLg/Wayland，彻底规避 Weston xdg_surface error 4 协议崩溃）。
        - Wayland 后端：保持 WindowNoState，按主屏 availableGeometry 预留 CSD 边框余量后 resize
        - 非 Wayland 后端：正常 showMaximized()
        """
        try:
            platform = (QApplication.platformName() or "").lower()
            is_wayland = ("wayland" in platform) or bool(os.environ.get("WAYLAND_DISPLAY"))
            if is_wayland:
                # 若当前已经处于最大化或全屏状态，不要再用 setGeometry/resize 冲突提交 buffer
                if self.windowState() & (Qt.WindowMaximized | Qt.WindowFullScreen):
                    return
                screen = self.screen() or QApplication.primaryScreen()
                if screen is not None:
                    avail = screen.availableGeometry()
                    # 预留 Qt5 Wayland CSD 标题栏/边框余量，既接近全屏又绝不触发 maximized 校验
                    safe_w = max(800, avail.width() - 16)
                    safe_h = max(600, avail.height() - 56)
                    self.resize(safe_w, safe_h)
            else:
                self.showMaximized()
        except Exception:
            pass

    def toggle_fullscreen(self, checked=None):
        """切换全屏幕模式（F11）：全屏 ↔ 铺满屏幕"""
        want_full = (not self.isFullScreen()) if checked is None else bool(checked)
        if want_full:
            if self.windowState() & Qt.WindowMaximized:
                self.setWindowState(Qt.WindowNoState)
            self.showFullScreen()
        else:
            self.showNormal()
            QTimer.singleShot(80, self.fit_to_screen_safely)

        is_full = want_full
        lang = getattr(self, 'current_lang', 'zh')
        if hasattr(self, 'btn_capsule_fullscreen'):
            self.btn_capsule_fullscreen.blockSignals(True)
            self.btn_capsule_fullscreen.setChecked(is_full)
            self.btn_capsule_fullscreen.setText(tr('cap_fs_exit' if is_full else 'cap_fs_enter', lang))
            self.btn_capsule_fullscreen.blockSignals(False)
        if hasattr(self, 'action_toggle_fullscreen'):
            self.action_toggle_fullscreen.blockSignals(True)
            self.action_toggle_fullscreen.setChecked(is_full)
            self.action_toggle_fullscreen.setText(tr('act_exit_fullscreen' if is_full else 'act_fullscreen', lang))
            self.action_toggle_fullscreen.blockSignals(False)

    def switch_language(self, lang: str):
        """切换并持久化界面语言 (zh / en)"""
        norm = lang if lang in SUPPORTED_LANGUAGES else 'zh'
        self.current_lang = norm
        if hasattr(self, 'settings'):
            self.settings.setValue('language', norm)
        self.apply_language(norm)
        if hasattr(self, 'ui_utils') and self.ui_utils is not None:
            self.ui_utils.append_info(tr('lang_switched_msg', norm))

    def apply_language(self, lang: str):
        """实时热刷新全界面中英文文本 (zh / en)"""
        norm = set_language(lang)
        self.current_lang = norm

        # 0. 先对主窗与所有弹性子窗口递归执行自动控件树翻译（覆盖所有子标签/按钮/分组/占位符/Tooltip）
        apply_widget_tree_language(self, norm)
        for panel in getattr(self, 'elastic_panels', {}).values():
            apply_widget_tree_language(panel, norm)

        # 1. 应用与主窗口标题
        self.setWindowTitle(tr('app_title', norm))
        app = QApplication.instance()
        if app is not None:
            app.setApplicationName(tr('app_title', norm))
            app.setApplicationDisplayName(tr('app_title', norm))

        # 2. 菜单栏标题
        if hasattr(self.ui, 'menuFile'):
            self.ui.menuFile.setTitle(tr('menu_file', norm))
        for attr, key in (
            ('menu_view', 'menu_view'),
            ('menu_usv', 'menu_usv'),
            ('menu_coord', 'menu_coord'),
            ('menu_led', 'menu_led'),
            ('menu_sound', 'menu_sound'),
            ('menu_sound_vol', 'menu_sound_vol'),
            ('menu_formation', 'menu_formation'),
            ('formation_type_menu', 'menu_formation_type'),
            ('menu_tools', 'menu_tools'),
            ('menu_settings', 'menu_settings'),
            ('menu_theme', 'menu_theme'),
            ('menu_help', 'menu_help'),
            ('menu_language', 'menu_language'),
        ):
            m = getattr(self, attr, None)
            if m is not None:
                m.setTitle(tr(key, norm))

        # 3. 菜单项
        action_map = (
            ('action_toggle_fleet_panel', 'act_fleet_panel'),
            ('action_toggle_feedback_table', 'act_feedback_panel'),
            ('action_toggle_inspector_panel', 'act_inspector_panel'),
            ('action_toggle_ui_chrome', 'act_toggle_chrome'),
            ('action_hide_all_elastic', 'act_hide_all'),
            ('action_launch_usv_fleet', 'act_launch_fleet'),
            ('action_set_area_offset', 'act_area_offset'),
            ('action_led_infection_mode', 'act_led_infection'),
            ('action_sound_random', 'act_sound_random'),
            ('action_sound_chorus', 'act_sound_chorus'),
            ('action_sound_domino', 'act_sound_domino'),
            ('action_sound_spatial', 'act_sound_spatial'),
            ('action_sound_dolphin', 'act_sound_dolphin'),
            ('action_sound_vol_30', 'act_sound_vol_30'),
            ('action_sound_vol_60', 'act_sound_vol_60'),
            ('action_sound_vol_100', 'act_sound_vol_100'),
            ('action_sound_stop', 'act_sound_stop'),
            ('action_start_formation', 'act_start_formation'),
            ('action_stop_formation', 'act_stop_formation'),
            ('action_formation_v', 'act_fmt_v'),
            ('action_formation_line', 'act_fmt_line'),
            ('action_formation_column', 'act_fmt_col'),
            ('action_formation_diamond', 'act_fmt_diamond'),
            ('action_formation_triangle', 'act_fmt_tri'),
            ('action_formation_s_shape', 'act_fmt_s'),
            ('action_formation_escort', 'act_fmt_escort'),
            ('action_adjust_spacing', 'act_fmt_spacing'),
            ('action_set_home', 'act_set_home'),
            ('action_geofence_settings', 'act_geofence'),
            ('action_generate_nav_report', 'act_nav_report'),
            ('action_theme_dark', 'act_theme_dark'),
            ('action_theme_light', 'act_theme_light'),
            ('action_lang_zh', 'lang_zh'),
            ('action_lang_en', 'lang_en'),
            ('action_view_license', 'act_license'),
            ('action_view_privacy', 'act_privacy'),
            ('action_about', 'act_about'),
        )
        for attr, key in action_map:
            act = getattr(self, attr, None)
            if act is not None:
                act.setText(tr(key, norm))

        if hasattr(self, 'action_toggle_fullscreen'):
            self.action_toggle_fullscreen.setText(
                tr('act_exit_fullscreen' if self.isFullScreen() else 'act_fullscreen', norm)
            )
        if hasattr(self, 'action_lang_zh'):
            self.action_lang_zh.setChecked(norm == 'zh')
        if hasattr(self, 'action_lang_en'):
            self.action_lang_en.setChecked(norm == 'en')

        # 4. 顶部 HUD 分组与按钮
        grp_keys = ('hud_grp_view', 'hud_grp_flight', 'hud_grp_vtol', 'hud_grp_mission')
        for lbl, gkey in zip(getattr(self, '_hud_group_labels', []), grp_keys):
            lbl.setText(tr(gkey, norm))

        n_fleet = len(self.list_manager.get_usv_list()) if hasattr(self, 'list_manager') else 0
        if hasattr(self, 'btn_elastic_fleet'):
            self.btn_elastic_fleet.setText(tr('hud_btn_fleet', norm, n=n_fleet))

        btn_map = (
            ('btn_elastic_table', 'hud_btn_table'),
            ('btn_elastic_inspector', 'hud_btn_inspector'),
            ('btn_hud_cluster_arm', 'hud_btn_arm'),
            ('btn_hud_cluster_disarm', 'hud_btn_disarm'),
            ('btn_hud_cluster_stabilized', 'hud_btn_stab'),
            ('btn_hud_cluster_hold', 'hud_btn_hold'),
            ('btn_hud_cluster_takeoff', 'hud_btn_takeoff'),
            ('btn_hud_cluster_land', 'hud_btn_land'),
            ('btn_hud_load_task', 'hud_btn_load'),
            ('btn_hud_cluster_start', 'hud_btn_start'),
            ('btn_hud_cluster_stop', 'hud_btn_stop'),
            ('btn_hud_nav_report', 'hud_btn_report'),
        )
        for attr, key in btn_map:
            btn = getattr(self, attr, None)
            if btn is not None:
                btn.setText(tr(key, norm))

        # 5. 左下/右下悬浮胶囊
        if hasattr(self, 'btn_capsule_chrome'):
            self.btn_capsule_chrome.setText(
                tr('cap_controls_hide' if self.is_ui_chrome_visible() else 'cap_controls_show', norm)
            )
        if hasattr(self, 'btn_capsule_fullscreen'):
            self.btn_capsule_fullscreen.setText(
                tr('cap_fs_exit' if self.isFullScreen() else 'cap_fs_enter', norm)
            )

        # 6. 态势图工具栏与表格表头、弹性面板/Tab
        if hasattr(self, 'table_manager') and hasattr(self.table_manager, 'refresh_table_header'):
            self.table_manager.refresh_table_header()
        if hasattr(self, 'usv_plot_window') and hasattr(self.usv_plot_window, 'apply_language'):
            self.usv_plot_window.apply_language(norm)

        panel_titles = {
            'fleet': tr('panel_fleet', norm),
            'feedback_table': tr('panel_table', norm),
            'inspector': tr('panel_inspector', norm),
        }
        for pkey, title in panel_titles.items():
            panel = getattr(self, 'elastic_panels', {}).get(pkey)
            if panel is not None:
                panel.setWindowTitle(title)
                if hasattr(panel, 'title_label'):
                    panel.title_label.setText(title)

        if hasattr(self, 'right_tab_widget'):
            tab_keys = (
                (getattr(self, 'usv_info_panel', None), 'tab_details'),
                (getattr(self, 'usv_navigation_panel', None), 'tab_nav'),
                (getattr(self, 'mission_queue_widget', None), 'tab_queue'),
                (getattr(self, 'choreographer_widget', None), 'tab_choreo'),
                (getattr(self.ui, 'info_textEdit', None), 'tab_info'),
                (getattr(self.ui, 'warning_textEdit', None), 'tab_warn'),
            )
            for widget, tkey in tab_keys:
                if widget is not None:
                    idx = self.right_tab_widget.indexOf(widget)
                    if idx >= 0:
                        self.right_tab_widget.setTabText(idx, tr(tkey, norm))

    def _on_elastic_panel_visibility_changed(self, panel_key: str, visible: bool):
        """同步 HUD 按钮与视图菜单的勾选状态"""
        btn_map = {
            'fleet': getattr(self, 'btn_elastic_fleet', None),
            'feedback_table': getattr(self, 'btn_elastic_table', None),
            'inspector': getattr(self, 'btn_elastic_inspector', None),
        }
        act_map = {
            'fleet': getattr(self, 'action_toggle_fleet_panel', None),
            'feedback_table': getattr(self, 'action_toggle_feedback_table', None),
            'inspector': getattr(self, 'action_toggle_inspector_panel', None),
        }
        btn = btn_map.get(panel_key)
        if btn is not None:
            btn.blockSignals(True)
            btn.setChecked(visible)
            btn.blockSignals(False)
        act = act_map.get(panel_key)
        if act is not None:
            act.blockSignals(True)
            act.setChecked(visible)
            act.blockSignals(False)

    def _update_hud_fleet_badges(self, *_args):
        """实时更新 HUD 上弹性列表按钮的集群/离群数量徽标"""
        if not hasattr(self, 'btn_elastic_fleet') or not hasattr(self, 'list_manager'):
            return
        n_cluster = len(self.list_manager.usv_cluster_list)
        n_departed = len(self.list_manager.usv_departed_list)
        if n_departed > 0:
            self.btn_elastic_fleet.setText(t(
                f"☷ 集群({n_cluster}) / 离群({n_departed})",
                f"☷ Fleet({n_cluster}) / Dep({n_departed})",
            ))
        else:
            self.btn_elastic_fleet.setText(t(
                f"☷ 集群/离群列表 ({n_cluster})",
                f"☷ Fleet ({n_cluster})",
            ))

    def _sync_hud_task_buttons(self):
        """同步 HUD 快捷集群任务按钮文本"""
        if hasattr(self, 'btn_hud_cluster_start') and hasattr(self, 'task_manager'):
            txt = self.task_manager.get_button_text()
            self.btn_hud_cluster_start.setText(f"▶ {txt}")

    def _init_feedback_tab(self):
        """初始化导航反馈表格面板（装入底部/悬浮弹性窗口）"""
        widget = QWidget()
        layout = QVBoxLayout(widget)
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(6)

        self._init_navigation_feedback_table()
        layout.addWidget(self.nav_feedback_table, stretch=1)

        self.nav_feedback_layout = layout
        return widget

    def _init_mission_dashboard(self, overlay_parent: QWidget):
        """初始化半透明悬浮任务进度 HUD（叠加在图形窗口右上角，支持一键折叠）"""
        self._mission_hud_host = overlay_parent
        self._mission_hud_collapsed = False

        self.mission_dashboard = QFrame(overlay_parent)
        self.mission_dashboard.setObjectName("missionDashboard")
        self.mission_dashboard.setAttribute(Qt.WA_StyledBackground, True)

        root_layout = QVBoxLayout(self.mission_dashboard)
        root_layout.setContentsMargins(10, 6, 10, 7)
        root_layout.setSpacing(5)

        # 第一行：MISSION 徽章 + 状态 + 百分比 + 折叠按钮
        top_row = QHBoxLayout()
        top_row.setContentsMargins(0, 0, 0, 0)
        top_row.setSpacing(6)

        title_label = QLabel("MISSION")
        title_label.setObjectName("dbTitle")
        top_row.addWidget(title_label)

        self.mission_state_label = QLabel("IDLE")
        self.mission_state_label.setObjectName("dbState")
        top_row.addWidget(self.mission_state_label)

        top_row.addStretch(1)

        self.mission_percent_label = QLabel("0%")
        self.mission_percent_label.setObjectName("dbPercent")
        top_row.addWidget(self.mission_percent_label)

        self.btn_mission_collapse = QPushButton("−")
        self.btn_mission_collapse.setObjectName("dbCollapseBtn")
        self.btn_mission_collapse.setFixedSize(18, 18)
        self.btn_mission_collapse.setToolTip("折叠 / 展开任务进度悬浮卡片")
        self.btn_mission_collapse.clicked.connect(self._toggle_mission_dashboard_collapse)
        top_row.addWidget(self.btn_mission_collapse)
        root_layout.addLayout(top_row)

        # 展开区域容器（进度条 + 三列遥测指标）
        self.mission_hud_body = QWidget(self.mission_dashboard)
        self.mission_hud_body.setStyleSheet("background: transparent;")
        body_layout = QVBoxLayout(self.mission_hud_body)
        body_layout.setContentsMargins(0, 0, 0, 0)
        body_layout.setSpacing(5)

        self.mission_progress_bar = QProgressBar()
        self.mission_progress_bar.setObjectName("dbProgress")
        self.mission_progress_bar.setValue(0)
        self.mission_progress_bar.setTextVisible(False)
        self.mission_progress_bar.setFixedHeight(8)
        body_layout.addWidget(self.mission_progress_bar)

        metrics_row = QHBoxLayout()
        metrics_row.setContentsMargins(0, 0, 0, 0)
        metrics_row.setSpacing(5)

        self.mission_step_label = QLabel("STEP 0/0")
        self.mission_units_label = QLabel("UNITS 0/0")
        self.mission_time_label = QLabel("TIME 0.0s")
        for lbl in (self.mission_step_label, self.mission_units_label, self.mission_time_label):
            lbl.setObjectName("dbInfo")
            lbl.setAlignment(Qt.AlignCenter)
            metrics_row.addWidget(lbl, 1)
        body_layout.addLayout(metrics_row)

        root_layout.addWidget(self.mission_hud_body)

        # 监听图形容器尺寸变化和 3D/2D 视图切换，自动贴合右上角
        overlay_parent.installEventFilter(self)
        if hasattr(overlay_parent, 'currentChanged'):
            overlay_parent.currentChanged.connect(lambda _idx: self._reposition_mission_dashboard())

        self.mission_dashboard.show()
        self._reposition_mission_dashboard()

    def _toggle_mission_dashboard_collapse(self):
        """一键折叠/展开右上角悬浮任务进度卡片"""
        self._mission_hud_collapsed = not self._mission_hud_collapsed
        self.mission_hud_body.setVisible(not self._mission_hud_collapsed)
        self.btn_mission_collapse.setText("+" if self._mission_hud_collapsed else "−")
        self._reposition_mission_dashboard()
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
            self.usv_plot_window.canvas_3d.update()

    def _reposition_mission_dashboard(self):
        """将悬浮任务进度 HUD 精准锚定在图形窗口右上角（2D 模式下自动避开工具栏）"""
        if not hasattr(self, 'mission_dashboard') or not hasattr(self, '_mission_hud_host'):
            return
        host = self._mission_hud_host
        w = host.width()
        if w <= 0:
            return
        card_w = 210 if self._mission_hud_collapsed else 292
        card_h = 32 if self._mission_hud_collapsed else 82
        top_margin = 44 if (hasattr(host, 'currentIndex') and host.currentIndex() == 1) else 10
        x = max(10, w - card_w - 14)
        self.mission_dashboard.setGeometry(x, top_margin, card_w, card_h)
        self.mission_dashboard.raise_()

        # 通知图形窗口当前右上角悬浮卡片底边位置，供图例自动避让
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window is not None:
            self.usv_plot_window.top_right_hud_bottom = top_margin + card_h + 8

    def eventFilter(self, obj, event):
        """监听图形窗口尺寸变化以实时同步右上角悬浮任务 HUD 与左上角控制胶囊位置"""
        if (
            hasattr(self, '_mission_hud_host')
            and obj is self._mission_hud_host
            and event.type() in (QEvent.Resize, QEvent.Show)
        ):
            self._reposition_mission_dashboard()
            self._reposition_floating_chrome_capsule()
        return super().eventFilter(obj, event)

    def _update_mission_dashboard(self, progress_info):
        """更新右上角悬浮任务进度 HUD 数据"""
        # 1. 进度条与百分比
        ack_rate = progress_info.get('ack_rate', 0.0)
        pct = max(0, min(100, int(ack_rate * 100)))
        self.mission_progress_bar.setValue(pct)
        if hasattr(self, 'mission_percent_label'):
            self.mission_percent_label.setText(f"{pct}%")
        
        # 2. 文本信息
        current_step = progress_info.get('current_step', 0)
        total_steps = progress_info.get('total_steps', 0)
        acked_usvs = progress_info.get('acked_usvs', 0)
        total_usvs = progress_info.get('total_usvs', 0)
        elapsed_time = progress_info.get('elapsed_time', 0.0)
        state = progress_info.get('state', 'unknown')
        
        self.mission_step_label.setText(f"STEP {current_step}/{total_steps}")
        self.mission_units_label.setText(f"UNITS {acked_usvs}/{total_usvs}")
        self.mission_time_label.setText(f"TIME {elapsed_time:.1f}s")
        
        # 3. 状态配色
        state_map = {'idle': 'IDLE', 'running': 'RUNNING', 'completed': 'COMPLETED', 'failed': 'FAILED'}
        state_text = state_map.get(state, state.upper())
        self.mission_state_label.setText(state_text)
        
        if state == 'running':
            _cyan = '#00f2ff' if self._is_dark_theme() else '#0078d7'
            self.mission_state_label.setStyleSheet(f"QLabel#dbState {{ color: {_cyan}; }}")
        elif state == 'completed':
            self.mission_state_label.setStyleSheet("QLabel#dbState { color: #4caf50; }")
        elif state == 'failed':
            self.mission_state_label.setStyleSheet("QLabel#dbState { color: #f44336; }")
        else:
            _muted = '#8fb8d6' if self._is_dark_theme() else '#5a738e'
            self.mission_state_label.setStyleSheet(f"QLabel#dbState {{ color: {_muted}; }}")

    def _init_navigation_feedback_table(self):
        """初始化导航反馈表格，采用科幻风格设计"""
        self.nav_feedback_table = QTableWidget()
        self.nav_feedback_table.setColumnCount(10)
        self.nav_feedback_table.setHorizontalHeaderLabels([
            "STATUS", "USV ID", "TARGET", "DISTANCE", "HEADING ERR", "ETA", "NN DIST", "AVOID RISK", "CPA", "TCPA"
        ])
        
        # 设置表头自适应
        header = self.nav_feedback_table.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.Stretch)
        header.setSectionResizeMode(0, QHeaderView.ResizeToContents) # Status 宽度自适应
        
        # 设置表格属性
        self.nav_feedback_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.nav_feedback_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.nav_feedback_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.nav_feedback_table.verticalHeader().setVisible(False)
        self.nav_feedback_table.verticalHeader().setDefaultSectionSize(40)
        self.nav_feedback_table.setShowGrid(False)
        self.nav_feedback_table.setAlternatingRowColors(True)
        
        # 初始样式（稍后会由 _update_feedback_tab_style 统一管理）
        # self.nav_feedback_table.setStyleSheet(...) (Removed)
        
        # 用于存储 usv_id 到行索引的映射
        self._nav_feedback_row_map = {}
    
    # ============== 集群命令包装方法 ==============
    def set_cluster_arming_command(self):
        """集群解锁命令（带防抖）"""
        # 防抖：2秒内只允许一次 arm 命令
        import time
        now = time.time()
        if not hasattr(self, '_last_arm_time'):
            self._last_arm_time = 0
        if now - self._last_arm_time < 2.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 2 秒后再试")
            return
        self._last_arm_time = now
        self.command_handler.set_cluster_arming(self.list_manager.usv_cluster_list)
    
    def cluster_disarming_command(self):
        """集群加锁命令（带防抖）"""
        # 防抖：2秒内只允许一次 disarm 命令
        import time
        now = time.time()
        if not hasattr(self, '_last_disarm_time'):
            self._last_disarm_time = 0
        if now - self._last_disarm_time < 2.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 2 秒后再试")
            return
        self._last_disarm_time = now
        self.command_handler.cluster_disarming(self.list_manager.usv_cluster_list)
    
    def set_cluster_hold_command(self):
        """集群设置 HOLD 模式（带防抖）"""
        import time
        now = time.time()
        if not hasattr(self, '_last_hold_time'):
            self._last_hold_time = 0
        if now - self._last_hold_time < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_hold_time = now
        self.command_handler.set_cluster_hold(self.list_manager.usv_cluster_list)

    def set_cluster_stabilized_command(self):
        """集群设置 STABILIZED 模式（带防抖）"""
        import time
        now = time.time()
        if not hasattr(self, '_last_manual_time'):
            self._last_manual_time = 0
        if now - self._last_manual_time < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_manual_time = now
        self.command_handler.set_cluster_stabilized(self.list_manager.usv_cluster_list)
    
    # ============== 离群命令包装方法 ==============
    def departed_arming_command(self):
        """离群解锁命令（带防抖）"""
        # 防抖：2秒内只允许一次 arm 命令
        import time
        now = time.time()
        if not hasattr(self, '_last_departed_arm_time'):
            self._last_departed_arm_time = 0
        if now - self._last_departed_arm_time < 2.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 2 秒后再试")
            return
        self._last_departed_arm_time = now
        self.command_handler.departed_arming(self.list_manager.usv_departed_list)
    
    def departed_disarming_command(self):
        """离群加锁命令（带防抖）"""
        # 防抖：2秒内只允许一次 disarm 命令
        import time
        now = time.time()
        if not hasattr(self, '_last_departed_disarm_time'):
            self._last_departed_disarm_time = 0
        if now - self._last_departed_disarm_time < 2.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 2 秒后再试")
            return
        self._last_departed_disarm_time = now
        self.command_handler.departed_disarming(self.list_manager.usv_departed_list)

    def set_departed_stabilized_command(self):
        """离群设置 STABILIZED 模式（带防抖）"""
        import time
        now = time.time()
        if not hasattr(self, '_last_departed_manual_time'):
            self._last_departed_manual_time = 0
        if now - self._last_departed_manual_time < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_departed_manual_time = now
        self.command_handler.set_departed_stabilized(self.list_manager.usv_departed_list)

    def set_departed_hold_command(self):
        """离群设置 HOLD 模式（带防抖）"""
        import time
        now = time.time()
        if not hasattr(self, '_last_departed_hold_time'):
            self._last_departed_hold_time = 0
        if now - self._last_departed_hold_time < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_departed_hold_time = now
        self.command_handler.set_departed_hold(self.list_manager.usv_departed_list)

    def _get_preset_takeoff_altitude(self) -> float:
        """读取集群面板上的起飞预高度设定值（0 表示使用各 3D 机型默认预高度）"""
        if hasattr(self.ui, 'takeoff_z_doubleSpinBox'):
            val = float(self.ui.takeoff_z_doubleSpinBox.value())
            return val if val > 0.0 else -1.0
        return -1.0

    def _get_preset_land_altitude(self) -> float:
        """读取集群面板上的降落锁桨高度设定值（<0 表示使用各 3D 机型默认降落高度）"""
        if hasattr(self.ui, 'land_z_doubleSpinBox'):
            val = float(self.ui.land_z_doubleSpinBox.value())
            return val if val >= 0.0 else -1.0
        return -1.0

    def cluster_takeoff_command(self):
        """集群 3D 载体起飞命令（带防抖）"""
        import time
        now = time.time()
        if now - getattr(self, '_last_takeoff_time', 0.0) < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_takeoff_time = now
        self.command_handler.cluster_takeoff(
            self.list_manager.usv_cluster_list,
            altitude=self._get_preset_takeoff_altitude(),
        )

    def cluster_land_command(self):
        """集群 3D 载体降落并进入电机保护锁止状态（带防抖）"""
        import time
        now = time.time()
        if now - getattr(self, '_last_land_time', 0.0) < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_land_time = now
        self.command_handler.cluster_land(
            self.list_manager.usv_cluster_list,
            altitude=self._get_preset_land_altitude(),
        )

    def departed_takeoff_command(self):
        """离群 3D 载体起飞命令"""
        import time
        now = time.time()
        if now - getattr(self, '_last_departed_takeoff_time', 0.0) < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_departed_takeoff_time = now
        manual_z = 0.0
        if hasattr(self.ui, 'set_departed_z_doubleSpinBox'):
            manual_z = float(self.ui.set_departed_z_doubleSpinBox.value())
        alt = manual_z if manual_z > 0.0 else self._get_preset_takeoff_altitude()
        self.command_handler.departed_takeoff(self.list_manager.usv_departed_list, altitude=alt)

    def departed_land_command(self):
        """离群 3D 载体降落并进入电机保护锁止状态"""
        import time
        now = time.time()
        if now - getattr(self, '_last_departed_land_time', 0.0) < 1.0:
            self.ui_utils.append_info("⚠️ 操作过快，请等待 1 秒后再试")
            return
        self._last_departed_land_time = now
        self.command_handler.departed_land(
            self.list_manager.usv_departed_list,
            altitude=self._get_preset_land_altitude(),
        )
    
    # ============== 集群任务控制 ==============
    def toggle_cluster_task(self):
        """切换集群任务运行状态"""
        # 如果多任务队列正在运行，阻止单任务操作以避免冲突
        if hasattr(self, 'mission_queue_manager') and self.mission_queue_manager.is_running:
            self.ui_utils.append_warning("多任务队列正在运行，请先停止队列再操作单任务")
            return
        button_text = self.task_manager.toggle_task(self.list_manager.usv_departed_list)
        self.ui.send_cluster_point_pushButton.setText(button_text)
        self._sync_hud_task_buttons()
    
    def stop_cluster_task(self):
        """停止集群任务并刷新按钮文本"""
        # 如果多任务队列正在运行，同时停止队列
        if hasattr(self, 'mission_queue_manager') and self.mission_queue_manager.is_running:
            self.mission_queue_manager.stop_queue()
        self.task_manager.stop_task()
        self.ui.send_cluster_point_pushButton.setText(self.task_manager.get_button_text())
        self._sync_hud_task_buttons()

    # ============== 编队模式控制 ==============
    def open_formation_dialog(self):
        """打开编队配置对话框"""
        from gs_gui.formation_dialog import FormationDialog
        
        # 使用集群列表中的 USV
        usv_list = self.list_manager.usv_cluster_list
        if not usv_list or len(usv_list) < 2:
            self.ui_utils.append_warning("编队模式至少需要 2 艘 USV 在集群列表中")
            QMessageBox.warning(self, "编队模式", 
                "编队模式至少需要 2 艘 USV 在集群列表中。\n"
                "请先将 USV 添加到集群列表。")
            return

        dialog = FormationDialog(usv_list, self)
        dialog.formation_confirmed.connect(self._on_formation_confirmed)
        dialog.exec_()

    def _on_formation_confirmed(self, group_configs: list):
        """编队配置确认后启动多编队（先检查 3D 载体是否已起飞至设定预高度）"""
        if getattr(self.task_manager, 'pre_start_validator', None) is not None:
            involved = []
            for g in (group_configs or []):
                if isinstance(g, dict):
                    if g.get('leader_id'):
                        involved.append(g['leader_id'])
                    involved.extend(g.get('follower_ids') or [])
            ok, reasons = self.task_manager.pre_start_validator(involved)
            if not ok:
                detail = "\n".join(f"• {r}" for r in reasons)
                warn_msg = f"3D 载体未达到设定起飞预高度或处于保护锁止，无法启动编队：\n{detail}"
                self.ui_utils.append_warning(warn_msg)
                QMessageBox.warning(self, "未达起飞预高度", warn_msg)
                return
        self.task_manager.start_formation(group_configs)
        # 编队启动后，stop 按钮切换为"停止编队"，集群按钮保持不变以便启动集群任务
        self.ui.stop_cluster_task_pushButton.setText("停止编队")
        # 编队产生状态提示
        from .formation_controller import FormationType
        type_names = {0: "人字形", 1: "横排一字形", 2: "菱形", 3: "三角形", 4: "纵列一字形", 5: "S形", 6: "护卫"}
        n_groups = len(group_configs)
        total_usvs = sum(1 + len(g.get('follower_ids', [])) for g in group_configs)
        leader_ids = [g.get('leader_id', '') for g in group_configs]
        follower_ids = []
        for g in group_configs:
            follower_ids.extend(g.get('follower_ids', []))

        if n_groups == 1:
            cfg = group_configs[0]
            ft_name = type_names.get(cfg.get('formation_type', 0), '未知')
            self.ui_utils.append_info(
                f"✅ 编队已产生: {ft_name}\n"
                f"   领队: {cfg['leader_id']} (集群任务控制)\n"
                f"   跟随者: {', '.join(cfg.get('follower_ids', []))} (自动跟随)\n"
                f"   跟随者已排除在集群任务之外\n"
                f"   💡 请点击 cluster start 启动集群任务来驱动领队"
            )
        else:
            self.ui_utils.append_info(
                f"✅ 多编队已产生: {n_groups} 组, 共 {total_usvs} 艘\n"
                f"   领队: {', '.join(leader_ids)} (集群任务控制)\n"
                f"   {len(follower_ids)} 艘跟随者已排除在集群任务之外\n"
                f"   💡 请点击 cluster start 启动集群任务来驱动领队"
            )
        # 更新编队状态到 2D 绘图窗口
        if hasattr(self, 'usv_plot_window'):
            self.usv_plot_window.set_formation_info(leader_ids, follower_ids)

    def stop_formation_mode(self):
        """停止编队模式"""
        if self.task_manager._is_formation_active():
            self.ros_signal.formation_stop_request.emit()
            self.task_manager._formation_running = False
            self.task_manager._formation_config = None
            self.task_manager._update_status("⏹ 编队已解散", "stopped")
            # 恢复 stop 按钮文本为原始状态
            self.ui.stop_cluster_task_pushButton.setText("cluster stop")
            self.ui_utils.append_info("❌ 编队已解散，所有 USV 已恢复集群任务参与")
            # 清除绘图窗口的编队信息
            if hasattr(self, 'usv_plot_window'):
                self.usv_plot_window.set_formation_info([], [])
        else:
            self.ui_utils.append_info("当前没有正在运行的编队")

    def _switch_formation_type(self, formation_type: int):
        """运行中切换编队队形"""
        if self.task_manager._is_formation_active():
            self.ros_signal.formation_type_change.emit(formation_type)
            type_names = {0: "人字形", 1: "横排一字形", 2: "菱形", 3: "三角形", 4: "纵列一字形", 5: "S形", 6: "护卫"}
            self.ui_utils.append_info(f"编队队形切换为: {type_names.get(formation_type, '未知')}")
        else:
            self.ui_utils.append_warning("编队未运行，无法切换队形")

    def _adjust_formation_spacing(self):
        """运行中调整编队间距（应用到所有活跃组）"""
        if not self.task_manager._is_formation_active():
            self.ui_utils.append_warning("编队未运行，无法调整间距")
            return
        from PyQt5.QtWidgets import QDialog, QFormLayout, QDoubleSpinBox, QDialogButtonBox
        dlg = QDialog(self)
        dlg.setWindowTitle("调整编队间距 (所有活跃组)")
        layout = QFormLayout(dlg)
        spin_along = QDoubleSpinBox()
        spin_along.setRange(0.5, 10.0)
        spin_along.setSingleStep(0.1)
        spin_along.setSuffix(" m")
        # 从第一个组配置取初始值
        init_along = 1.0
        init_cross = 1.0
        if self.task_manager._formation_config and isinstance(self.task_manager._formation_config, list) and len(self.task_manager._formation_config) > 0:
            init_along = self.task_manager._formation_config[0].get('spacing_along', 1.0)
            init_cross = self.task_manager._formation_config[0].get('spacing_cross', 1.0)
        spin_along.setValue(init_along)
        spin_cross = QDoubleSpinBox()
        spin_cross.setRange(0.5, 10.0)
        spin_cross.setSingleStep(0.1)
        spin_cross.setSuffix(" m")
        spin_cross.setValue(init_cross)
        layout.addRow("前后间距:", spin_along)
        layout.addRow("左右间距:", spin_cross)
        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(dlg.accept)
        buttons.rejected.connect(dlg.reject)
        layout.addRow(buttons)
        if dlg.exec_() == QDialog.Accepted:
            along = spin_along.value()
            cross = spin_cross.value()
            self.ros_signal.formation_spacing_change.emit(along, cross)
            # 更新所有组配置缓存
            if self.task_manager._formation_config and isinstance(self.task_manager._formation_config, list):
                for cfg in self.task_manager._formation_config:
                    cfg['spacing_along'] = along
                    cfg['spacing_cross'] = cross
            self.ui_utils.append_info(f"所有编队组间距已调整: 前后={along:.1f}m, 左右={cross:.1f}m")
    
    def _handle_formation_status_update(self, status_info: dict):
        """处理编队状态更新"""
        self.task_manager.update_formation_status(status_info)
        if status_info.get('status') == 'stopped':
            # 编队停止后恢复 stop 按钮文本
            self.ui.stop_cluster_task_pushButton.setText("cluster stop")

    def _handle_cluster_progress_update(self, progress_info):
        """处理集群任务进度更新并同步按钮文本"""
        # 当多任务队列正在运行时，由 MissionQueueManager 直接管理 task_manager 状态
        # 跳过 update_progress 避免过时的 'completed' 信号覆盖新启动任务的状态
        if hasattr(self, 'mission_queue_manager') and self.mission_queue_manager.is_running:
            # 仍然更新集群状态标签（不更新按钮文本和task_manager状态）
            state = progress_info.get('state', 'unknown')
            current_step = progress_info.get('current_step', 0)
            total_steps = progress_info.get('total_steps', 0)
            acked_usvs = progress_info.get('acked_usvs', 0)
            total_usvs = progress_info.get('total_usvs', 0)
            state_label_map = {
                'running': '运行中',
                'paused': '已暂停',
                'completed': '已完成',
                'idle': '空闲',
            }
            state_label_cn = state_label_map.get(state, state)
            if state == 'running':
                label_text = f"🚀 {state_label_cn}: 第 {current_step} / {total_steps} 步 | {acked_usvs}/{total_usvs} 艘"
                style_css = self.task_manager.STATUS_STYLES.get('running')
                self.task_manager._update_status(label_text, style_css)
        else:
            self.task_manager.update_progress(progress_info)
            self.ui.send_cluster_point_pushButton.setText(self.task_manager.get_button_text())
        self._sync_hud_task_buttons()
        
        # 更新科幻仪表盘
        if hasattr(self, 'mission_dashboard'):
            self._update_mission_dashboard(progress_info)

    # ============== 离群目标点命令 ==============
    def send_departed_point_command(self):
        """发送离群目标点命令"""
        x = self.ui.set_departed_x_doubleSpinBox.value()
        y = self.ui.set_departed_y_doubleSpinBox.value()
        z = 0.0
        if hasattr(self.ui, 'set_departed_z_doubleSpinBox'):
            z = self.ui.set_departed_z_doubleSpinBox.value()
        
        departed_target_list = []
        for usv_item in self.list_manager.usv_departed_list:
            if isinstance(usv_item, dict):
                usv_id = usv_item.get('namespace')
                if usv_id:
                    self.ros_signal.nav_status_update.emit(usv_id, "执行中")
                    departed_target_list.append({
                        'usv_id': usv_id,
                        'position': {'x': x, 'y': y, 'z': z},
                        'yaw': 0.0
                    })
        
        self.ros_signal.departed_target_point_command.emit(departed_target_list)
        self.ui_utils.append_info(f"发送离群目标点: x={x}, y={y}, z={z} 到 {len(departed_target_list)} 个USV")
    
    # ============== 集群列表管理 ==============
    def add_cluster_command(self):
        """将选中的离群USV添加到集群列表"""
        usv_info = self.table_manager.get_selected_usv_info(is_cluster=False)
        if usv_info:
            if self.list_manager.add_to_cluster(usv_info):
                # 更新表格显示
                self.table_manager.update_cluster_table(
                    self.list_manager.usv_cluster_list,
                    self.state_handler.usv_nav_status
                )
                self.table_manager.update_departed_table(
                    self.list_manager.usv_departed_list,
                    self.state_handler.usv_nav_status
                )
                # 移除确认对话框，直接在info窗口输出
                self.ui_utils.append_info(f"✅ 设备 {usv_info['namespace']} 已添加到集群列表")
                self._update_hud_fleet_badges()
        else:
            self.ui_utils.append_info("请先选择一行")
    
    def quit_cluster_command(self):
        """将选中的集群USV移到离群列表"""
        usv_info = self.table_manager.get_selected_usv_info(is_cluster=True)
        if usv_info:
            if self.list_manager.remove_from_cluster(usv_info):
                # 更新表格显示
                self.table_manager.update_cluster_table(
                    self.list_manager.usv_cluster_list,
                    self.state_handler.usv_nav_status
                )
                self.table_manager.update_departed_table(
                    self.list_manager.usv_departed_list,
                    self.state_handler.usv_nav_status
                )
                # 移除确认对话框，直接在info窗口输出
                self.ui_utils.append_info(f"✅ 设备 {usv_info['namespace']} 已添加到离群列表")
                self._update_hud_fleet_badges()
        else:
            self.ui_utils.append_info("请先选择一行")
    
    # ============== USV 集群启动 ==============
    def launch_usv_fleet(self):
        """启动 USV 集群启动器对话框"""
        try:
            # 查找工作空间路径（兼容 install 与 --symlink-install 下的 src）
            current_file = os.path.abspath(__file__)
            search_path = current_file
            workspace_path = None
            
            for _ in range(10):
                search_path = os.path.dirname(search_path)
                if os.path.basename(search_path) in ('install', 'src'):
                    workspace_path = os.path.dirname(search_path)
                    break
            
            if workspace_path is None:
                workspace_path = os.path.expanduser('~/usv_workspace')
            
            # 打开 USV 集群启动器对话框（非模态）
            # 如果已经打开，则显示并激活窗口
            if hasattr(self, '_usv_fleet_launcher') and self._usv_fleet_launcher is not None:
                if self._usv_fleet_launcher.isMinimized():
                    self._usv_fleet_launcher.showNormal()
                else:
                    self._usv_fleet_launcher.show()
                self._usv_fleet_launcher.raise_()
                self._usv_fleet_launcher.activateWindow()
            else:
                # 创建新窗口（非模态），成功显示后再保存引用，避免异常留下无效实例
                launcher = UsvFleetLauncher(self, workspace_path)
                try:
                    if hasattr(self, 'style_manager') and hasattr(launcher, 'set_theme'):
                        launcher.set_theme(self.style_manager.current_theme)
                    launcher.show()  # 使用 show() 而非 exec_()，允许同时操作主界面
                    self._usv_fleet_launcher = launcher
                except Exception:
                    launcher.close()
                    raise
            
        except Exception as e:
            self.ui_utils.append_info(f"❌ 打开 USV 集群启动器失败: {e}")
            QMessageBox.critical(
                self,
                "错误",
                f"打开 USV 集群启动器时发生错误:\n{e}"
            )
    
    # ============== 坐标系设置命令 ==============
    def set_area_offset_command(self):
        """设置任务坐标系偏移量（Area Center）"""
        try:
            # 获取当前的偏移量（优先使用已保存的值）
            current_offset = getattr(self, 'current_area_offset', {'x': 0.0, 'y': 0.0, 'z': 0.0, 'angle': 0})
            
            # 显示对话框
            dialog = AreaOffsetDialog(self, current_offset)
            if dialog.exec_() == QDialog.Accepted:
                new_offset = dialog.get_offset()
                # 发送更新信号到ROS节点
                self.ros_signal.update_area_center.emit(new_offset)
                self.ui_utils.append_info(
                    f"已更新任务坐标系偏移量: X={new_offset['x']:.2f}m, "
                    f"Y={new_offset['y']:.2f}m, Z={new_offset['z']:.2f}m, "
                    f"Angle={new_offset['angle']}°"
                )
        except Exception as e:
            self.ui_utils.append_info(f"设置坐标偏移量时发生错误: {e}")
    
    def get_selected_usv_position(self):
        """
        获取当前选中USV的位置信息
        供AreaOffsetDialog调用以实现一键获取当前USV位置
        
        Returns:
            dict: 包含位置信息的字典 {'x': float, 'y': float, 'z': float, 'usv_id': str}
                  如果没有选中USV或无法获取位置，返回None
        """
        try:
            # 先尝试从集群表格获取选中USV
            usv_info = self.table_manager.get_selected_usv_info(is_cluster=True)
            
            # 如果集群表格没有选中，再尝试从离群表格获取
            if usv_info is None:
                usv_info = self.table_manager.get_selected_usv_info(is_cluster=False)
            
            # 如果两个表格都没有选中，返回None
            if usv_info is None:
                return None
            
            usv_id = usv_info.get('namespace')
            if not usv_id:
                return None
            
            # 从state_handler的缓存中获取USV完整状态信息
            usv_state = self.state_handler._usv_state_cache.get(usv_id)
            if usv_state is None:
                return None
            
            # 提取位置信息
            position = usv_state.get('position', {})
            if not isinstance(position, dict):
                return None
            
            return {
                'x': position.get('x', 0.0),
                'y': position.get('y', 0.0),
                'z': position.get('z', 0.0),
                'usv_id': usv_id
            }
            
        except Exception as e:
            self.ui_utils.append_warning(f"获取USV位置失败: {e}")
            return None
    
    # ============== LED传染模式开关 ==============
    def toggle_led_infection_mode(self):
        """切换LED传染模式开关"""
        is_enabled = self.action_led_infection_mode.isChecked()
        self.ros_signal.led_infection_mode_changed.emit(is_enabled)
        status_text = "已开启" if is_enabled else "已关闭"
        # 移除确认对话框，直接在info窗口输出
        self.ui_utils.append_info(f"✅ LED传染模式{status_text}")

    def toggle_led_rainbow_cycle(self):
        """切换LED彩虹循环并更新按钮文本"""
        is_active = self.command_handler.led_color_switching()
        new_label = "停止彩虹" if is_active else "彩虹循环"
        self.ui.led1_pushButton.setText(new_label)

    def trigger_led_random_color(self):
        """触发随机颜色并确保停止彩虹循环"""
        self.command_handler.led_random_color()
        self.ui.led1_pushButton.setText("彩虹循环")

    def trigger_led_select_color(self):
        """弹出颜色选择器并确保停止彩虹循环"""
        self.command_handler.led_select_color(self)
        self.ui.led1_pushButton.setText("彩虹循环")

    def stop_all_led_effects(self):
        """停止所有LED效果并重置按钮文本"""
        self.command_handler.led_off()
        self.ui.led1_pushButton.setText("彩虹循环")
    
    # ============== 导航反馈处理 ==============
    def clear_navigation_feedback_table(self):
        """清空导航反馈列表"""
        self.nav_feedback_table.setRowCount(0)
        self._nav_feedback_row_map.clear()
    
    def remove_usv_from_feedback_table(self, usv_id):
        """
        从导航反馈列表中移除指定 USV 的行
        
        Args:
            usv_id: 要移除的 USV 标识符
        """
        if usv_id in self._nav_feedback_row_map:
            row = self._nav_feedback_row_map[usv_id]
            self.nav_feedback_table.removeRow(row)
            del self._nav_feedback_row_map[usv_id]
            # 更新其他 USV 的行索引
            for uid, r in self._nav_feedback_row_map.items():
                if r > row:
                    self._nav_feedback_row_map[uid] = r - 1
    
    def _handle_nav_status_for_feedback_table(self, usv_id, status):
        """
        根据导航状态更新反馈表格
        
        当导航状态变为 "已停止" 时，从反馈表格中移除该 USV
        
        Args:
            usv_id: USV 标识符
            status: 导航状态字符串
        """
        if status == "已停止":
            self.remove_usv_from_feedback_table(usv_id)
        
    def handle_navigation_feedback(self, usv_id, feedback):
        """
        处理导航反馈信息，更新到表格中（科幻增强版）
        """
        # 检查是否已有该 USV 的行
        if usv_id not in self._nav_feedback_row_map:
            row = self.nav_feedback_table.rowCount()
            self.nav_feedback_table.insertRow(row)
            self._nav_feedback_row_map[usv_id] = row
            
            # 0. 状态 (STATUS) - 初始为等待
            status_item = QTableWidgetItem("●")
            status_item.setTextAlignment(Qt.AlignCenter)
            status_item.setForeground(QColor("#ff9800")) # 橙色
            self.nav_feedback_table.setItem(row, 0, status_item)
            
            # 1. ID
            id_item = QTableWidgetItem(usv_id)
            id_item.setTextAlignment(Qt.AlignCenter)
            id_item.setForeground(QColor(self._get_theme_fg_color('cyan')))
            self.nav_feedback_table.setItem(row, 1, id_item)
        
        row = self._nav_feedback_row_map[usv_id]
        dist = feedback.distance_to_goal
        abs_err = abs(feedback.heading_error)

        # 按机架读取当前生效的到达判定阈值（替代旧版写死 1.5m）
        reach_thr = 1.5
        try:
            if hasattr(self, 'ros_node') and self.ros_node is not None and hasattr(self.ros_node, 'get_effective_arrival_thresholds'):
                reach_thr, _ = self.ros_node.get_effective_arrival_thresholds(usv_id)
            elif hasattr(self, 'state_handler'):
                st_cached = self.state_handler._usv_state_cache.get(usv_id, {}) or {}
                reach_thr = float(st_cached.get('reach_xy_threshold') or st_cached.get('nav_arrival_threshold') or 1.5)
        except Exception:
            reach_thr = 1.5
        
        # 更新状态颜色
        status_item = self.nav_feedback_table.item(row, 0)
        if dist < reach_thr:
            status_item.setText("✔")
            status_item.setForeground(QColor("#4caf50")) # 绿色
        elif abs_err > 30.0:
            status_item.setText("⚠")
            status_item.setForeground(QColor("#f44336")) # 红色
        else:
            status_item.setText("●")
            status_item.setForeground(QColor(self._get_theme_fg_color('cyan'))) # 青色
            
        # 2. 目标ID (TARGET)
        # 优先显示 Step 数值（S-xx），如果是单点导航则显示 Goal ID (T-xx)
        target_val = getattr(feedback, 'step', 0)
        if target_val > 0:
            display_str = f"S-{target_val:02d}"
        else:
            display_str = f"T-{feedback.goal_id:02d}"
            
        goal_item = QTableWidgetItem(display_str)
        goal_item.setTextAlignment(Qt.AlignCenter)
        self.nav_feedback_table.setItem(row, 2, goal_item)
        
        # 3. 距离 (DISTANCE) - 使用进度条展示接近程度
        # 假设 30m 为满量程，越近进度条越满
        max_dist = 30.0
        progress_val = int(max(0, min(100, (1.0 - dist / max_dist) * 100)))
        
        bar = self.nav_feedback_table.cellWidget(row, 3)
        if not isinstance(bar, QProgressBar):
            bar = QProgressBar()
            bar.setRange(0, 100)
            bar.setTextVisible(True)
            if self._is_dark_theme():
                bar.setStyleSheet("""
                    QProgressBar {
                        border: 1px solid #333;
                        border-radius: 2px;
                        background-color: #0a0a0a;
                        text-align: center;
                        color: #ffffff;
                        font-size: 10pt;
                        height: 18px;
                    }
                    QProgressBar::chunk {
                        background-color: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #004e92, stop:1 #00f2ff);
                    }
                """)
            else:
                bar.setStyleSheet("""
                    QProgressBar {
                        border: 1px solid #cccccc;
                        border-radius: 2px;
                        background-color: #f0f0f0;
                        text-align: center;
                        color: #333333;
                        font-size: 10pt;
                        height: 18px;
                    }
                    QProgressBar::chunk {
                        background-color: qlineargradient(x1:0, y1:0, x2:1, y2:0, stop:0 #4da6ff, stop:1 #0078d7);
                    }
                """)
            self.nav_feedback_table.setCellWidget(row, 3, bar)
        
        bar.setValue(progress_val)
        bar.setFormat(f"{dist:.1f}m")
        # 触发高亮动画：当进入机架到达阈值圈（dist < reach_thr）或进度接近满值时，高亮渐变持续 3 秒
        try:
            if dist < reach_thr or progress_val >= 99:
                # 如果已有正在进行的高亮，重启它以保证可见性
                existing = self._nav_feedback_highlight.get(usv_id)
                if existing:
                    try:
                        existing['anim'].stop()
                        existing['overlay'].deleteLater()
                    except Exception:
                        pass
                    self._nav_feedback_highlight.pop(usv_id, None)
                self._trigger_progress_highlight(row, usv_id)
        except Exception:
            pass
        
        # 4. 航向误差 (HEADING ERR)
        dir_sym = "◀" if feedback.heading_error > 0 else "▶"
        if abs_err < 5.0: dir_sym = "◈"
        
        yaw_item = QTableWidgetItem(f"{dir_sym} {abs_err:.1f}°")
        yaw_item.setTextAlignment(Qt.AlignCenter)
        if abs_err > 30.0:
            yaw_item.setForeground(QColor("#f44336"))
        elif abs_err > 15.0:
            yaw_item.setForeground(QColor("#ff9800"))
        else:
            yaw_item.setForeground(QColor("#4caf50"))
        self.nav_feedback_table.setItem(row, 4, yaw_item)
        
        # 5. ETA
        eta = feedback.estimated_time
        eta_str = f"{int(eta)}s" if eta > 0 else "--"
        eta_item = QTableWidgetItem(eta_str)
        eta_item.setTextAlignment(Qt.AlignCenter)
        if 0 < eta < 10:
            eta_item.setForeground(QColor(self._get_theme_fg_color('cyan')))
        self.nav_feedback_table.setItem(row, 5, eta_item)

        # 6-7. 避让特征（最近邻距离 + 风险等级）
        nn_distance, nn_usv_id, risk_label, risk_color = self._compute_avoidance_metrics(usv_id)

        if nn_distance is None:
            nn_text = "--"
        else:
            nn_text = f"{nn_distance:.2f}m ({nn_usv_id})" if nn_usv_id else f"{nn_distance:.2f}m"

        nn_item = QTableWidgetItem(nn_text)
        nn_item.setTextAlignment(Qt.AlignCenter)
        nn_item.setForeground(risk_color)
        self.nav_feedback_table.setItem(row, 6, nn_item)

        risk_item = QTableWidgetItem(risk_label)
        risk_item.setTextAlignment(Qt.AlignCenter)
        risk_item.setForeground(risk_color)
        self.nav_feedback_table.setItem(row, 7, risk_item)

        cpa_distance, tcpa_seconds, cpa_color = self._compute_cpa_tcpa(usv_id, nn_usv_id)

        cpa_text = "--" if cpa_distance is None else f"{cpa_distance:.2f}m"
        cpa_item = QTableWidgetItem(cpa_text)
        cpa_item.setTextAlignment(Qt.AlignCenter)
        cpa_item.setForeground(cpa_color)
        self.nav_feedback_table.setItem(row, 8, cpa_item)

        tcpa_text = "--" if tcpa_seconds is None else f"{tcpa_seconds:.1f}s"
        tcpa_item = QTableWidgetItem(tcpa_text)
        tcpa_item.setTextAlignment(Qt.AlignCenter)
        tcpa_item.setForeground(cpa_color)
        self.nav_feedback_table.setItem(row, 9, tcpa_item)

    def _compute_avoidance_metrics(self, usv_id):
        """基于当前异构集群三维状态计算最近邻欧氏距离 (3D) 与避让风险等级。"""
        default_color = QColor("#9e9e9e")
        try:
            if not hasattr(self, 'ros_node') or self.ros_node is None:
                return None, None, "N/A", default_color

            usv_states = getattr(self.ros_node, 'usv_states', {}) or {}
            own_state = usv_states.get(usv_id)
            if not own_state:
                return None, None, "N/A", default_color

            own_pos = own_state.get('position', {})
            own_x = float(own_pos.get('x'))
            own_y = float(own_pos.get('y'))
            own_z = float(own_pos.get('z', 0.0))

            min_dist = None
            nearest_usv = None
            for other_id, other_state in usv_states.items():
                if other_id == usv_id:
                    continue
                other_pos = (other_state or {}).get('position', {})
                if 'x' not in other_pos or 'y' not in other_pos:
                    continue
                ox = float(other_pos.get('x'))
                oy = float(other_pos.get('y'))
                oz = float(other_pos.get('z', 0.0))
                dist = math.sqrt((own_x - ox) ** 2 + (own_y - oy) ** 2 + (own_z - oz) ** 2)
                if min_dist is None or dist < min_dist:
                    min_dist = dist
                    nearest_usv = other_id

            if min_dist is None:
                return None, None, "N/A", default_color

            # 与当前参数基线一致：apf_safe_distance = 1.0m
            safe_distance = 1.0
            caution_distance = 1.5
            if min_dist <= safe_distance:
                return min_dist, nearest_usv, "DANGER", QColor("#f44336")
            if min_dist <= caution_distance:
                return min_dist, nearest_usv, "CAUTION", QColor("#ff9800")
            return min_dist, nearest_usv, "SAFE", QColor("#4caf50")
        except Exception:
            return None, None, "N/A", default_color

    def _compute_cpa_tcpa(self, usv_id, neighbor_usv_id):
        """计算当前载具相对最近邻载具的三维 CPA/TCPA。"""
        default_color = QColor("#9e9e9e")
        try:
            if not neighbor_usv_id:
                return None, None, default_color
            if not hasattr(self, 'ros_node') or self.ros_node is None:
                return None, None, default_color

            usv_states = getattr(self.ros_node, 'usv_states', {}) or {}
            own_state = usv_states.get(usv_id)
            nbr_state = usv_states.get(neighbor_usv_id)
            if not own_state or not nbr_state:
                return None, None, default_color

            own_pos = own_state.get('position', {})
            nbr_pos = nbr_state.get('position', {})
            own_vel = (own_state.get('velocity', {}) or {}).get('linear', {})
            nbr_vel = (nbr_state.get('velocity', {}) or {}).get('linear', {})

            ox = float(own_pos.get('x'))
            oy = float(own_pos.get('y'))
            oz = float(own_pos.get('z', 0.0))
            nx = float(nbr_pos.get('x'))
            ny = float(nbr_pos.get('y'))
            nz = float(nbr_pos.get('z', 0.0))
            ovx = float(own_vel.get('x', 0.0))
            ovy = float(own_vel.get('y', 0.0))
            ovz = float(own_vel.get('z', 0.0))
            nvx = float(nbr_vel.get('x', 0.0))
            nvy = float(nbr_vel.get('y', 0.0))
            nvz = float(nbr_vel.get('z', 0.0))

            # 三维相对运动：r = own - neighbor, v = own_vel - neighbor_vel
            rx = ox - nx
            ry = oy - ny
            rz = oz - nz
            rvx = ovx - nvx
            rvy = ovy - nvy
            rvz = ovz - nvz

            v2 = rvx * rvx + rvy * rvy + rvz * rvz
            if v2 < 1e-6:
                cpa_dist = math.sqrt(rx * rx + ry * ry + rz * rz)
                cpa_color = QColor("#f44336") if cpa_dist <= 1.0 else (QColor("#ff9800") if cpa_dist <= 1.5 else QColor("#4caf50"))
                return cpa_dist, None, cpa_color

            tcpa = -(rx * rvx + ry * rvy + rz * rvz) / v2
            if tcpa < 0.0:
                tcpa = 0.0

            cpa_rx = rx + rvx * tcpa
            cpa_ry = ry + rvy * tcpa
            cpa_rz = rz + rvz * tcpa
            cpa_dist = math.sqrt(cpa_rx * cpa_rx + cpa_ry * cpa_ry + cpa_rz * cpa_rz)

            if cpa_dist <= 1.0:
                cpa_color = QColor("#f44336")
            elif cpa_dist <= 1.5:
                cpa_color = QColor("#ff9800")
            else:
                cpa_color = QColor("#4caf50")

            return cpa_dist, tcpa, cpa_color
        except Exception:
            return None, None, default_color

    def _trigger_progress_highlight(self, row, usv_id):
        """
        在指定行的进度条上方显示一个渐变高亮覆盖，并在 3 秒内淡出。
        使用 QGraphicsOpacityEffect + QPropertyAnimation 控制透明度。
        """
        try:
            print(f"[DEBUG] _trigger_progress_highlight start: usv_id={usv_id}, row={row}")
            bar = self.nav_feedback_table.cellWidget(row, 3)
            if bar is None:
                return

            # 创建容器 widget（用于承载发光效果），并在其内部创建实际可渐隐的 child
            container = QWidget(bar)
            container.setAttribute(Qt.WA_TransparentForMouseEvents)
            container.setObjectName(f"nav_highlight_container_{usv_id}")
            container.setGeometry(bar.rect())
            container.setStyleSheet("background:transparent;")
            container.show()
            container.raise_()

            child = QWidget(container)
            child.setAttribute(Qt.WA_TransparentForMouseEvents)
            child.setObjectName(f"nav_highlight_child_{usv_id}")
            child.setGeometry(container.rect())
            # 根据主题选择描边颜色
            palette = self.palette()
            bg_color = palette.color(QPalette.Window)
            is_light = bg_color.lightness() > 128
            border_col = 'rgba(0,0,0,80)' if is_light else 'rgba(255,255,255,60)'
            child.setStyleSheet(self._make_highlight_stylesheet(border_col))
            child.show()

            # 给 child 添加透明度效果并对其进行动画（fade out）
            opacity_effect = QGraphicsOpacityEffect(child)
            child.setGraphicsEffect(opacity_effect)

            anim = QPropertyAnimation(opacity_effect, b"opacity", self)
            anim.setDuration(self.NAV_HIGHLIGHT_DURATION_MS)
            anim.setStartValue(1.0)
            anim.setEndValue(0.0)
            anim.setEasingCurve(QEasingCurve.InOutQuad)

            def _on_finished():
                try:
                    container.deleteLater()
                except Exception:
                    pass
                print(f"[DEBUG] _trigger_progress_highlight finished: usv_id={usv_id}")
                self._nav_feedback_highlight.pop(usv_id, None)

            anim.finished.connect(_on_finished)

            # 当 progress bar 改变尺寸时，保持 container/child 尺寸一致
            def _on_bar_resize():
                try:
                    rect = bar.rect()
                    container.setGeometry(rect)
                    child.setGeometry(container.rect())
                except Exception:
                    pass

            # 连接到 bar 的 resize 事件：使用属性替换法绑定
            bar.resizeEvent = (lambda ev, old=bar.resizeEvent: (old(ev), _on_bar_resize()))

            # 给 container 添加发光/描边效果（不影响 child 的透明度动画）
            try:
                glow = QGraphicsDropShadowEffect(container)
                glow.setOffset(0, 0)
                glow.setBlurRadius(30)
                glow.setColor(QColor(0, 0, 0, 160) if is_light else QColor(255, 160, 80, 200))
                container.setGraphicsEffect(glow)
            except Exception:
                pass

            # 保存引用以避免被回收
            self._nav_feedback_highlight[usv_id] = {'anim': anim, 'container': container, 'child': child}
            anim.start()
        except Exception:
            pass

    def _make_highlight_stylesheet(self, border_color=None):
        """
        根据当前主题返回一个渐变背景样式，用于 overlay。
        """
        # 使用 RGBA 值插入到 qss 字符串
        s1 = f"rgba({self.NAV_HIGHLIGHT_START.red()},{self.NAV_HIGHLIGHT_START.green()},{self.NAV_HIGHLIGHT_START.blue()},{self.NAV_HIGHLIGHT_START.alpha()})"
        s2 = f"rgba({self.NAV_HIGHLIGHT_END.red()},{self.NAV_HIGHLIGHT_END.green()},{self.NAV_HIGHLIGHT_END.blue()},{self.NAV_HIGHLIGHT_END.alpha()})"
        b = f"border:1px solid {border_color};" if border_color else ""
        return (
            "background: qlineargradient(x1:0,y1:0,x2:1,y2:0, "
            f"stop:0 {s1}, stop:1 {s2});"
            "border-radius: 3px;"
            f"{b}"
        )

    def _apply_glow_effect(self, widget, is_light_theme: bool):
        """
        为 overlay 添加发光/描边效果。浅色主题使用深色半透明 glow，深色主题使用亮色 glow。
        """
        try:
            glow = QGraphicsDropShadowEffect(widget)
            glow.setOffset(0, 0)
            glow.setBlurRadius(18)
            if is_light_theme:
                glow.setColor(QColor(0, 120, 215, 160))
            else:
                glow.setColor(QColor(255, 160, 80, 200))
            widget.setGraphicsEffect(glow)
        except Exception:
            pass
    
    # ============== UI辅助方法 ==============
    def show_usv_plot_window(self):
        """聚焦到主界面 3D 态势反馈视图并切换为 3D 模式"""
        if hasattr(self, 'usv_plot_window') and self.usv_plot_window:
            self.usv_plot_window.set_view_mode('3d')
            self.raise_()
            self.activateWindow()
    
    def update_selected_table_row(self):
        """更新选中行数据"""
        self.ui_utils.update_selected_table_row(self.table_manager, self.state_handler)
    
    def update_usv_info_display(self, is_cluster=True):
        """
        更新USV详细信息显示（由表格选择改变时调用）
        
        Args:
            is_cluster: True表示从集群表格选择，False表示从离群表格选择
        """
        # 保存当前选择的表格类型
        self._current_selected_table = 'cluster' if is_cluster else 'departed'
        
        # 刷新显示
        self._refresh_selected_usv_info()
    
    def _refresh_selected_usv_info(self):
        """
        刷新当前选中USV的详细信息（由状态更新定时器调用）
        
        该方法会根据当前选中的表格和行，实时更新USV信息面板
        """
        try:
            # 确定当前选中的是哪个表格
            is_cluster = getattr(self, '_current_selected_table', 'cluster') == 'cluster'
            
            # 获取选中的USV信息
            usv_info = self.table_manager.get_selected_usv_info(is_cluster)
            
            if not usv_info:
                # 没有选中时清空显示
                self.usv_info_panel.update_state(None)
                return
            
            # 获取 USV 的详细状态（实时从缓存中获取最新状态）
            namespace = usv_info.get('namespace')
            state = self.state_handler.get_usv_state(namespace)
            
            # 更新信息面板
            self.usv_info_panel.update_state(state)
                
        except Exception as e:
            # 出错时清空显示
            try:
                self.ui_utils.append_info(f"更新USV信息显示时出错: {e}")
            except Exception:
                pass
            self.usv_info_panel.update_state(None)
    
    def _refresh_selected_usv_navigation(self):
        """
        刷新当前选中USV的导航信息（由状态更新定时器调用）
        
        该方法会根据当前选中的表格和行，实时更新USV导航面板
        """
        try:
            # 确定当前选中的是哪个表格
            is_cluster = getattr(self, '_current_selected_table', 'cluster') == 'cluster'
            
            # 获取选中的USV信息
            usv_info = self.table_manager.get_selected_usv_info(is_cluster)
            
            if not usv_info:
                # 没有选中时清空显示
                self.usv_navigation_panel.update_navigation_state(None)
                return
            
            # 获取 USV 的详细状态（实时从缓存中获取最新状态）
            namespace = usv_info.get('namespace')
            state = self.state_handler.get_usv_state(namespace)
            
            # 获取导航反馈数据
            feedback = self.state_handler.get_usv_navigation_feedback(namespace)
            
            # 获取导航状态
            nav_status = self.state_handler.usv_nav_status.get(namespace, "空闲")
            
            # 更新导航面板
            self.usv_navigation_panel.update_navigation_state(state, feedback, nav_status)
                
        except Exception as e:
            # 出错时清空显示
            try:
                self.ui_utils.append_info(f"更新USV导航信息显示时出错: {e}")
            except Exception:
                pass
            self.usv_navigation_panel.update_navigation_state(None)

    def _handle_table_clicked(self, index, is_cluster):
        """处理表格单击事件，确保仅选中当前行并刷新详情"""
        try:
            table_view = self.ui.cluster_tableView if is_cluster else self.ui.departed_tableView
            if index is None or not index.isValid():
                return

            # 清理旧选择并强制选中当前行，避免残留多选状态
            selection_model = table_view.selectionModel()
            if selection_model is None:
                return
            selection_model.clearSelection()
            table_view.selectRow(index.row())

            # 记录当前表格并刷新详情
            self._current_selected_table = 'cluster' if is_cluster else 'departed'
            self._refresh_selected_usv_info()
        except Exception as exc:
            try:
                self.ui_utils.append_info(f"处理行选择时出错: {exc}")
            except Exception:
                pass
    
    def open_geofence_dialog(self):
        """打开电子围栏设置对话框"""
        dialog = GeofenceDialog(
            self,
            current_bounds=self.geofence_manager.rect,
            current_enabled=self.geofence_manager.enabled
        )
        if dialog.exec_() == QDialog.Accepted:
            bounds, enabled = dialog.get_settings()
            self.geofence_manager.set_bounds(bounds)
            self.geofence_manager.set_enabled(enabled)
            
            # 同步更新UI状态
            self._sync_geofence_ui(enabled)

    def toggle_geofence_from_menu(self, checked):
        """从菜单快速切换电子围栏状态"""
        if hasattr(self, 'geofence_manager'):
            self.geofence_manager.set_enabled(checked)
        # 同步复选框
        if hasattr(self, 'geofence_checkbox'):
            self.geofence_checkbox.blockSignals(True)
            self.geofence_checkbox.setChecked(checked)
            self.geofence_checkbox.blockSignals(False)
            
    def _sync_geofence_ui(self, enabled):
        """同步所有电子围栏相关的UI控件状态"""
        # 1. 菜单
        if hasattr(self, 'action_geofence_toggle'):
            self.action_geofence_toggle.blockSignals(True)
            self.action_geofence_toggle.setChecked(enabled)
            self.action_geofence_toggle.blockSignals(False)
        # 2. 主界面复选框
        if hasattr(self, 'geofence_checkbox'):
            self.geofence_checkbox.blockSignals(True)
            self.geofence_checkbox.setChecked(enabled)
            self.geofence_checkbox.blockSignals(False)

    # 已弃用：使用飞控 EKF 速度向量估计航向后，坐标系自动对齐，不再需要手动设置偏移角
    # def open_uwb_offset_dialog(self):
    #     """打开 UWB 坐标系偏移角设置对话框"""
    #     try:
    #         from .uwb_offset_dialog import UwbOffsetDialog
    #         from PyQt5.QtWidgets import QMessageBox
    #         
    #         # 获取在线 USV 列表
    #         online_usvs = self.list_manager.usv_online_list
    #         
    #         if not online_usvs:
    #             QMessageBox.warning(
    #                 self,
    #                 "无在线 USV",
    #                 "当前没有在线的 USV。\n"
    #                 "此功能需要连接到 USV 才能实时设置参数。\n\n"
    #                 "如需永久设置，请修改 usv_params.yaml 中的\n"
    #                 "coordinate_yaw_offset_deg 参数。"
    #             )
    #             return
    #         
    #         # 创建并显示对话框
    #         dialog = UwbOffsetDialog(online_usvs, self.ros_node, self)
    #         
    #         if dialog.exec_() == QDialog.Accepted:
    #             result = dialog.get_result()
    #             self.ui_utils.append_info(
    #                 f"🧭 UWB坐标系偏移角已设置: {result['offset_deg']:.1f}°"
    #             )
    #     
    #     except Exception as e:
    #         from PyQt5.QtWidgets import QMessageBox
    #         QMessageBox.critical(self, "错误", f"打开 UWB 偏移角设置对话框失败: {e}")
    #         self.ui_utils.append_info(f"❌ 打开 UWB 偏移角设置对话框失败: {e}")

    def open_set_home_dialog(self):
        """打开设置 Home Position 对话框"""
        try:
            from .set_home_dialog import SetHomeDialog
            from PyQt5.QtWidgets import QMessageBox
            
            # 获取在线 USV 列表
            online_usvs = self.list_manager.usv_online_list
            
            if not online_usvs:
                QMessageBox.warning(
                    self,
                    "无在线 USV",
                    "当前没有在线的 USV，无法设置 Home Position。\n"
                    "请确保至少有一艘 USV 在线后再试。"
                )
                return
            
            # 创建并显示对话框
            dialog = SetHomeDialog(online_usvs, self)
            
            if dialog.exec_() == QDialog.Accepted:
                # 获取对话框结果
                usv_namespace, use_current, coords = dialog.get_result()
                
                if usv_namespace:
                    # 发送设置 Home Position 信号
                    self.ros_signal.set_home_position.emit(usv_namespace, use_current, coords)
                    
                    if use_current:
                        self.ui_utils.append_info(
                            f"📍 已向 {usv_namespace} 发送设置 Home Position 命令（使用当前位置）"
                        )
                    else:
                        self.ui_utils.append_info(
                            f"📍 已向 {usv_namespace} 发送设置 Home Position 命令\n"
                            f"    坐标 (XYZ): {coords.get('x'):.2f}, {coords.get('y'):.2f}, {coords.get('z'):.2f}m"
                        )
                        # 更新 2D 地图上的 Home 图标
                        if hasattr(self, 'usv_plot_window'):
                            self.usv_plot_window.set_home_position(coords.get('x', 0.0), coords.get('y', 0.0))
        
        except Exception as e:
            from PyQt5.QtWidgets import QMessageBox
            QMessageBox.critical(self, "错误", f"打开设置 Home Position 对话框失败: {e}")
            self.ui_utils.append_info(f"❌ 打开设置 Home Position 对话框失败: {e}")

    def open_nav_arrival_threshold_dialog(self):
        """打开“到达阈值”设置对话框，并下发到 USV 端导航节点。"""
        try:
            if not hasattr(self, 'ros_node') or self.ros_node is None:
                QMessageBox.warning(self, "ROS 未就绪", "ROS 节点尚未初始化，无法下发到达阈值")
                return

            # 默认值：优先显示已选中机架的当前有效阈值，否则读取上次值或 1.5m
            usv_info = self.table_manager.get_selected_usv_info(is_cluster=True)
            if usv_info is None:
                usv_info = self.table_manager.get_selected_usv_info(is_cluster=False)
            selected_ns = usv_info.get('namespace') if isinstance(usv_info, dict) else None

            try:
                if selected_ns and hasattr(self.ros_node, 'get_effective_arrival_thresholds'):
                    default_val, _ = self.ros_node.get_effective_arrival_thresholds(selected_ns)
                else:
                    default_val = float(self.settings.value('nav_arrival_threshold_last', 1.5))
                    if default_val <= 0.0:
                        default_val = 1.5
            except Exception:
                default_val = 1.5

            value, ok = QInputDialog.getDouble(
                self,
                "设置到达阈值 (输入 0 恢复机架自适应默认)",
                "请输入到达阈值（米，输入 0.00 恢复按机架尺度自动匹配）\n"
                "机架默认：无人船 0.80m | 飞行球 1.50m | 仿生海豚 2.80m | 巨型飞艇 15.00m",
                value=default_val,
                min=0.0,
                max=100.0,
                decimals=2,
            )
            if not ok:
                return

            # 保存默认值
            try:
                if float(value) > 0.0:
                    self.settings.setValue('nav_arrival_threshold_last', float(value))
                self.settings.setValue('nav_auto_airframe_arrival_last', float(value) <= 0.0)
            except Exception:
                pass

            online_usvs = self.list_manager.usv_online_list
            online_ids = [u.get('namespace') for u in online_usvs if isinstance(u, dict) and u.get('namespace')]
            if not online_ids:
                QMessageBox.warning(self, "无在线 USV", "当前没有在线 USV，无法下发到达阈值")
                return

            if selected_ns:
                msg = QMessageBox(self)
                msg.setWindowTitle("选择应用范围")
                msg.setText(f"检测到已选中：{selected_ns}\n请选择将到达阈值应用到哪里：")
                btn_selected = msg.addButton(f"仅 {selected_ns}", QMessageBox.AcceptRole)
                btn_all = msg.addButton("全部在线 USV", QMessageBox.AcceptRole)
                btn_cancel = msg.addButton(QMessageBox.Cancel)
                msg.exec_()
                clicked = msg.clickedButton()
                if clicked is None or clicked == btn_cancel:
                    return

                if clicked == btn_selected:
                    target_ids = [selected_ns]
                elif clicked == btn_all:
                    target_ids = online_ids
                else:
                    return
            else:
                target_ids = online_ids

            ok_send = self.ros_node.set_nav_arrival_threshold(target_ids, float(value))
            if ok_send:
                if float(value) <= 0.0:
                    detail = ", ".join(
                        f"{uid}={self.ros_node.get_effective_arrival_thresholds(uid)[0]:.2f}m"
                        for uid in target_ids
                    )
                    self.ui_utils.append_info(
                        f"✅ 已恢复机架自适应到达阈值 → {len(target_ids)} 艘载具 ({detail})"
                    )
                else:
                    self.ui_utils.append_info(
                        f"✅ 已下发手动到达阈值 {float(value):.2f}m → {len(target_ids)} 艘载具: {', '.join(target_ids)}"
                    )
            else:
                self.ui_utils.append_warning("❌ 下发到达阈值失败（请检查 USV 是否已注册/桥接是否正常）")

        except Exception as e:
            QMessageBox.critical(self, "错误", f"设置到达阈值失败: {e}")
            try:
                self.ui_utils.append_warning(f"❌ 设置到达阈值失败: {e}")
            except Exception:
                pass

    def open_nav_settings_dialog(self):
        """打开导航参数设置对话框（平滑导航）"""
        try:
            if not hasattr(self, 'ros_node') or self.ros_node is None:
                QMessageBox.warning(self, "ROS 未就绪", "ROS 节点尚未初始化，无法下发导航参数")
                return

            # 获取上次的设置
            try:
                last_arrival = float(self.settings.value('nav_arrival_threshold_last', 1.5))
                if last_arrival <= 0.0:
                    last_arrival = 1.5
                last_auto = self.settings.value('nav_auto_airframe_arrival_last', True)
                if isinstance(last_auto, str):
                    last_auto = last_auto.lower() == 'true'
                last_switch = float(self.settings.value('nav_switch_threshold_last', 1.5))
                last_smooth = self.settings.value('nav_smooth_navigation_last', True)
                if isinstance(last_smooth, str):
                    last_smooth = last_smooth.lower() == 'true'
            except Exception:
                last_arrival = 1.5
                last_auto = True
                last_switch = 1.5
                last_smooth = True

            current_settings = {
                'auto_airframe_arrival': bool(last_auto),
                'nav_arrival_threshold': last_arrival,
                'switch_threshold': last_switch,
                'smooth_navigation': last_smooth
            }

            # 打开对话框
            dialog = NavSettingsDialog(self, current_settings)
            if dialog.exec_() != QDialog.Accepted:
                return

            settings = dialog.get_settings()

            # 保存设置
            try:
                self.settings.setValue('nav_auto_airframe_arrival_last', bool(settings.get('auto_airframe_arrival', True)))
                if float(settings.get('manual_arrival_value', 1.5)) > 0.0:
                    self.settings.setValue('nav_arrival_threshold_last', float(settings['manual_arrival_value']))
                self.settings.setValue('nav_switch_threshold_last', settings['switch_threshold'])
                self.settings.setValue('nav_smooth_navigation_last', settings['smooth_navigation'])
            except Exception:
                pass

            # 获取目标 USV 列表
            usv_info = self.table_manager.get_selected_usv_info(is_cluster=True)
            if usv_info is None:
                usv_info = self.table_manager.get_selected_usv_info(is_cluster=False)
            selected_ns = usv_info.get('namespace') if isinstance(usv_info, dict) else None

            online_usvs = self.list_manager.usv_online_list
            online_ids = [u.get('namespace') for u in online_usvs if isinstance(u, dict) and u.get('namespace')]
            if not online_ids:
                QMessageBox.warning(self, "无在线 USV", "当前没有在线 USV，无法下发导航参数")
                return

            # 选择应用范围
            if selected_ns:
                msg = QMessageBox(self)
                msg.setWindowTitle("选择应用范围")
                msg.setText(f"检测到已选中：{selected_ns}\n请选择将导航参数应用到哪里：")
                btn_selected = msg.addButton(f"仅 {selected_ns}", QMessageBox.AcceptRole)
                btn_all = msg.addButton("全部在线 USV", QMessageBox.AcceptRole)
                btn_cancel = msg.addButton(QMessageBox.Cancel)
                msg.exec_()
                clicked = msg.clickedButton()
                if clicked is None or clicked == btn_cancel:
                    return

                if clicked == btn_selected:
                    target_ids = [selected_ns]
                elif clicked == btn_all:
                    target_ids = online_ids
                else:
                    return
            else:
                target_ids = online_ids

            # 下发设置
            ok_send = self.ros_node.set_nav_settings(target_ids, settings)
            
            # 构建日志信息
            smooth_status = "启用" if settings['smooth_navigation'] else "禁用"
            arr_desc = (
                "机架自适应 (船0.8m / 球1.5m / 豚2.8m / 艇8.0m)"
                if float(settings['nav_arrival_threshold']) <= 0.0
                else f"{settings['nav_arrival_threshold']:.2f}m"
            )
            info_msg = (
                f"✅ 已下发导航参数 → {len(target_ids)} 艘 USV\n"
                f"   到达阈值: {arr_desc}\n"
                f"   切换阈值: {settings['switch_threshold']:.2f}m\n"
                f"   平滑导航: {smooth_status}"
            )
            
            if ok_send:
                self.ui_utils.append_info(info_msg)
            else:
                self.ui_utils.append_warning("⚠️ 部分参数下发失败（请检查 USV 是否已注册/桥接是否正常）")

        except Exception as e:
            QMessageBox.critical(self, "错误", f"设置导航参数失败: {e}")
            try:
                self.ui_utils.append_warning(f"❌ 设置导航参数失败: {e}")
            except Exception:
                pass
    
    def open_velocity_settings_dialog(self):
        """打开速度控制器参数设置对话框"""
        try:
            if not hasattr(self, 'ros_node') or self.ros_node is None:
                QMessageBox.warning(self, "ROS 未就绪", "ROS 节点尚未初始化，无法下发速度控制器参数")
                return

            # 获取上次的设置
            try:
                last_settings = {
                    'cruise_speed': float(self.settings.value('velocity_cruise_speed_last', 0.6)),
                    'max_angular_velocity': float(self.settings.value('velocity_max_angular_last', 0.5)),
                    'goal_tolerance': float(self.settings.value('velocity_goal_tolerance_last', 0.5)),
                    'switch_tolerance': float(self.settings.value('velocity_switch_tolerance_last', 1.5)),
                }
            except Exception:
                last_settings = None

            # 打开对话框
            dialog = VelocitySettingsDialog(self, last_settings)
            if dialog.exec_() != QDialog.Accepted:
                return

            settings = dialog.get_settings()

            # 保存设置
            try:
                self.settings.setValue('velocity_cruise_speed_last', settings['cruise_speed'])
                self.settings.setValue('velocity_max_angular_last', settings['max_angular_velocity'])
                self.settings.setValue('velocity_goal_tolerance_last', settings['goal_tolerance'])
                self.settings.setValue('velocity_switch_tolerance_last', settings['switch_tolerance'])
            except Exception:
                pass

            # 获取目标 USV 列表
            usv_info = self.table_manager.get_selected_usv_info(is_cluster=True)
            if usv_info is None:
                usv_info = self.table_manager.get_selected_usv_info(is_cluster=False)
            selected_ns = usv_info.get('namespace') if isinstance(usv_info, dict) else None

            online_usvs = self.list_manager.usv_online_list
            online_ids = [u.get('namespace') for u in online_usvs if isinstance(u, dict) and u.get('namespace')]
            if not online_ids:
                QMessageBox.warning(self, "无在线 USV", "当前没有在线 USV，无法下发速度控制器参数")
                return

            # 选择应用范围
            if selected_ns:
                msg = QMessageBox(self)
                msg.setWindowTitle("选择应用范围")
                msg.setText(f"检测到已选中：{selected_ns}\n请选择将速度控制器参数应用到哪里：")
                btn_selected = msg.addButton(f"仅 {selected_ns}", QMessageBox.AcceptRole)
                btn_all = msg.addButton("全部在线 USV", QMessageBox.AcceptRole)
                btn_cancel = msg.addButton(QMessageBox.Cancel)
                msg.exec_()
                clicked = msg.clickedButton()
                if clicked is None or clicked == btn_cancel:
                    return

                if clicked == btn_selected:
                    target_ids = [selected_ns]
                elif clicked == btn_all:
                    target_ids = online_ids
                else:
                    return
            else:
                target_ids = online_ids

            # 下发设置
            ok_send = self.ros_node.set_velocity_settings(target_ids, settings, from_user_dialog=True)
            
            # 构建日志信息
            info_msg = (
                f"✅ 已下发速度控制器参数 → {len(target_ids)} 艘 USV\n"
                f"   巡航速度: {settings['cruise_speed']:.2f} m/s\n"
                f"   最大角速度: {settings['max_angular_velocity']:.2f} rad/s\n"
                f"   到达阈值: {settings['goal_tolerance']:.2f} m"
            )
            
            if ok_send:
                self.ui_utils.append_info(info_msg)
            else:
                self.ui_utils.append_warning("⚠️ 部分参数下发失败（请检查 USV 是否已注册/桥接是否正常）")

        except Exception as e:
            QMessageBox.critical(self, "错误", f"设置速度控制器参数失败: {e}")
            try:
                self.ui_utils.append_warning(f"❌ 设置速度控制器参数失败: {e}")
            except Exception:
                pass
    
    def open_param_config_window(self):
        """
        打开参数配置窗口（串口直连模式）
        
        通过 USB 串口直接与飞控通信，不依赖 MAVROS。
        """
        try:
            from .param_window_serial import ParamWindowSerial
            
            # 检查是否已有串口参数窗口打开（并且窗口仍然有效）
            if (hasattr(self, '_param_window_serial') and 
                self._param_window_serial is not None and 
                not self._param_window_serial.isHidden()):
                # 窗口存在且未被关闭，激活它
                self._param_window_serial.activateWindow()
                self._param_window_serial.raise_()
                return
            
            # 创建新窗口
            self._param_window_serial = ParamWindowSerial(self)
            
            # 窗口关闭时清理引用（QMainWindow 使用 destroyed 信号）
            def on_window_closed():
                self._param_window_serial = None
            
            self._param_window_serial.destroyed.connect(on_window_closed)
            
            # 显示窗口
            self._param_window_serial.show()
            self.ui_utils.append_info("✅ 已打开串口参数配置窗口")
            
        except ImportError as e:
            from PyQt5.QtWidgets import QMessageBox
            QMessageBox.critical(
                self, "缺少依赖",
                f"串口参数模块加载失败:\n{e}\n\n"
                f"请安装 pymavlink 和 pyserial：\n"
                f"pip3 install pymavlink pyserial --break-system-packages"
            )
        except Exception as e:
            from PyQt5.QtWidgets import QMessageBox
            QMessageBox.critical(self, "错误", f"打开串口参数窗口失败: {e}")
            self.ui_utils.append_info(f"❌ 打开参数窗口失败: {e}")

    def closeEvent(self, event):
        """
        窗口关闭事件处理器
        
        在关闭地面站之前，先发送关闭命令到所有在线USV：
        1. 关闭LED灯光
        2. 停止声音
        3. 停止扭头动作
        
        然后接受关闭事件
        
        Args:
            event: QCloseEvent对象
        """
        # 保存窗口大小和位置并收起所有悬浮弹性面板
        self.settings.setValue("geometry", self.saveGeometry())
        for panel in getattr(self, 'elastic_panels', {}).values():
            try:
                panel.hide()
            except Exception:
                pass
        
        try:
            # 如果已经发送过关闭命令，直接接受关闭事件
            if self._shutdown_commands_sent:
                event.accept()
                return
            
            # 获取所有在线USV列表
            online_usvs = self.list_manager.usv_online_list
            
            if online_usvs:
                self.ui_utils.append_info("正在关闭所有USV外设（LED、声音、扭头）...")
                
                # 为所有在线USV发送关闭命令
                # 1. 关闭LED灯光
                try:
                    self.ros_signal.str_command.emit('led_off')
                except Exception as e:
                    print(f"发送LED关闭命令失败: {e}")
                
                # 2. 停止声音
                try:
                    self.ros_signal.str_command.emit('sound_stop')
                except Exception as e:
                    print(f"发送声音停止命令失败: {e}")
                
                # 3. 停止扭头动作
                try:
                    self.ros_signal.str_command.emit('neck_stop')
                except Exception as e:
                    print(f"发送扭头停止命令失败: {e}")
                
                self.ui_utils.append_info("已发送外设关闭命令")
                
                # 标记已发送关闭命令，避免重复发送
                self._shutdown_commands_sent = True
                
                # 等待短暂时间确保命令被发送
                # 使用QTimer的singleShot来避免阻塞GUI线程
                from PyQt5.QtCore import QTimer
                QTimer.singleShot(500, lambda: self.close())
                event.ignore()  # 暂时忽略关闭事件，等待500ms后再关闭
            else:
                # 没有在线USV，直接接受关闭事件
                event.accept()
                
        except Exception as e:
            # 发生错误时也允许关闭
            print(f"closeEvent处理出错: {e}")
            try:
                self.ui_utils.append_info(f"关闭前处理出错: {e}，将直接关闭")
            except Exception:
                pass
            event.accept()


def main(argv=None):
    """主函数"""
    # WSLg/Wayland 环境下优先使用 wayland 后端：
    # xcb(XWayland) 后端在 WSLg 下存在对话框闪烁/不重绘（需拖动才显示）问题，
    # wayland 后端经实测完全稳定（2026-07-10）。用户显式设置时不覆盖。
    if not os.environ.get("QT_QPA_PLATFORM") and os.environ.get("WAYLAND_DISPLAY"):
        os.environ["QT_QPA_PLATFORM"] = "wayland"
    app = QApplication(sys.argv)
    saved_lang = str(QSettings("USV_Team", "GroundStation").value("language", "zh") or "zh").lower()
    init_title = tr("app_title", saved_lang)
    app.setApplicationName(init_title)
    app.setApplicationDisplayName(init_title)
    ros_signal = ROSSignal()
    main_window = MainWindow(ros_signal)
    
    # 全局异常处理
    def _excepthook(type_, value, traceback_):
        try:
            msg = f"未捕获异常: {type_.__name__}: {value}"
            try:
                main_window.ui_utils.append_info(msg)
            except Exception:
                print(msg)
        finally:
            sys.__excepthook__(type_, value, traceback_)
    
    sys.excepthook = _excepthook
    
    # 设置持久化日志
    try:
        log_dir = os.path.abspath(os.path.join(os.getcwd(), '.logs'))
        os.makedirs(log_dir, exist_ok=True)
        log_file = os.path.join(log_dir, 'gs_gui.log')
        handler = RotatingFileHandler(log_file, maxBytes=5 * 1024 * 1024, backupCount=5, encoding='utf-8')
        fmt = logging.Formatter('%(asctime)s %(levelname)s %(name)s: %(message)s')
        handler.setFormatter(fmt)
        root_logger = logging.getLogger()
        if not any(isinstance(h, RotatingFileHandler) and getattr(h, 'baseFilename', None) == log_file for h in root_logger.handlers):
            root_logger.addHandler(handler)
        root_logger.setLevel(logging.INFO)
        root_logger.info('gs_gui 启动，日志记录到 %s' % log_file)
    except Exception:
        print('无法设置持久化日志')
    
    # 初始化ROS节点（传入 append_info 和 append_warning 回调以输出到 GUI）
    rclpy.init(args=None)
    node = GroundStationNode(
        ros_signal, 
        append_info=main_window.ui_utils.append_info,
        append_warning=main_window.ui_utils.append_warning
    )
    
    # 将 ROS 节点传递给主窗口（用于参数管理功能与 3D 载体起飞预高度门控检查）
    main_window.ros_node = node
    main_window.task_manager.set_pre_start_validator(node.validate_3d_cluster_takeoff_ready)
    
    # 加载参数
    try:
        default_params_path = os.path.abspath(os.path.join(
            os.path.dirname(__file__), '..', '..', 'gs_bringup', 'config', 'gs_params.yaml'
        ))
        if os.path.isfile(default_params_path):
            with open(default_params_path, 'r') as f:
                params = yaml.safe_load(f) or {}
            try:
                param_list = []
                # 地面站集群控制参数白名单
                # 注意: target_reach_threshold 和 distance_mode 已移除
                # 这些参数由 USV 端的 navigate_to_point_server 控制
                whitelist = (
                    'step_timeout',
                    'max_retries',
                    'min_ack_rate_for_proceed'
                )
                for k in whitelist:
                    if k in params:
                        v = params[k]
                        try:
                            param_list.append(Parameter(k, value=v))
                        except Exception:
                            try:
                                if isinstance(v, str) and v.isdigit():
                                    val = int(v)
                                else:
                                    val = float(v)
                            except Exception:
                                val = v
                            param_list.append(Parameter(k, value=val))
                if param_list:
                    node.set_parameters(param_list)
            except Exception as e:
                node.get_logger().error(f"设置参数时出错: {e}")
        # gs_params.yaml 文件不存在时不输出任何信息
    except Exception as e:
        node.get_logger().error(f"加载 gs_params.yaml 时出错: {e}")
    
    # 连接ROS信号到节点 (PX4 模式)
    ros_signal.hold_command.connect(node.set_hold_callback)
    ros_signal.offboard_command.connect(node.set_offboard_callback)
    ros_signal.stabilized_command.connect(node.set_stabilized_callback)
    ros_signal.posctl_command.connect(node.set_posctl_callback)
    ros_signal.altctl_command.connect(node.set_altctl_callback)
    ros_signal.arm_command.connect(node.set_arming_callback)
    ros_signal.disarm_command.connect(node.set_disarming_callback)
    ros_signal.takeoff_command.connect(node.set_takeoff_callback)
    ros_signal.land_command.connect(node.set_land_callback)
    ros_signal.cluster_target_point_command.connect(node.set_cluster_target_point_callback)
    ros_signal.departed_target_point_command.connect(node.set_departed_target_point_callback)
    ros_signal.single_target_point_command.connect(node.set_single_target_point_callback)
    ros_signal.airship_global_waypoint_command.connect(node.send_airship_global_waypoint_callback)
    ros_signal.cluster_pause_request.connect(node.pause_cluster_task_callback)
    ros_signal.cluster_resume_request.connect(node.resume_cluster_task_callback)
    ros_signal.cluster_stop_request.connect(node.stop_cluster_task_callback)
    ros_signal.str_command.connect(node.str_command_callback)
    
    # 连接飞控重启信号
    ros_signal.reboot_autopilot.connect(node.reboot_autopilot_callback)
    
    # 连接机载计算机重启信号
    ros_signal.reboot_companion.connect(node.reboot_companion_callback)
    
    # 连接USV节点关闭信号
    ros_signal.shutdown_usv.connect(node.shutdown_usv_callback)
    
    # 连接 Home Position 设置信号
    ros_signal.set_home_position.connect(node.set_home_position_callback)
    
    # 连接节点信息信号
    try:
        node_info_sig = getattr(ros_signal, 'node_info', None)
        if node_info_sig is not None:
            node_info_sig.connect(main_window.ui_utils.append_info)
    except Exception:
        try:
            main_window.ui_utils.append_info('警告: 无法连接节点反馈信号 node_info')
        except Exception:
            pass
    
    # 连接坐标系偏移量更新信号
    try:
        sig_offset = getattr(ros_signal, 'update_area_center', None)
        cb_offset = getattr(node, 'update_area_center_callback', None)
        if sig_offset is not None and cb_offset is not None:
            sig_offset.connect(cb_offset)
    except Exception:
        try:
            main_window.ui_utils.append_info('警告: 无法将 update_area_center 信号连接到 GroundStationNode')
        except Exception:
            pass
    
    # 连接LED传染模式控制信号
    try:
        sig_led_infection = getattr(ros_signal, 'led_infection_mode_changed', None)
        cb_led_infection = getattr(node, 'set_led_infection_mode_callback', None)
        if sig_led_infection is not None and cb_led_infection is not None:
            sig_led_infection.connect(cb_led_infection)
    except Exception:
        try:
            main_window.ui_utils.append_info('警告: 无法将 led_infection_mode_changed 信号连接到 GroundStationNode')
        except Exception:
            pass
    
    # 连接编队模式信号
    try:
        ros_signal.formation_start_request.connect(node.start_formation_callback)
        ros_signal.formation_stop_request.connect(node.stop_formation_callback)
        ros_signal.formation_type_change.connect(node.change_formation_type_callback)
        ros_signal.formation_spacing_change.connect(node.change_formation_spacing_callback)
    except Exception:
        try:
            main_window.ui_utils.append_info('警告: 无法连接编队模式信号')
        except Exception:
            pass
    
    # 启动ROS线程
    ros_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    ros_thread.start()
    
    # 先正常 show 完成 Wayland surface configure，再安全延迟铺满屏幕（避免 WSLg Weston xdg_surface error 4）
    main_window.show()
    QTimer.singleShot(120, main_window.fit_to_screen_safely)
    
    try:
        exit_code = app.exec_()
    finally:
        # 优雅停止
        try:
            getattr(node, 'shutdown', lambda: None)()
        except Exception as e:
            print(f"调用 node.shutdown() 时出错: {e}")
        try:
            node.destroy_node()
        except Exception as e:
            print(f"销毁节点时出错: {e}")
        try:
            rclpy.shutdown()
        except Exception as e:
            print(f"rclpy.shutdown() 时出错: {e}")
        try:
            if ros_thread.is_alive():
                ros_thread.join(timeout=2.0)
        except Exception:
            pass
    
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
