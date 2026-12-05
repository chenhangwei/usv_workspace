"""
USV 集群启动器对话框（专业低资源版）
提供图形化界面管理 USV 集群的远程启动、优雅停止、日志诊断与状态监控

架构特性：
1. 远端独立进程组运行（setsid/nohup + PID 文件）：地面站零常驻 SSH 进程与日志线程，
   关闭窗口或地面站重启不会中断远端正在执行任务的 USV 节点。
2. 零子进程网络探测：ROS 心跳在线直接短路免探测；仅对未在线主机执行纯 Python TCP:22 探测，
   彻底消除周期性 fork ping 子进程的 CPU/内存开销。
3. 幂等启动与优雅停止：重复启动自动清理远端残留进程组防串口冲突；支持按进程组优雅停止节点
   及一键拉取远端启动日志排障。
4. SSH 连接复用（ControlMaster）：短连接自动复用，显著降低弱网环境下的握手延迟。
"""

import os
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from threading import Event, Lock, Thread
from typing import Dict, List, Optional
import yaml

from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QDialog, QGroupBox, QHBoxLayout, QHeaderView,
    QLabel, QMessageBox, QPushButton, QTableWidget, QTableWidgetItem,
    QTextEdit, QVBoxLayout, QWidget
)
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont

from gs_gui.remote_usv_manager import RemoteUsvManager
from gs_gui.i18n import is_english, t as _i18n_t


class UsvFleetLauncher(QDialog):
    """USV 集群启动器对话框（专业低资源版）"""
    
    # 信号定义
    status_updated = pyqtSignal(str, str)  # (usv_id, status)
    batch_status_updated = pyqtSignal(dict)  # {usv_id: status}
    log_message = pyqtSignal(str)  # 异步日志消息
    remote_log_ready = pyqtSignal(str, str)  # (usv_id, log_content)
    
    def __init__(self, parent=None, workspace_path=None):
        """
        初始化 USV 集群启动器
        
        Args:
            parent: 父窗口
            workspace_path: ROS 2 工作空间路径
        """
        super().__init__(parent)
        
        # 设置窗口标志，使其不会始终置顶
        self.setWindowFlags(Qt.Window)
        
        self.workspace_path = workspace_path or os.path.expanduser('~/usv_workspace')
        self.fleet_config: Dict[str, dict] = {}
        self.launch_options: Dict = {}
        self.network_config: Dict = {}
        self.usv_status: Dict[str, Optional[str]] = {}  # {usv_id: 'offline'|'online'|'launching'|'running'|'stopped'}
        self.launching_since: Dict[str, float] = {}     # {usv_id: start_timestamp} 启动过渡期追踪
        self.last_stop_time: Dict[str, float] = {}      # {usv_id: stop_timestamp} 停止保护期防状态闪烁
        self.busy_usvs: set = set()                     # 正在执行启动/停止短连接操作的 USV
        self._row_buttons: Dict[str, Dict[str, QPushButton]] = {}
        self._current_theme = 'modern_dark'
        
        # 远程运维管理器（加载配置后会同步 ssh_timeout / ros_domain_id）
        self.remote_manager = RemoteUsvManager()
        
        # 状态检测线程控制（使用 Event 支持关闭窗口时毫秒级退出）
        self.status_check_thread: Optional[Thread] = None
        self._stop_event = Event()
        self._refresh_event = Event()
        self.status_lock = Lock()  # 保护 usv_status / launching_since / busy_usvs
        self._check_in_progress = Lock()
        
        # 线程池（按配置主机数动态收敛，避免空开过多线程）
        self.executor: Optional[ThreadPoolExecutor] = None
        
        # 日志级别控制（减少冗余输出）
        self.verbose_logging = False
        
        # 初始化 UI
        self._init_ui()
        
        # 连接信号（必须在状态检测之前连接）
        self.status_updated.connect(self._on_status_updated)
        self.batch_status_updated.connect(self._on_batch_status_updated)
        self.log_message.connect(self._log_sync)
        self.remote_log_ready.connect(self._show_remote_log_dialog)
        
        # 加载配置并初始化线程池
        self._load_fleet_config()
        enabled_count = sum(1 for c in self.fleet_config.values() if c.get('enabled', False))
        self.executor = ThreadPoolExecutor(max_workers=min(6, max(1, enabled_count)))
        
        # 启动异步状态检测线程（立即执行首次检测）
        self._start_status_check_thread()
        
        # 窗口居中显示
        self._center_on_screen()
    
    def _center_on_screen(self):
        """将窗口居中显示在屏幕上"""
        screen = QApplication.desktop().screenGeometry()
        size = self.geometry()
        self.move(
            (screen.width() - size.width()) // 2,
            (screen.height() - size.height()) // 2
        )
    
    def _init_ui(self):
        """初始化用户界面"""
        self.setWindowTitle(_i18n_t("USV 集群启动器", "USV Fleet Launcher"))
        self.setMinimumSize(1040, 620)
        
        # 主布局
        main_layout = QVBoxLayout()
        main_layout.setSpacing(15)
        main_layout.setContentsMargins(20, 20, 20, 20)
        
        # ============== 标题区域 ==============
        title_label = QLabel(_i18n_t("▶️ USV 集群管理", "▶️ USV Fleet Management"))
        title_font = QFont()
        title_font.setPointSize(10)
        title_font.setBold(True)
        title_label.setFont(title_font)
        title_label.setAlignment(Qt.AlignCenter)
        main_layout.addWidget(title_label)
        
        # ============== USV 列表区域 ==============
        list_group = QGroupBox(_i18n_t("📝 USV 设备列表", "📝 USV Device List"))
        list_layout = QVBoxLayout()
        
        # USV 表格
        self.usv_table = QTableWidget()
        self.usv_table.setColumnCount(6)
        self.usv_table.setHorizontalHeaderLabels(
            ["Select", "Device ID", "Host IP", "Status", "Actions", "Details"]
            if is_english()
            else ["选择", "设备 ID", "主机地址", "状态", "操作", "详情"]
        )
        
        # 设置表格样式
        self.usv_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.usv_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Interactive)
        self.usv_table.horizontalHeader().setSectionResizeMode(2, QHeaderView.Interactive)
        self.usv_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.Interactive)
        self.usv_table.horizontalHeader().setSectionResizeMode(4, QHeaderView.Interactive)
        self.usv_table.horizontalHeader().setSectionResizeMode(5, QHeaderView.Stretch)
        
        # 设置初始列宽度
        self.usv_table.setColumnWidth(1, 90)    # 设备 ID
        self.usv_table.setColumnWidth(2, 135)   # 主机地址
        self.usv_table.setColumnWidth(3, 105)   # 状态
        self.usv_table.setColumnWidth(4, 330)   # 操作（启动/停止/日志/重启）
        # 详情列(5)使用 Stretch 模式自动填充剩余空间
        
        # 行为设置
        self.usv_table.setSelectionBehavior(QTableWidget.SelectRows)
        self.usv_table.setAlternatingRowColors(True)
        self.usv_table.verticalHeader().setVisible(False)
        
        # 行高设置
        self.usv_table.verticalHeader().setDefaultSectionSize(52)
        
        list_layout.addWidget(self.usv_table)
        list_group.setLayout(list_layout)
        main_layout.addWidget(list_group)
        
        # ============== 批量操作按钮区域 ==============
        batch_group = QGroupBox(_i18n_t("🎯 批量操作", "🎯 Batch Actions"))
        batch_layout = QHBoxLayout()
        
        self.select_all_btn = QPushButton(_i18n_t("✓ 全选", "✓ Select All"))
        self.select_all_btn.clicked.connect(self._select_all)
        batch_layout.addWidget(self.select_all_btn)
        
        self.deselect_all_btn = QPushButton(_i18n_t("✗ 取消全选", "✗ Deselect All"))
        self.deselect_all_btn.clicked.connect(self._deselect_all)
        batch_layout.addWidget(self.deselect_all_btn)
        
        batch_layout.addStretch()
        
        self.launch_selected_btn = QPushButton(_i18n_t("▶️ 启动选中", "▶️ Launch Selected"))
        self.launch_selected_btn.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                font-weight: bold;
                padding: 8px 16px;
                border-radius: 5px;
                border: 1px solid #388e3c;
                min-height: 28px;
            }
            QPushButton:hover {
                background-color: #66bb6a;
                border-color: #4caf50;
            }
            QPushButton:pressed {
                background-color: #388e3c;
            }
        """)
        self.launch_selected_btn.clicked.connect(self._launch_selected)
        batch_layout.addWidget(self.launch_selected_btn)

        self.stop_selected_btn = QPushButton(_i18n_t("⏹ 停止选中", "⏹ Stop Selected"))
        self.stop_selected_btn.setStyleSheet("""
            QPushButton {
                background-color: #E53935;
                color: white;
                font-weight: bold;
                padding: 8px 16px;
                border-radius: 5px;
                border: 1px solid #C62828;
                min-height: 28px;
            }
            QPushButton:hover {
                background-color: #EF5350;
                border-color: #E53935;
            }
            QPushButton:pressed {
                background-color: #C62828;
            }
        """)
        self.stop_selected_btn.clicked.connect(self._stop_selected)
        batch_layout.addWidget(self.stop_selected_btn)
        
        self.reboot_selected_btn = QPushButton(_i18n_t("🔄 重启选中", "🔄 Reboot Selected"))
        self.reboot_selected_btn.setStyleSheet("""
            QPushButton {
                background-color: #FF9800;
                color: white;
                font-weight: bold;
                padding: 8px 16px;
                border-radius: 5px;
                border: 1px solid #F57C00;
                min-height: 28px;
            }
            QPushButton:hover {
                background-color: #FFB74D;
                border-color: #FF9800;
            }
            QPushButton:pressed {
                background-color: #F57C00;
            }
        """)
        self.reboot_selected_btn.clicked.connect(self._reboot_selected)
        batch_layout.addWidget(self.reboot_selected_btn)
        
        batch_group.setLayout(batch_layout)
        main_layout.addWidget(batch_group)
        
        # ============== 日志输出区域 ==============
        log_group = QGroupBox(_i18n_t("📋 操作日志", "📋 Operation Log"))
        log_layout = QVBoxLayout()
        
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(130)
        # 限制日志最大行数，防止长时间运行占用内存
        self.log_text.document().setMaximumBlockCount(500)
        self.log_text.setStyleSheet("""
            QTextEdit {
                background-color: #1e1e1e;
                color: #00ff00;
                font-family: 'Courier New', monospace;
                font-size: 10pt;
            }
        """)
        log_layout.addWidget(self.log_text)
        
        log_group.setLayout(log_layout)
        main_layout.addWidget(log_group)
        
        # ============== 底部按钮区域 ==============
        bottom_layout = QHBoxLayout()
        
        self.refresh_btn = QPushButton(_i18n_t("🔄 刷新状态", "🔄 Refresh Status"))
        self.refresh_btn.clicked.connect(self._refresh_status)
        bottom_layout.addWidget(self.refresh_btn)
        
        # 详细日志开关
        self.verbose_checkbox = QCheckBox(_i18n_t("显示详细日志", "Verbose Logs"))
        self.verbose_checkbox.stateChanged.connect(self._toggle_verbose_logging)
        bottom_layout.addWidget(self.verbose_checkbox)
        
        bottom_layout.addStretch()
        
        self.close_btn = QPushButton(_i18n_t("关闭", "Close"))
        self.close_btn.clicked.connect(self.close)
        bottom_layout.addWidget(self.close_btn)
        
        main_layout.addLayout(bottom_layout)
        
        # 设置主布局
        self.setLayout(main_layout)
        
        # 应用全局样式
        self._apply_styles()
    
    def set_theme(self, theme_name: str):
        """切换深色/浅色主题，与主界面 StyleManager 保持一致"""
        self._current_theme = theme_name
        is_light = (theme_name == 'light')
        if is_light:
            self.setStyleSheet("""
                QDialog {
                    background-color: #f5f5f5;
                    color: #212121;
                }
                QLabel {
                    color: #212121;
                }
                QGroupBox {
                    font-weight: bold;
                    border: 1px solid #cccccc;
                    border-radius: 8px;
                    margin-top: 12px;
                    padding-top: 10px;
                    background-color: #ffffff;
                    color: #1976d2;
                }
                QGroupBox::title {
                    subcontrol-origin: margin;
                    left: 15px;
                    padding: 0 5px;
                    color: #1976d2;
                }
                QTableWidget {
                    border: 1px solid #cccccc;
                    border-radius: 4px;
                    background-color: #ffffff;
                    color: #212121;
                    gridline-color: #e0e0e0;
                }
                QTableWidget::item {
                    padding: 5px;
                    color: #212121;
                }
                QTableWidget::item:selected {
                    background-color: #1976d2;
                    color: #ffffff;
                }
                QTableWidget::item:alternate {
                    background-color: #f9f9f9;
                }
                QHeaderView::section {
                    background-color: #1976d2;
                    color: white;
                    padding: 8px;
                    border: 1px solid #cccccc;
                    font-weight: bold;
                }
                QPushButton {
                    padding: 8px 16px;
                    border-radius: 5px;
                    border: 1px solid #bdbdbd;
                    background-color: #eeeeee;
                    color: #212121;
                    min-height: 28px;
                }
                QPushButton:hover {
                    background-color: #bbdefb;
                    color: #0d47a1;
                }
                QPushButton:pressed {
                    background-color: #1976d2;
                    color: #ffffff;
                }
                QPushButton:disabled {
                    background-color: #e0e0e0;
                    color: #9e9e9e;
                }
                QCheckBox {
                    color: #212121;
                    spacing: 5px;
                }
                QCheckBox::indicator {
                    width: 18px;
                    height: 18px;
                    border: 2px solid #9e9e9e;
                    border-radius: 3px;
                    background-color: #ffffff;
                }
                QCheckBox::indicator:checked {
                    background-color: #1976d2;
                    border-color: #1976d2;
                }
                QCheckBox::indicator:hover {
                    border-color: #1976d2;
                }
            """)
            self.log_text.setStyleSheet("""
                QTextEdit {
                    background-color: #fafafa;
                    color: #212121;
                    border: 1px solid #cccccc;
                    font-family: 'Courier New', monospace;
                    font-size: 10pt;
                }
            """)
        else:
            self._apply_styles()
            self.log_text.setStyleSheet("""
                QTextEdit {
                    background-color: #1e1e1e;
                    color: #00ff00;
                    font-family: 'Courier New', monospace;
                    font-size: 10pt;
                }
            """)

    def _apply_styles(self):
        """应用全局样式（深色主题，与主界面一致）"""
        self.setStyleSheet("""
            /* 对话框主背景 - 深色主题 */
            QDialog {
                background-color: #1e1e1e;
                color: #e0e0e0;
            }
            
            /* 标签颜色 */
            QLabel {
                color: #e0e0e0;
            }
            
            /* 分组框样式 - 深色主题 */
            QGroupBox {
                font-weight: bold;
                border: 2px solid #3a3a3a;
                border-radius: 8px;
                margin-top: 12px;
                padding-top: 10px;
                background-color: #252525;
                color: #4fc3f7;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 15px;
                padding: 0 5px;
                color: #4fc3f7;
            }
            
            /* 表格样式 - 深色主题 */
            QTableWidget {
                border: 1px solid #3a3a3a;
                border-radius: 4px;
                background-color: #2b2b2b;
                color: #e0e0e0;
                gridline-color: #3a3a3a;
            }
            QTableWidget::item {
                padding: 5px;
                color: #e0e0e0;
            }
            QTableWidget::item:selected {
                background-color: #1976d2;
                color: #ffffff;
            }
            QTableWidget::item:alternate {
                background-color: #252525;
            }
            
            /* 表头样式 */
            QHeaderView::section {
                background-color: #1976d2;
                color: white;
                padding: 8px;
                border: 1px solid #3a3a3a;
                font-weight: bold;
            }
            
            /* 通用按钮样式 */
            QPushButton {
                padding: 8px 16px;
                border-radius: 5px;
                border: 1px solid #555555;
                background-color: #424242;
                color: #e0e0e0;
                min-height: 28px;
            }
            QPushButton:hover {
                background-color: #4fc3f7;
                color: #000000;
            }
            QPushButton:pressed {
                background-color: #0277bd;
                color: #ffffff;
            }
            QPushButton:disabled {
                background-color: #2a2a2a;
                color: #666666;
            }
            
            /* 复选框样式 */
            QCheckBox {
                color: #e0e0e0;
                spacing: 5px;
            }
            QCheckBox::indicator {
                width: 18px;
                height: 18px;
                border: 2px solid #555555;
                border-radius: 3px;
                background-color: #2b2b2b;
            }
            QCheckBox::indicator:checked {
                background-color: #4fc3f7;
                border-color: #4fc3f7;
            }
            QCheckBox::indicator:hover {
                border-color: #4fc3f7;
            }
        """)
    
    def _resolve_fleet_config_path(self) -> Optional[str]:
        """按优先级解析 usv_fleet.yaml 配置文件路径"""
        candidates = []
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(
                os.path.join(get_package_share_directory('gs_bringup'), 'config', 'usv_fleet.yaml')
            )
        except Exception:
            pass

        candidates.extend([
            os.path.join(self.workspace_path, 'install/gs_bringup/share/gs_bringup/config/usv_fleet.yaml'),
            os.path.join(self.workspace_path, 'src/gs_bringup/config/usv_fleet.yaml'),
        ])

        for path in candidates:
            if path and os.path.exists(path):
                return path
        return candidates[0] if candidates else None

    def _load_fleet_config(self):
        """加载 USV 集群配置"""
        config_file = self._resolve_fleet_config_path()
        
        try:
            with open(config_file, 'r', encoding='utf-8') as f:
                config = yaml.safe_load(f) or {}
                self.fleet_config = config.get('usv_fleet', {})
                self.launch_options = config.get('launch_options', {}) or {}
                self.network_config = config.get('network', {}) or {}

                ssh_timeout = float(self.launch_options.get('ssh_timeout', 8.0))
                ros_domain_id = int(self.network_config.get('ros_domain_id', 0))
                self.remote_manager = RemoteUsvManager(
                    ssh_timeout=ssh_timeout,
                    ros_domain_id=ros_domain_id,
                )

                self._log(
                    _i18n_t(
                        f"✅ 加载配置成功: {len(self.fleet_config)} 艘 USV ",
                        f"✅ Config loaded: {len(self.fleet_config)} USVs ",
                    )
                    + f"(ROS_DOMAIN_ID={ros_domain_id}, timeout={ssh_timeout:.0f}s)"
                )
                self._populate_table()
        except FileNotFoundError:
            self._log(f"⚠️ 配置文件未找到: {config_file}")
            QMessageBox.warning(
                self,
                "配置文件未找到",
                f"未找到 USV 集群配置文件:\n{config_file}\n\n"
                "请确保已编译 gs_bringup 包。"
            )
        except Exception as e:
            self._log(f"❌ 加载配置失败: {e}")
            QMessageBox.critical(self, "错误", f"加载配置文件失败:\n{e}")
    
    def _populate_table(self):
        """填充 USV 表格"""
        self.usv_table.setRowCount(0)
        self._row_buttons.clear()
        
        for usv_id, config in self.fleet_config.items():
            if not config.get('enabled', False):
                continue
            
            row = self.usv_table.rowCount()
            self.usv_table.insertRow(row)
            
            # 列 0: 复选框
            checkbox = QCheckBox()
            checkbox.setStyleSheet("margin-left: 10px;")
            self.usv_table.setCellWidget(row, 0, checkbox)
            
            # 列 1: 设备 ID
            id_item = QTableWidgetItem(usv_id)
            id_item.setTextAlignment(Qt.AlignCenter)
            id_item.setFlags(id_item.flags() & ~Qt.ItemIsEditable)
            self.usv_table.setItem(row, 1, id_item)
            
            # 列 2: 主机地址
            host_item = QTableWidgetItem(config.get('hostname', 'N/A'))
            host_item.setTextAlignment(Qt.AlignCenter)
            host_item.setFlags(host_item.flags() & ~Qt.ItemIsEditable)
            self.usv_table.setItem(row, 2, host_item)
            
            # 列 3: 状态（初始化为检测中）
            status_item = QTableWidgetItem(_i18n_t("⏳ 检测中", "⏳ Checking"))
            status_item.setTextAlignment(Qt.AlignCenter)
            status_item.setFlags(status_item.flags() & ~Qt.ItemIsEditable)
            status_item.setForeground(QColor(150, 150, 150))
            self.usv_table.setItem(row, 3, status_item)
            
            # 初始化状态字典（设为 None，确保首次检测会触发更新）
            with self.status_lock:
                self.usv_status[usv_id] = None
            
            # 列 4: 操作按钮
            btn_widget = self._create_action_buttons(usv_id)
            self.usv_table.setCellWidget(row, 4, btn_widget)
            
            # 列 5: 详情（机型 / 模式 / 导航 / FCU）
            vtype = config.get('vehicle_type', 'flying_sphere')
            pmode = str(config.get('platform_mode', '3d')).upper()
            nmode = str(config.get('nav_mode', 'rl' if vtype in ('usv_diff', 'usv') else 'position')).upper()
            fcu = str(config.get('fcu_url', 'N/A'))
            fcu_short = fcu if len(fcu) <= 26 else fcu[:26] + '…'
            detail = f"{vtype} | {pmode}/{nmode} | {fcu_short}"
            detail_item = QTableWidgetItem(detail)
            detail_item.setToolTip(f"机型: {vtype}\n模式: {pmode} / 导航: {nmode}\nFCU: {fcu}")
            detail_item.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
            detail_item.setFlags(detail_item.flags() & ~Qt.ItemIsEditable)
            self.usv_table.setItem(row, 5, detail_item)
    
    def _create_action_buttons(self, usv_id):
        """创建单机操作按钮（启动 / 停止 / 日志 / 重启）"""
        btn_container = QWidget()
        layout = QHBoxLayout()
        layout.setContentsMargins(4, 4, 4, 4)
        layout.setSpacing(5)
        
        def _make_btn(text: str, bg: str, hover: str, pressed: str, border: str, width: int, tooltip: str):
            btn = QPushButton(text)
            btn.setFixedHeight(34)
            btn.setFixedWidth(width)
            btn.setToolTip(tooltip)
            btn.setStyleSheet(f"""
                QPushButton {{
                    background-color: {bg};
                    color: white;
                    padding: 2px 6px;
                    border-radius: 4px;
                    border: 1px solid {border};
                    font-size: 9.5pt;
                    font-weight: bold;
                }}
                QPushButton:hover {{
                    background-color: {hover};
                    border-color: {bg};
                }}
                QPushButton:pressed {{
                    background-color: {pressed};
                }}
                QPushButton:disabled {{
                    background-color: #3a3a3a;
                    color: #777777;
                    border-color: #444444;
                }}
            """)
            return btn

        launch_btn = _make_btn(
            _i18n_t("▶ 启动", "▶ Start"), "#4CAF50", "#66bb6a", "#388e3c", "#388e3c", 74,
            _i18n_t("远端独立进程组启动（关闭窗口不会中断运行）", "Launch remote detached process group")
        )
        launch_btn.clicked.connect(lambda: self._launch_single(usv_id))
        layout.addWidget(launch_btn)

        stop_btn = _make_btn(
            _i18n_t("⏹ 停止", "⏹ Stop"), "#E53935", "#EF5350", "#C62828", "#C62828", 74,
            _i18n_t("优雅停止远端 USV 节点进程组（无需重启电脑）", "Gracefully stop remote USV nodes")
        )
        stop_btn.clicked.connect(lambda: self._stop_single(usv_id))
        layout.addWidget(stop_btn)

        log_btn = _make_btn(
            _i18n_t("📄 日志", "📄 Log"), "#1E88E5", "#42A5F5", "#1565C0", "#1565C0", 74,
            _i18n_t("查看远端 ~/.usv_launcher 启动日志", "View remote ~/.usv_launcher log")
        )
        log_btn.clicked.connect(lambda: self._view_remote_log(usv_id))
        layout.addWidget(log_btn)

        reboot_btn = _make_btn(
            _i18n_t("🔄 重启", "🔄 Reboot"), "#FF9800", "#FFB74D", "#F57C00", "#F57C00", 74,
            _i18n_t("重启远端机载计算机", "Reboot remote onboard computer")
        )
        reboot_btn.clicked.connect(lambda: self._reboot_single(usv_id))
        layout.addWidget(reboot_btn)
        
        layout.addStretch()
        btn_container.setLayout(layout)

        self._row_buttons[usv_id] = {
            'launch': launch_btn,
            'stop': stop_btn,
            'log': log_btn,
            'reboot': reboot_btn,
        }
        return btn_container
    
    def _log(self, message):
        """异步日志输出（通过信号）"""
        self.log_message.emit(message)
    
    def _log_sync(self, message):
        """同步日志输出（在主线程中执行）"""
        self.log_text.append(message)
        # 滚动到底部
        self.log_text.verticalScrollBar().setValue(
            self.log_text.verticalScrollBar().maximum()
        )
    
    def _toggle_verbose_logging(self, state):
        """切换详细日志模式"""
        self.verbose_logging = (state == Qt.Checked)
        if self.verbose_logging:
            self._log("🔍 详细日志模式已启用")
        else:
            self._log("🔇 详细日志模式已关闭")
    
    def _start_status_check_thread(self):
        """启动异步状态检测线程"""
        if self.status_check_thread and self.status_check_thread.is_alive():
            return
        
        self._stop_event.clear()
        self.status_check_thread = Thread(target=self._status_check_loop, daemon=True)
        self.status_check_thread.start()
        if self.verbose_logging:
            self._log("🚀 异步状态检测线程已启动")
    
    def _trigger_immediate_refresh(self):
        """唤醒状态检测线程立即执行一次检测"""
        self._refresh_event.set()
    
    def _status_check_loop(self):
        """状态检测循环（事件驱动，有启动中节点时 3s 刷新，稳定期 10s 低频刷新）"""
        while not self._stop_event.is_set():
            try:
                self._update_usv_status_async()
            except Exception as e:
                self._log(f"⚠️ 状态检测异常: {e}")

            with self.status_lock:
                has_transitional = bool(self.launching_since or self.busy_usvs)
            interval = 3.0 if has_transitional else 10.0

            # 支持手动刷新或窗口关闭时立刻唤醒，避免关闭后线程空睡 10 秒
            self._refresh_event.wait(timeout=interval)
            self._refresh_event.clear()
    
    def _get_online_ros_usvs(self) -> set:
        """从 GroundStationNode 状态缓存获取当前 ROS 心跳在线的 USV 集合"""
        online_usvs_ros = set()
        parent = self.parent()
        if parent and hasattr(parent, 'ros_node'):
            try:
                if hasattr(parent.ros_node, 'discovery_handler'):
                    states = parent.ros_node.discovery_handler.get_usv_states()
                    for usv_id, state in states.items():
                        if state.get('connected', False):
                            online_usvs_ros.add(usv_id)
                elif hasattr(parent.ros_node, 'usv_manager'):
                    for usv_id, state in parent.ros_node.usv_manager.usv_states.items():
                        if state.connected:
                            online_usvs_ros.add(usv_id)
            except Exception as e:
                if self.verbose_logging:
                    self._log(f"⚠️ 从 ROS 节点获取状态失败: {e}")
        return online_usvs_ros

    def _update_usv_status_async(self):
        """
        异步更新所有 USV 的状态（低资源优化版）：
        1. ROS 心跳已在线的 USV 直接判定为 running，跳过网络探测（零探测开销）。
        2. 仅对 ROS 未在线的主机执行并发纯 Python TCP:22 探测（零 fork ping 子进程）。
        3. 启动后 25 秒过渡期内若 ROS 尚未上线，保持 launching 状态；超时后回落为 online/offline。
        """
        if not self._check_in_progress.acquire(blocking=False):
            return
        try:
            if self._stop_event.is_set():
                return
            if self.verbose_logging:
                self._log("🔍 开始状态检测 (ROS缓存 + 按需TCP:22)...")
            
            online_usvs_ros = self._get_online_ros_usvs()
            now = time.time()

            # 仅对 ROS 未在线的主机发起 TCP:22 探测，避免无意义网络探针
            hosts_to_probe = set()
            for usv_id, config in self.fleet_config.items():
                if not config.get('enabled', False):
                    continue
                if usv_id in online_usvs_ros:
                    continue
                hostname = config.get('hostname', '')
                if hostname:
                    hosts_to_probe.add(hostname)

            host_status: Dict[str, bool] = {}
            if hosts_to_probe and self.executor is not None:
                futures = {
                    self.executor.submit(self.remote_manager.check_ssh_reachable, host, 22, 1.0): host
                    for host in hosts_to_probe
                }
                for future in as_completed(futures):
                    host = futures[future]
                    try:
                        host_status[host] = bool(future.result())
                    except Exception:
                        host_status[host] = False

            status_updates = {}
            for usv_id, config in self.fleet_config.items():
                if not config.get('enabled', False):
                    continue

                hostname = config.get('hostname', '')
                is_running_ros = usv_id in online_usvs_ros

                with self.status_lock:
                    stop_ts = self.last_stop_time.get(usv_id)
                    is_stopping = (stop_ts is not None and (now - stop_ts) < 5.0)
                    launch_ts = self.launching_since.get(usv_id)
                    if is_running_ros and usv_id in self.launching_since:
                        self.launching_since.pop(usv_id, None)
                        launch_ts = None
                    elif launch_ts is not None and (now - launch_ts) > 25.0:
                        # 超过 25s 仍未收到 ROS 心跳，结束启动过渡期
                        self.launching_since.pop(usv_id, None)
                        launch_ts = None
                    is_busy = usv_id in self.busy_usvs

                if is_stopping:
                    new_status = 'stopped'
                elif is_running_ros:
                    new_status = 'running'
                elif launch_ts is not None or is_busy:
                    new_status = 'launching'
                elif host_status.get(hostname, False):
                    new_status = 'online'
                else:
                    new_status = 'offline'

                with self.status_lock:
                    old_status = self.usv_status.get(usv_id)
                    if old_status != new_status:
                        self.usv_status[usv_id] = new_status
                        status_updates[usv_id] = new_status
                        if self.verbose_logging:
                            self._log(
                                f"📊 {usv_id}: {old_status or 'init'} → {new_status} "
                                f"[ROS={is_running_ros}, SSH={host_status.get(hostname, 'skip')}]"
                            )

            if status_updates and not self._stop_event.is_set():
                self.batch_status_updated.emit(status_updates)

            if self.verbose_logging:
                self._log("✅ 状态检测完成")
        except Exception as e:
            self._log(f"❌ 状态检测失败: {e}")
        finally:
            self._check_in_progress.release()
    
    def _on_status_updated(self, usv_id, status):
        """单个状态更新时的回调"""
        self._update_table_row(usv_id, status)
    
    def _on_batch_status_updated(self, status_dict):
        """批量状态更新时的回调"""
        if self.verbose_logging:
            self._log(f"🎨 状态更新: {list(status_dict.items())}")
        for usv_id, status in status_dict.items():
            self._update_table_row(usv_id, status)
    
    def _update_table_row(self, usv_id, status):
        """更新表格中指定 USV 的状态与按钮可用性"""
        for row in range(self.usv_table.rowCount()):
            if self.usv_table.item(row, 1).text() == usv_id:
                status_item = self.usv_table.item(row, 3)
                
                status_map = {
                    'offline': (_i18n_t('⚫ 离线', '⚫ Offline'), QColor(150, 150, 150)),
                    'online': (_i18n_t('🟡 待机在线', '🟡 Standby'), QColor(255, 193, 7)),
                    'launching': (_i18n_t('🔄 启动中...', '🔄 Starting...'), QColor(255, 152, 0)),
                    'running': (_i18n_t('🟢 运行中', '🟢 Running'), QColor(76, 175, 80)),
                    'stopped': (_i18n_t('🔴 已停止', '🔴 Stopped'), QColor(244, 67, 54))
                }
                
                text, color = status_map.get(status, (_i18n_t('❓ 未知', '❓ Unknown'), QColor(100, 100, 100)))
                status_item.setText(text)
                status_item.setForeground(color)

                # 按状态联动按钮，防止对离线主机或操作中的设备误点
                btns = self._row_buttons.get(usv_id)
                if btns:
                    is_offline = (status == 'offline')
                    is_launching = (status == 'launching')
                    btns['launch'].setEnabled(not is_offline and not is_launching)
                    btns['stop'].setEnabled(not is_offline)
                    btns['log'].setEnabled(not is_offline)
                    btns['reboot'].setEnabled(not is_offline)
                break
    
    def _launch_single(self, usv_id):
        """启动单个 USV（异步短连接 SSH，远端独立运行）"""
        Thread(target=self._launch_single_async, args=(usv_id,), daemon=True).start()
    
    def _launch_single_async(self, usv_id):
        """异步远端独立启动单个 USV（零常驻 SSH 进程）"""
        with self.status_lock:
            if usv_id in self.busy_usvs:
                self._log(f"⚠️ {usv_id} 正在执行远程操作，请稍候...")
                return
            self.busy_usvs.add(usv_id)
            self.last_stop_time.pop(usv_id, None)
            self.launching_since[usv_id] = time.time()
            self.usv_status[usv_id] = 'launching'
        self.status_updated.emit(usv_id, 'launching')

        self._log(f"🚀 正在远端独立启动 {usv_id}...")
        try:
            config = self.fleet_config[usv_id]
            res = self.remote_manager.start_usv(usv_id, config)
            if res.ok:
                self._log(f"✅ {res.message}")
            else:
                with self.status_lock:
                    self.launching_since.pop(usv_id, None)
                self._log(f"❌ {res.message}")
        except Exception as e:
            with self.status_lock:
                self.launching_since.pop(usv_id, None)
            self._log(f"❌ {usv_id} 启动异常: {e}")
        finally:
            with self.status_lock:
                self.busy_usvs.discard(usv_id)
            self._trigger_immediate_refresh()

    def _stop_single(self, usv_id):
        """优雅停止单个 USV 的远端节点进程组"""
        reply = QMessageBox.question(
            self,
            "确认停止节点",
            f"确定要停止 {usv_id} 上运行的 USV 节点吗？\n\n"
            f"将向远端进程组发送 SIGTERM 优雅停止（不会重启机载计算机）。",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        if reply == QMessageBox.Yes:
            Thread(target=self._stop_single_async, args=(usv_id,), daemon=True).start()

    def _stop_single_async(self, usv_id):
        """异步优雅停止远端 USV 节点"""
        with self.status_lock:
            if usv_id in self.busy_usvs:
                self._log(f"⚠️ {usv_id} 正在执行远程操作，请稍候...")
                return
            self.busy_usvs.add(usv_id)
            self.launching_since.pop(usv_id, None)
            self.last_stop_time[usv_id] = time.time()
            self.usv_status[usv_id] = 'stopped'
        self.status_updated.emit(usv_id, 'stopped')

        self._log(f"⏹ 正在优雅停止 {usv_id} 远端节点...")
        try:
            config = self.fleet_config[usv_id]
            res = self.remote_manager.stop_usv(usv_id, config)
            if res.ok:
                self._log(f"✅ {res.message}")
            else:
                self._log(f"❌ {res.message}")
        except Exception as e:
            self._log(f"❌ {usv_id} 停止异常: {e}")
        finally:
            with self.status_lock:
                self.busy_usvs.discard(usv_id)
            self._trigger_immediate_refresh()

    def _view_remote_log(self, usv_id):
        """异步拉取并展示远端 USV 启动日志"""
        self._log(f"📄 正在拉取 {usv_id} 远端日志...")
        Thread(target=self._fetch_remote_log_async, args=(usv_id,), daemon=True).start()

    def _fetch_remote_log_async(self, usv_id):
        try:
            config = self.fleet_config[usv_id]
            res = self.remote_manager.fetch_logs(usv_id, config, lines=80)
            if res.ok:
                self._log(f"✅ {res.message}")
                if not self._stop_event.is_set():
                    self.remote_log_ready.emit(usv_id, res.output or "(日志为空)")
            else:
                self._log(f"❌ {res.message}")
        except Exception as e:
            self._log(f"❌ 拉取 {usv_id} 日志异常: {e}")

    def _show_remote_log_dialog(self, usv_id: str, content: str):
        """在主线程弹出远端日志查看窗口"""
        dlg = QDialog(self)
        dlg.setWindowTitle(f"远端日志 - {usv_id} (~/.usv_launcher/{usv_id}.log)")
        dlg.resize(820, 480)
        layout = QVBoxLayout(dlg)
        text_edit = QTextEdit()
        text_edit.setReadOnly(True)
        text_edit.setPlainText(content)
        text_edit.setStyleSheet(
            "QTextEdit { background-color: #1e1e1e; color: #e0e0e0; "
            "font-family: 'Courier New', monospace; font-size: 9.5pt; }"
            if self._current_theme != 'light'
            else "QTextEdit { background-color: #ffffff; color: #212121; "
            "font-family: 'Courier New', monospace; font-size: 9.5pt; }"
        )
        text_edit.verticalScrollBar().setValue(text_edit.verticalScrollBar().maximum())
        layout.addWidget(text_edit)

        btn_row = QHBoxLayout()
        btn_row.addStretch()
        refresh_btn = QPushButton("🔄 重新拉取")
        refresh_btn.clicked.connect(lambda: (dlg.accept(), self._view_remote_log(usv_id)))
        close_btn = QPushButton("关闭")
        close_btn.clicked.connect(dlg.accept)
        btn_row.addWidget(refresh_btn)
        btn_row.addWidget(close_btn)
        layout.addLayout(btn_row)
        dlg.exec_()
    
    def _select_all(self):
        """全选所有 USV"""
        for row in range(self.usv_table.rowCount()):
            checkbox = self.usv_table.cellWidget(row, 0)
            if checkbox:
                checkbox.setChecked(True)
    
    def _deselect_all(self):
        """取消全选"""
        for row in range(self.usv_table.rowCount()):
            checkbox = self.usv_table.cellWidget(row, 0)
            if checkbox:
                checkbox.setChecked(False)
    
    def _get_selected_usvs(self):
        """获取选中的 USV ID 列表"""
        selected = []
        for row in range(self.usv_table.rowCount()):
            checkbox = self.usv_table.cellWidget(row, 0)
            if checkbox and checkbox.isChecked():
                usv_id = self.usv_table.item(row, 1).text()
                selected.append(usv_id)
        return selected
    
    def _launch_selected(self):
        """启动选中的 USV"""
        selected = self._get_selected_usvs()
        
        if not selected:
            QMessageBox.information(self, "提示", "请先选择要启动的 USV")
            return
        
        reply = QMessageBox.question(
            self,
            "确认启动",
            f"确定要远端启动以下 {len(selected)} 艘 USV 吗？\n\n" + "\n".join(selected),
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            delay_ms = int(float(self.launch_options.get('launch_delay', 1.5)) * 1000)
            self._log(f"🚀 批量启动 (间隔 {delay_ms / 1000:.1f}s): {', '.join(selected)}")
            for i, usv_id in enumerate(selected):
                QTimer.singleShot(delay_ms * i, lambda uid=usv_id: self._launch_single(uid))

    def _stop_selected(self):
        """批量优雅停止选中的 USV 节点"""
        selected = self._get_selected_usvs()

        if not selected:
            QMessageBox.information(self, "提示", "请先选择要停止的 USV")
            return

        reply = QMessageBox.question(
            self,
            "确认批量停止",
            f"确定要停止以下 {len(selected)} 艘 USV 的节点吗？\n\n" + "\n".join(selected),
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )

        if reply == QMessageBox.Yes:
            self._log(f"⏹ 批量停止: {', '.join(selected)}")
            for usv_id in selected:
                Thread(target=self._stop_single_async, args=(usv_id,), daemon=True).start()
    
    def _refresh_status(self):
        """手动刷新状态"""
        self._log("🔄 手动刷新状态...")
        self._trigger_immediate_refresh()

    def _send_reboot_signal(self, usv_id: str):
        """通过 ROS 信号发送单机重启指令（不阻塞 GUI 主线程）"""
        with self.status_lock:
            self.launching_since.pop(usv_id, None)
            self.last_stop_time[usv_id] = time.time()
        try:
            parent = self.parent()
            if parent and hasattr(parent, 'ros_signal'):
                parent.ros_signal.reboot_companion.emit(usv_id)
                self._log(f"✅ {usv_id} 重启命令已发送")
            else:
                self._log(f"❌ {usv_id}: 无法获取 ROS 信号对象，重启失败")
                QMessageBox.warning(
                    self,
                    "重启失败",
                    "无法访问 ROS 通信接口\n请确保地面站已正常启动"
                )
        except Exception as e:
            self._log(f"❌ {usv_id} 重启失败: {e}")
    
    def _reboot_single(self, usv_id):
        """重启单个 USV 的机载计算机"""
        reply = QMessageBox.question(
            self,
            "确认重启",
            f"确定要重启 {usv_id} 的机载计算机吗？\n\n"
            f"⚠️ 重启后系统需要 30-60 秒恢复在线\n"
            f"⚠️ 所有运行中的节点将被终止",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self._log(f"🔄 正在重启 {usv_id} 的机载计算机...")
            self._send_reboot_signal(usv_id)
    
    def _reboot_selected(self):
        """批量重启选中的 USV 机载计算机（使用 QTimer 异步错峰，避免卡死界面）"""
        selected = self._get_selected_usvs()
        
        if not selected:
            QMessageBox.information(self, "提示", "请先选择要重启的 USV")
            return
        
        reply = QMessageBox.question(
            self,
            "确认批量重启",
            f"确定要重启以下 {len(selected)} 艘 USV 的机载计算机吗？\n\n" + 
            "\n".join(selected) + "\n\n" +
            "⚠️ 重启后系统需要 30-60 秒恢复在线\n"
            "⚠️ 所有运行中的节点将被终止",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            self._log(f"🔄 批量重启: {', '.join(selected)}")
            for i, usv_id in enumerate(selected):
                QTimer.singleShot(1500 * i, lambda uid=usv_id: self._send_reboot_signal(uid))
    
    def closeEvent(self, event):
        """窗口关闭事件（安全释放本地线程与线程池，绝不影响远端独立运行的 USV 节点）"""
        self._stop_event.set()
        self._refresh_event.set()
        
        if self.executor is not None:
            self.executor.shutdown(wait=False, cancel_futures=True)
            self.executor = None
        
        if self.parent() and hasattr(self.parent(), '_usv_fleet_launcher'):
            self.parent()._usv_fleet_launcher = None
        
        event.accept()
