#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
飞艇专属：类 QGC 经纬高连续定点飞行规划与离线三维地形/高塔管理面板。

仅面向 bionic_airship 飞艇机架；其他机架（飞行球、海豚、无人船）不使用且可关闭。
功能：
1. 提前设置连续目标点（纬度、经度、海拔 AMSL / 相对地面 AGL、驻留时间），支持添加、编辑、删除、排序与 .plan/.json 存取；
2. 提前下载离线三维地形 (30m DEM) 与高塔/铁塔/高压线走廊数据库，支持导入本地 .hgt 与手动标绘高塔；
3. 自动判断安全飞行高度避开山体、高塔、铁塔，并绘制 QGC 风格航线三维地形剖面图；
4. 一键启动连续定点飞行，按航点序号依次下发全球经纬高目标（附带机载卫星定位三维高度避障开关）。
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import time
from typing import Callable, Dict, List, Optional

from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
import numpy as np

from common_utils.geo_utils import GeoUtils
from common_utils.terrain_map import DEFAULT_OBSTACLE_HEIGHT_M, OfflineTerrainManager


class _OfflineMapDownloadWorker(QThread):
    """后台异步下载离线三维地形 DEM 与高塔/铁塔数据库，避免阻塞地面站 UI。"""

    progress = pyqtSignal(int, int, str)
    finished_ok = pyqtSignal(dict)
    failed = pyqtSignal(str)

    def __init__(
        self,
        terrain: OfflineTerrainManager,
        lat_min: float,
        lat_max: float,
        lon_min: float,
        lon_max: float,
        zoom: int = 12,
        include_osm: bool = True,
    ):
        super().__init__()
        self.terrain = terrain
        self.lat_min = lat_min
        self.lat_max = lat_max
        self.lon_min = lon_min
        self.lon_max = lon_max
        self.zoom = zoom
        self.include_osm = include_osm

    def run(self):
        try:
            res = self.terrain.download_region_offline(
                self.lat_min,
                self.lat_max,
                self.lon_min,
                self.lon_max,
                zoom=self.zoom,
                include_osm_towers=self.include_osm,
                progress_cb=lambda cur, tot, msg: self.progress.emit(cur, tot, msg),
            )
            self.finished_ok.emit(res)
        except Exception as exc:
            self.failed.emit(str(exc))


class _DownloadRegionDialog(QDialog):
    """框选经纬度范围预下载离线三维地图与高塔数据库对话框。"""

    def __init__(self, center_lat: float = 30.0, center_lon: float = 120.0, parent=None):
        super().__init__(parent)
        self.setWindowTitle("🌐 预下载离线三维地形与高塔数据库")
        self.setMinimumWidth(400)
        layout = QVBoxLayout(self)

        tip = QLabel(
            "按中心经纬度与覆盖半径预下载 30m 离线三维地形 (DEM) 及区域高压铁塔/高塔/输电线走廊，\n"
            "下载后永久缓存在 ~/.usv_maps/，外场断网可靠运行。"
        )
        tip.setWordWrap(True)
        layout.addWidget(tip)

        form = QFormLayout()
        self.spin_lat = QDoubleSpinBox()
        self.spin_lat.setRange(-85.0, 85.0)
        self.spin_lat.setDecimals(6)
        self.spin_lat.setValue(center_lat)
        form.addRow("中心纬度 (°):", self.spin_lat)

        self.spin_lon = QDoubleSpinBox()
        self.spin_lon.setRange(-180.0, 180.0)
        self.spin_lon.setDecimals(6)
        self.spin_lon.setValue(center_lon)
        form.addRow("中心经度 (°):", self.spin_lon)

        self.spin_radius_km = QDoubleSpinBox()
        self.spin_radius_km.setRange(1.0, 50.0)
        self.spin_radius_km.setDecimals(1)
        self.spin_radius_km.setValue(8.0)
        self.spin_radius_km.setSuffix(" km")
        form.addRow("覆盖半径:", self.spin_radius_km)

        self.spin_zoom = QSpinBox()
        self.spin_zoom.setRange(10, 13)
        self.spin_zoom.setValue(12)
        form.addRow("DEM 瓦片精度 (Zoom):", self.spin_zoom)

        self.chk_osm = QCheckBox("同步下载区域高压铁塔 / 通信塔 / 风电塔 / 输电线走廊 (OSM)")
        self.chk_osm.setChecked(True)
        form.addRow(self.chk_osm)

        layout.addLayout(form)

        btns = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        btns.button(QDialogButtonBox.Ok).setText("开始预下载")
        btns.button(QDialogButtonBox.Cancel).setText("取消")
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        layout.addWidget(btns)

    def get_bounds(self):
        clat = float(self.spin_lat.value())
        clon = float(self.spin_lon.value())
        r_m = float(self.spin_radius_km.value()) * 1000.0
        sw = GeoUtils.xyz_to_gps(-r_m, -r_m, 0.0, clat, clon, 0.0)
        ne = GeoUtils.xyz_to_gps(r_m, r_m, 0.0, clat, clon, 0.0)
        return (
            sw['lat'],
            ne['lat'],
            sw['lon'],
            ne['lon'],
            int(self.spin_zoom.value()),
            bool(self.chk_osm.isChecked()),
        )


class _TowerObstacleDialog(QDialog):
    """高塔 / 铁塔 / 临时塔吊障碍物管理对话框（查看、添加、删除）。"""

    def __init__(self, terrain: OfflineTerrainManager, default_lat: float, default_lon: float, parent=None):
        super().__init__(parent)
        self.terrain = terrain
        self.setWindowTitle("🗼 高塔 / 铁塔三维障碍物管理")
        self.resize(680, 440)

        layout = QVBoxLayout(self)

        # 添加表单
        add_box = QGroupBox("新增高塔 / 铁塔障碍物")
        form = QHBoxLayout(add_box)
        self.ed_name = QLineEdit("高压铁塔#1")
        self.cb_cat = QComboBox()
        for k, h in DEFAULT_OBSTACLE_HEIGHT_M.items():
            if k != 'power_line':
                self.cb_cat.addItem(f"{k} (默认{h:.0f}m)", k)
        self.sp_lat = QDoubleSpinBox()
        self.sp_lat.setRange(-90.0, 90.0)
        self.sp_lat.setDecimals(6)
        self.sp_lat.setValue(default_lat)
        self.sp_lon = QDoubleSpinBox()
        self.sp_lon.setRange(-180.0, 180.0)
        self.sp_lon.setDecimals(6)
        self.sp_lon.setValue(default_lon)
        self.sp_h = QDoubleSpinBox()
        self.sp_h.setRange(5.0, 600.0)
        self.sp_h.setValue(65.0)
        self.sp_h.setSuffix("m")
        self.sp_r = QDoubleSpinBox()
        self.sp_r.setRange(5.0, 300.0)
        self.sp_r.setValue(25.0)
        self.sp_r.setSuffix("m")
        btn_add = QPushButton("➕ 添加")
        btn_add.clicked.connect(self._on_add)

        form.addWidget(QLabel("名:"))
        form.addWidget(self.ed_name, 1)
        form.addWidget(self.cb_cat)
        form.addWidget(QLabel("纬:"))
        form.addWidget(self.sp_lat)
        form.addWidget(QLabel("经:"))
        form.addWidget(self.sp_lon)
        form.addWidget(QLabel("高:"))
        form.addWidget(self.sp_h)
        form.addWidget(QLabel("径:"))
        form.addWidget(self.sp_r)
        form.addWidget(btn_add)
        layout.addWidget(add_box)

        # 现有障碍物表
        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels(["ID", "名称", "类型", "纬度", "经度", "塔高(m)", "顶高AMSL(m)"])
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        layout.addWidget(self.table, 1)

        btn_row = QHBoxLayout()
        btn_del = QPushButton("🗑 删除选中障碍物")
        btn_del.clicked.connect(self._on_delete)
        btn_close = QPushButton("关闭")
        btn_close.clicked.connect(self.accept)
        btn_row.addWidget(btn_del)
        btn_row.addStretch(1)
        btn_row.addWidget(btn_close)
        layout.addLayout(btn_row)

        self._refresh_table()

    def _refresh_table(self):
        obs = self.terrain.list_point_obstacles()
        self.table.setRowCount(len(obs))
        for r, ob in enumerate(obs):
            vals = [
                str(ob.id), ob.name, ob.category,
                f"{ob.lat:.6f}", f"{ob.lon:.6f}",
                f"{ob.height_m:.1f}", f"{ob.top_alt_amsl:.1f}",
            ]
            for c, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                if c == 0:
                    item.setData(Qt.UserRole, ob.id)
                self.table.setItem(r, c, item)

    def _on_add(self):
        self.terrain.add_point_obstacle(
            name=self.ed_name.text().strip() or "高塔",
            category=str(self.cb_cat.currentData() or 'power_tower'),
            lat=float(self.sp_lat.value()),
            lon=float(self.sp_lon.value()),
            height_m=float(self.sp_h.value()),
            radius_m=float(self.sp_r.value()),
            source='manual',
        )
        self._refresh_table()

    def _on_delete(self):
        rows = sorted({idx.row() for idx in self.table.selectedIndexes()}, reverse=True)
        for r in rows:
            item = self.table.item(r, 0)
            if item is not None and item.data(Qt.UserRole) is not None:
                self.terrain.delete_point_obstacle(int(item.data(Qt.UserRole)))
        self._refresh_table()


@dataclass
class _VehicleMissionState:
    """单架飞艇独立的 QGC 经纬高航点与任务执行状态机。"""

    waypoints: List[Dict[str, object]] = field(default_factory=list)
    active: bool = False
    paused: bool = False
    idx: int = -1
    prep_stage: Optional[str] = None     # None | 'arming' | 'taking_off'
    prep_start_t: float = 0.0
    hold_deadline: Optional[float] = None
    auto_alt: bool = True
    onboard_guard: bool = True
    clearance_m: float = 100.0
    status_text: str = "待命：可在左侧地图左键点选，或输入经纬高 / ΔXΔYΔZ 添加飞艇航点"


class AirshipWaypointWidget(QWidget):
    """
    飞艇专属 QGC 式经纬高连续航点规划、离线三维地图与自动避障面板。
    支持多飞艇各自独立规划与并行执行：通过顶部下拉框切换不同编号飞艇，互不干扰。
    """

    status_message = pyqtSignal(str)
    terrain_overlay_changed = pyqtSignal(bool)
    preview_waypoints_changed = pyqtSignal(list)  # [{'x','y','z','name',...}] 供 3D 画布叠加预览

    def __init__(
        self,
        get_usv_list_func: Callable[[], list],
        send_global_goal_func: Callable[..., bool],
        stop_vehicle_func: Optional[Callable[[str], None]] = None,
        arm_vehicle_func: Optional[Callable[[str], None]] = None,
        takeoff_vehicle_func: Optional[Callable[[str, float], None]] = None,
        terrain_manager: Optional[OfflineTerrainManager] = None,
        parent=None,
    ):
        super().__init__(parent)
        self.get_usv_list_func = get_usv_list_func
        self.send_global_goal_func = send_global_goal_func
        self.stop_vehicle_func = stop_vehicle_func
        self.arm_vehicle_func = arm_vehicle_func
        self.takeoff_vehicle_func = takeoff_vehicle_func
        self.terrain = terrain_manager or OfflineTerrainManager()

        # 按飞艇编号 (usv_id) 独立维护各自航点与任务状态，实现多飞艇完全独立操作与并行飞行
        self._missions: Dict[str, _VehicleMissionState] = {}
        self._download_worker: Optional[_OfflineMapDownloadWorker] = None

        # 交互式离线二维地形地图状态（相对参考原点的 ENU 视野中心与半宽，单位米）
        self._map_center_xy = [0.0, 0.0]
        self._map_half_span_m = 1500.0
        self._map_pick_xy: Optional[tuple] = None
        self._map_pan_start = None
        self._last_pan_redraw_t = 0.0
        self._last_airship_items: List[tuple] = []
        self._last_origin_key: Optional[tuple] = None
        self._syncing_coords = False
        self._syncing_vehicle_ui = False
        self._default_origin = (30.0, 120.0, 47.0)

        # 统一后台 250ms 驱动所有活跃飞艇的自动解锁/起飞准备与到点驻留倒计时（多飞艇并行独立推进）
        self._prep_timer = QTimer(self)
        self._prep_timer.setInterval(250)
        self._prep_timer.timeout.connect(self._tick_launch_prep)
        self._prep_timer.start()

        self._setup_ui()
        self.refresh_airship_list()
        self._refresh_map_summary()
        self._sync_xyz_from_gps()
        self._sync_ui_for_current_vehicle()
        self._redraw_interactive_map()

    # -------------------- 多飞艇独立状态访问器与向后兼容属性 --------------------

    def _current_uid(self) -> str:
        if hasattr(self, 'cb_airship') and self.cb_airship is not None:
            uid = str(self.cb_airship.currentData() or '').lstrip('/')
            if uid:
                return uid
        return 'usv_01'

    def _get_mission(self, uid: Optional[str] = None) -> _VehicleMissionState:
        key = str(uid or self._current_uid()).lstrip('/') or 'usv_01'
        st = self._missions.get(key)
        if st is None:
            st = _VehicleMissionState()
            self._missions[key] = st
        return st

    @property
    def waypoints(self) -> List[Dict[str, object]]:
        return self._get_mission().waypoints

    @waypoints.setter
    def waypoints(self, value: List[Dict[str, object]]) -> None:
        self._get_mission().waypoints = list(value)

    @property
    def _mission_active(self) -> bool:
        return self._get_mission().active

    @_mission_active.setter
    def _mission_active(self, value: bool) -> None:
        self._get_mission().active = bool(value)

    @property
    def _mission_paused(self) -> bool:
        return self._get_mission().paused

    @_mission_paused.setter
    def _mission_paused(self, value: bool) -> None:
        self._get_mission().paused = bool(value)

    @property
    def _mission_idx(self) -> int:
        return self._get_mission().idx

    @_mission_idx.setter
    def _mission_idx(self, value: int) -> None:
        self._get_mission().idx = int(value)

    @property
    def _mission_usv_id(self) -> Optional[str]:
        return self._current_uid()

    def _sync_ui_for_current_vehicle(self):
        """切换编号飞艇时，将按钮、避障开关、净空、表格、剖面图与状态栏同步到当前飞艇的独立状态。"""
        uid = self._current_uid()
        ms = self._get_mission(uid)
        self._syncing_vehicle_ui = True
        try:
            self.chk_auto_alt.setChecked(ms.auto_alt)
            self.chk_onboard_guard.setChecked(ms.onboard_guard)
            self.spin_clearance.setValue(ms.clearance_m)
            self.btn_start.setEnabled(not ms.active)
            self.btn_pause.setEnabled(ms.active)
            self.btn_pause.setText("▶ 继续" if ms.paused else "⏸ 暂停")
            self.btn_stop.setEnabled(ms.active)
            self.lbl_run_status.setText(f"[{uid}] {ms.status_text}")
        finally:
            self._syncing_vehicle_ui = False
        self._refresh_table()
        self._redraw_profile()
        self._emit_3d_preview()

    def _on_vehicle_prefs_changed(self):
        if self._syncing_vehicle_ui:
            return
        ms = self._get_mission()
        ms.auto_alt = bool(self.chk_auto_alt.isChecked())
        ms.onboard_guard = bool(self.chk_onboard_guard.isChecked())
        ms.clearance_m = float(self.spin_clearance.value())

    def _setup_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # ==================== 1. 飞艇选择与总开关 ====================
        top_box = QGroupBox("🎈 飞艇专属 QGC 经纬高定点飞行（其他机架已自动隔离关闭）")
        top_lay = QVBoxLayout(top_box)
        row1 = QHBoxLayout()
        row1.addWidget(QLabel("目标飞艇:"))
        self.cb_airship = QComboBox()
        self.cb_airship.setMinimumWidth(140)
        self.cb_airship.currentIndexChanged.connect(self._on_airship_changed)
        row1.addWidget(self.cb_airship, 1)
        btn_refresh = QPushButton("🔄")
        btn_refresh.setToolTip("刷新在线飞艇列表")
        btn_refresh.setFixedWidth(30)
        btn_refresh.clicked.connect(self.refresh_airship_list)
        row1.addWidget(btn_refresh)

        self.chk_auto_alt = QCheckBox("自动避障判高")
        self.chk_auto_alt.setChecked(True)
        self.chk_auto_alt.setToolTip("添加或修正航点时，自动基于离线三维地图抬高并插入越障点避开山体/铁塔")
        self.chk_auto_alt.toggled.connect(self._on_vehicle_prefs_changed)
        self.chk_onboard_guard = QCheckBox("飞行过程卫星高度避障")
        self.chk_onboard_guard.setChecked(True)
        self.chk_onboard_guard.setToolTip("飞行途中由机载卫星定位 + 离线三维地图实时从高度上错开山体/铁塔")
        self.chk_onboard_guard.toggled.connect(self._on_vehicle_prefs_changed)
        self.chk_show_3d_terrain = QCheckBox("3D显示地形/铁塔")
        self.chk_show_3d_terrain.setChecked(False)
        self.chk_show_3d_terrain.toggled.connect(self.terrain_overlay_changed.emit)
        row1.addWidget(self.chk_auto_alt)
        row1.addWidget(self.chk_onboard_guard)
        row1.addWidget(self.chk_show_3d_terrain)
        top_lay.addLayout(row1)
        root.addWidget(top_box)

        # ==================== 主体左右分栏：左侧 QGC 离线地形选点地图 | 右侧录入与航点表 ====================
        main_split = QSplitter(Qt.Horizontal)

        # -------------------- 左侧：交互式离线地形地图 --------------------
        left_pane = QWidget()
        left_lay = QVBoxLayout(left_pane)
        left_lay.setContentsMargins(0, 0, 0, 0)
        left_lay.setSpacing(4)

        map_bar = QHBoxLayout()
        self.chk_click_add = QCheckBox("🎯 单击地图直接添加航点")
        self.chk_click_add.setChecked(True)
        self.chk_click_add.setToolTip("勾选：左键单击地图直接添加航点；取消勾选：仅将坐标填入右侧输入框方便微调")
        btn_center_origin = QPushButton("📍 原点")
        btn_center_origin.setToolTip("地图居中到参考原点 (0, 0)")
        btn_center_origin.clicked.connect(self._center_map_on_origin)
        btn_center_airship = QPushButton("🎈 飞艇")
        btn_center_airship.setToolTip("地图居中到飞艇当前实时 GPS 位置")
        btn_center_airship.clicked.connect(self._center_map_on_airship)
        btn_fit_map = QPushButton("🗺️ 全图")
        btn_fit_map.setToolTip("缩放到已下载 DEM 区域或全部航点范围")
        btn_fit_map.clicked.connect(self._fit_map_to_dem_or_waypoints)
        map_bar.addWidget(self.chk_click_add)
        map_bar.addStretch(1)
        map_bar.addWidget(btn_center_origin)
        map_bar.addWidget(btn_center_airship)
        map_bar.addWidget(btn_fit_map)
        left_lay.addLayout(map_bar)

        self.map_fig = Figure(figsize=(4.6, 4.2), dpi=92)
        self.map_ax = self.map_fig.add_subplot(111)
        self.map_canvas = FigureCanvas(self.map_fig)
        self.map_canvas.setMinimumSize(280, 260)
        self.map_canvas.mpl_connect('button_press_event', self._on_map_mouse_press)
        self.map_canvas.mpl_connect('button_release_event', self._on_map_mouse_release)
        self.map_canvas.mpl_connect('motion_notify_event', self._on_map_mouse_move)
        self.map_canvas.mpl_connect('scroll_event', self._on_map_scroll)
        left_lay.addWidget(self.map_canvas, 1)

        self.lbl_map_cursor = QLabel("左键单击拾取/加点 | 滚轮缩放 | 右键拖拽平移")
        self.lbl_map_cursor.setWordWrap(True)
        left_lay.addWidget(self.lbl_map_cursor)

        # 离线库操作条放在地图下方
        self.lbl_map_summary = QLabel("离线地图: 加载中...")
        self.lbl_map_summary.setWordWrap(True)
        left_lay.addWidget(self.lbl_map_summary)

        m_btns = QHBoxLayout()
        self.btn_dl_map = QPushButton("🌐 预下载三维地图")
        self.btn_dl_map.clicked.connect(self._open_download_dialog)
        self.btn_import_hgt = QPushButton("📂 导入SRTM")
        self.btn_import_hgt.clicked.connect(self._import_hgt_file)
        self.btn_towers = QPushButton("🗼 高塔/铁塔")
        self.btn_towers.clicked.connect(self._open_tower_dialog)
        m_btns.addWidget(self.btn_dl_map)
        m_btns.addWidget(self.btn_import_hgt)
        m_btns.addWidget(self.btn_towers)
        left_lay.addLayout(m_btns)

        self.dl_progress = QProgressBar()
        self.dl_progress.setVisible(False)
        left_lay.addWidget(self.dl_progress)

        main_split.addWidget(left_pane)

        # -------------------- 右侧：双模式坐标录入 + 航点列表 + 剖面图 + 执行控制 --------------------
        right_pane = QWidget()
        right_lay = QVBoxLayout(right_pane)
        right_lay.setContentsMargins(0, 0, 0, 0)
        right_lay.setSpacing(6)

        add_box = QGroupBox("📍 添加连续目标点（经纬高 ⇄ 相对原点 X/Y/Z 双向联动）")
        add_lay = QVBoxLayout(add_box)

        self.lbl_origin_info = QLabel("参考原点: 30.000000°, 120.000000°, 0.0m AMSL")
        self.lbl_origin_info.setStyleSheet("color: #80cbc4; font-size: 9pt;")
        add_lay.addWidget(self.lbl_origin_info)

        # 行1：经纬度输入
        g1 = QHBoxLayout()
        self.spin_lat = QDoubleSpinBox()
        self.spin_lat.setRange(-90.0, 90.0)
        self.spin_lat.setDecimals(6)
        self.spin_lat.setValue(30.000000)
        self.spin_lon = QDoubleSpinBox()
        self.spin_lon.setRange(-180.0, 180.0)
        self.spin_lon.setDecimals(6)
        self.spin_lon.setValue(120.000000)
        self.spin_lat.valueChanged.connect(self._sync_xyz_from_gps)
        self.spin_lon.valueChanged.connect(self._sync_xyz_from_gps)
        g1.addWidget(QLabel("纬:"))
        g1.addWidget(self.spin_lat, 1)
        g1.addWidget(QLabel("经:"))
        g1.addWidget(self.spin_lon, 1)
        add_lay.addLayout(g1)

        # 行2：相对原点 X / Y / Z (ENU 米) 偏移输入（双向联动）
        g_xyz = QHBoxLayout()
        self.spin_off_x = QDoubleSpinBox()
        self.spin_off_x.setRange(-50000.0, 50000.0)
        self.spin_off_x.setDecimals(1)
        self.spin_off_x.setSingleStep(50.0)
        self.spin_off_x.setSuffix(" m")
        self.spin_off_y = QDoubleSpinBox()
        self.spin_off_y.setRange(-50000.0, 50000.0)
        self.spin_off_y.setDecimals(1)
        self.spin_off_y.setSingleStep(50.0)
        self.spin_off_y.setSuffix(" m")
        self.spin_off_z = QDoubleSpinBox()
        self.spin_off_z.setRange(-500.0, 5000.0)
        self.spin_off_z.setDecimals(1)
        self.spin_off_z.setSingleStep(10.0)
        self.spin_off_z.setValue(120.0)
        self.spin_off_z.setSuffix(" m")
        self.spin_off_x.valueChanged.connect(self._sync_gps_from_xyz)
        self.spin_off_y.valueChanged.connect(self._sync_gps_from_xyz)
        self.spin_off_z.valueChanged.connect(self._sync_gps_from_xyz)
        g_xyz.addWidget(QLabel("ΔX(东):"))
        g_xyz.addWidget(self.spin_off_x, 1)
        g_xyz.addWidget(QLabel("ΔY(北):"))
        g_xyz.addWidget(self.spin_off_y, 1)
        g_xyz.addWidget(QLabel("ΔZ(高):"))
        g_xyz.addWidget(self.spin_off_z, 1)
        add_lay.addLayout(g_xyz)

        # 行3：高度模式、驻留与避障净空
        g2 = QHBoxLayout()
        self.spin_alt = QDoubleSpinBox()
        self.spin_alt.setRange(-200.0, 5000.0)
        self.spin_alt.setDecimals(1)
        self.spin_alt.setValue(120.0)
        self.spin_alt.setSuffix(" m")
        self.spin_alt.valueChanged.connect(self._sync_xyz_from_gps)
        self.cb_alt_mode = QComboBox()
        self.cb_alt_mode.addItems(["AMSL(海拔)", "AGL(离地)"])
        self.spin_hold = QDoubleSpinBox()
        self.spin_hold.setRange(0.0, 3600.0)
        self.spin_hold.setDecimals(0)
        self.spin_hold.setValue(0.0)
        self.spin_hold.setSuffix(" s")
        self.spin_clearance = QDoubleSpinBox()
        self.spin_clearance.setRange(10.0, 500.0)
        self.spin_clearance.setDecimals(0)
        self.spin_clearance.setValue(100.0)
        self.spin_clearance.setSuffix(" m")
        self.spin_clearance.setToolTip("全航段统一巡航高度高出规划路径最高山体/铁塔的最小净空（默认 ≥100m）")
        self.spin_clearance.valueChanged.connect(self._on_vehicle_prefs_changed)

        g2.addWidget(QLabel("高:"))
        g2.addWidget(self.spin_alt)
        g2.addWidget(self.cb_alt_mode)
        g2.addWidget(QLabel("驻留:"))
        g2.addWidget(self.spin_hold)
        g2.addWidget(QLabel("净空:"))
        g2.addWidget(self.spin_clearance)
        add_lay.addLayout(g2)

        g3 = QHBoxLayout()
        btn_add = QPushButton("➕ 添加航点")
        btn_add.clicked.connect(self._on_add_waypoint)
        btn_pick = QPushButton("📡 拾取飞艇GPS")
        btn_pick.clicked.connect(self._on_pick_current_gps)
        btn_auto_fix = QPushButton("🛡️ 自动避障判高")
        btn_auto_fix.clicked.connect(self.apply_terrain_safety_to_all)
        g3.addWidget(btn_add)
        g3.addWidget(btn_pick)
        g3.addWidget(btn_auto_fix)
        add_lay.addLayout(g3)
        right_lay.addWidget(add_box)

        # 连续航点列表（增加 X/Y 偏移显示）
        self.table = QTableWidget(0, 8)
        self.table.setHorizontalHeaderLabels(["#", "纬度", "经度", "偏移X,Y(m)", "海拔(m)", "驻留", "地面(m)", "状态"])
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setMinimumHeight(130)
        right_lay.addWidget(self.table, 1)

        ops = QHBoxLayout()
        btn_up = QPushButton("⬆")
        btn_up.setFixedWidth(34)
        btn_up.clicked.connect(lambda: self._move_selected(-1))
        btn_dn = QPushButton("⬇")
        btn_dn.setFixedWidth(34)
        btn_dn.clicked.connect(lambda: self._move_selected(1))
        btn_del = QPushButton("🗑 删除")
        btn_del.clicked.connect(self._on_delete_selected)
        btn_clr = QPushButton("清空")
        btn_clr.clicked.connect(self._on_clear_all)
        btn_save = QPushButton("💾 保存")
        btn_save.clicked.connect(self._on_save_plan)
        btn_load = QPushButton("📂 加载")
        btn_load.clicked.connect(self._on_load_plan)
        for b in (btn_up, btn_dn, btn_del, btn_clr, btn_save, btn_load):
            ops.addWidget(b)
        right_lay.addLayout(ops)

        # QGC 风格地形与铁塔垂直剖面图
        self.profile_fig = Figure(figsize=(4.2, 1.45), dpi=90)
        self.profile_ax = self.profile_fig.add_subplot(111)
        self.profile_canvas = FigureCanvas(self.profile_fig)
        self.profile_canvas.setMinimumHeight(115)
        self.profile_canvas.setMaximumHeight(155)
        right_lay.addWidget(self.profile_canvas)

        # 连续定点飞行执行控制
        run_row = QHBoxLayout()
        self.btn_start = QPushButton("▶ 开始连续定点飞行")
        self.btn_start.clicked.connect(self.start_mission)
        self.btn_pause = QPushButton("⏸ 暂停")
        self.btn_pause.setEnabled(False)
        self.btn_pause.clicked.connect(self.toggle_pause_mission)
        self.btn_stop = QPushButton("⏹ 停止")
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self.stop_mission)
        run_row.addWidget(self.btn_start, 2)
        run_row.addWidget(self.btn_pause, 1)
        run_row.addWidget(self.btn_stop, 1)
        right_lay.addLayout(run_row)

        self.lbl_run_status = QLabel("待命：可在左侧地图左键点选，或输入经纬高 / ΔXΔYΔZ 添加飞艇航点")
        self.lbl_run_status.setWordWrap(True)
        right_lay.addWidget(self.lbl_run_status)

        main_split.addWidget(right_pane)
        main_split.setStretchFactor(0, 5)
        main_split.setStretchFactor(1, 6)
        root.addWidget(main_split, 1)

        self._redraw_profile()

    # =========================================================================
    # 飞艇筛选与 GPS 读取
    # =========================================================================

    def _get_airships(self) -> List[dict]:
        usvs = self.get_usv_list_func() or []
        return [
            u for u in usvs
            if str(u.get('vehicle_type', '') or '').strip().lower() in ('bionic_airship', 'airship')
        ]

    def _airship_state_by_id(self, uid: str) -> Optional[dict]:
        key = str(uid or '').lstrip('/')
        for u in self._get_airships():
            if str(u.get('namespace', '')).lstrip('/') == key:
                return u
        return None

    def _selected_airship_state(self) -> Optional[dict]:
        return self._airship_state_by_id(self._current_uid())

    def _format_vehicle_badge(self, uid: str) -> str:
        ms = self._missions.get(uid)
        if ms is None:
            return ""
        if ms.active:
            if ms.paused:
                return f" | ⏸ {ms.idx + 1}/{len(ms.waypoints)}"
            if ms.prep_stage == 'arming':
                return " | 🔓解锁"
            if ms.prep_stage == 'taking_off':
                return " | 🛫起飞"
            return f" | ▶ {ms.idx + 1}/{len(ms.waypoints)}"
        if ms.waypoints:
            return f" | {len(ms.waypoints)}点"
        return ""

    def refresh_airship_list(self):
        airships = self._get_airships()
        if not airships:
            new_items = [(f"（无在线飞艇，默认 usv_01）{self._format_vehicle_badge('usv_01')}", "usv_01")]
        else:
            new_items = []
            for u in airships:
                uid = str(u.get('namespace', '')).lstrip('/')
                online_txt = '在线' if u.get('connected', False) else '离线'
                new_items.append((f"🎈 {uid} ({online_txt}{self._format_vehicle_badge(uid)})", uid))

        # 仅当在线飞艇列表、在线状态或任务进度标签真正变化时才更新下拉框，避免 5Hz 状态推流反复触发重绘卡死主线程
        if new_items != self._last_airship_items:
            prev = self.cb_airship.currentData()
            self._last_airship_items = list(new_items)
            self.cb_airship.blockSignals(True)
            try:
                self.cb_airship.clear()
                for label, uid in new_items:
                    self.cb_airship.addItem(label, uid)
                if prev:
                    idx = self.cb_airship.findData(prev)
                    if idx >= 0:
                        self.cb_airship.setCurrentIndex(idx)
            finally:
                self.cb_airship.blockSignals(False)

            if self.cb_airship.currentData() != prev:
                self._on_airship_changed()
                return

        # 若所选飞艇首次上报有效 EKF 原点（仅在原点值显著变化时同步一次，不频繁重绘）
        origin = self._get_reference_origin()
        origin_key = (round(origin[0], 5), round(origin[1], 5), round(origin[2], 1))
        if origin_key != self._last_origin_key:
            self._last_origin_key = origin_key
            self._update_origin_label()
            self._sync_xyz_from_gps()

        # 若当前选中飞艇任务正在执行且已完成起飞准备，实时刷新其避障爬高与囊压进度
        cur_uid = self._current_uid()
        ms = self._get_mission(cur_uid)
        if ms.active and (not ms.paused) and (ms.prep_stage is None) and (ms.hold_deadline is None):
            st = self._airship_state_by_id(cur_uid)
            if st:
                alt_now = float(st.get('altitude_amsl') or st.get('position_z') or 0.0)
                dp_pa = float(st.get('envelope_diff_pressure_pa') or 0.0)
                dp_str = f" | 囊压 {dp_pa:.0f}Pa" if st.get('envelope_pressure_valid') else ""
                if bool(st.get('terrain_orbit_climb', False)):
                    lbl = str(st.get('terrain_obstacle_label') or '前方高障')
                    safe_a = st.get('terrain_min_safe_alt_amsl')
                    tgt_s = f"{float(safe_a):.1f}m" if safe_a is not None else "--"
                    ms.status_text = f"🌀 山前爬高避障 ({lbl}): 当前海拔 {alt_now:.1f}m → 安全高度 {tgt_s}{dp_str}（达标后自动前飞）"
                elif bool(st.get('terrain_avoidance_active', False)):
                    lbl = str(st.get('terrain_obstacle_label') or '地形')
                    safe_a = st.get('terrain_min_safe_alt_amsl')
                    tgt_s = f"≥{float(safe_a):.0f}m" if safe_a is not None else ""
                    ms.status_text = f"🛡️ 飞往航点 #{ms.idx + 1}/{len(ms.waypoints)} [高度错开 {lbl} {tgt_s}] | 海拔 {alt_now:.1f}m{dp_str}"
                else:
                    ms.status_text = f"▶ 正在飞往航点 #{ms.idx + 1}/{len(ms.waypoints)} | 当前海拔 {alt_now:.1f}m{dp_str}"
                self.lbl_run_status.setText(f"[{cur_uid}] {ms.status_text}")

    def _on_airship_changed(self):
        self._last_origin_key = None
        self._update_origin_label()
        self._sync_xyz_from_gps()
        self._sync_ui_for_current_vehicle()
        self._redraw_interactive_map()

    def _get_reference_origin(self) -> tuple:
        """获取当前相对偏移 X/Y/Z 计算的参考原点 (lat, lon, alt_amsl)。"""
        st = self._selected_airship_state()
        if st and st.get('ref_origin_valid'):
            return float(st['ref_lat']), float(st['ref_lon']), float(st.get('ref_alt', 0.0))
        if st and st.get('global_position_valid'):
            return float(st['latitude']), float(st['longitude']), 0.0
        return self._default_origin

    def _update_origin_label(self):
        rlat, rlon, ralt = self._get_reference_origin()
        self.lbl_origin_info.setText(f"参考原点: {rlat:.6f}°, {rlon:.6f}°, {ralt:.1f}m AMSL")

    # =========================================================================
    # 经纬高 <-> 相对原点偏移 (ΔX 东, ΔY 北, ΔZ 天) 双向实时联动
    # =========================================================================

    def _sync_xyz_from_gps(self):
        if self._syncing_coords:
            return
        self._syncing_coords = True
        try:
            rlat, rlon, ralt = self._get_reference_origin()
            self._update_origin_label()
            lat = float(self.spin_lat.value())
            lon = float(self.spin_lon.value())
            alt = float(self.spin_alt.value())
            if self.cb_alt_mode.currentIndex() == 1:
                g = self.terrain.get_ground_elevation_amsl(lat, lon)
                alt_amsl = (float(g) if g is not None else 0.0) + alt
            else:
                alt_amsl = alt
            xyz = GeoUtils.gps_to_xyz(lat, lon, alt_amsl, rlat, rlon, ralt)
            self.spin_off_x.setValue(float(xyz['x']))
            self.spin_off_y.setValue(float(xyz['y']))
            self.spin_off_z.setValue(float(xyz['z']))
        finally:
            self._syncing_coords = False

    def _sync_gps_from_xyz(self):
        if self._syncing_coords:
            return
        self._syncing_coords = True
        try:
            rlat, rlon, ralt = self._get_reference_origin()
            self._update_origin_label()
            dx = float(self.spin_off_x.value())
            dy = float(self.spin_off_y.value())
            dz = float(self.spin_off_z.value())
            gps = GeoUtils.xyz_to_gps(dx, dy, dz, rlat, rlon, ralt)
            self.spin_lat.setValue(float(gps['lat']))
            self.spin_lon.setValue(float(gps['lon']))
            if self.cb_alt_mode.currentIndex() == 1:
                g = self.terrain.get_ground_elevation_amsl(gps['lat'], gps['lon'])
                self.spin_alt.setValue(float(gps['alt']) - (float(g) if g is not None else 0.0))
            else:
                self.spin_alt.setValue(float(gps['alt']))
            self._map_pick_xy = (dx, dy)
            self._redraw_interactive_map()
        finally:
            self._syncing_coords = False

    def add_waypoint_from_offset(
        self,
        dx_east_m: float,
        dy_north_m: float,
        dz_up_m: float,
        hold_sec: float = 0.0,
        name: str = '',
    ) -> None:
        """通过相对参考原点的偏移坐标 (ΔX东, ΔY北, ΔZ天, 米) 直接添加飞艇航点。"""
        rlat, rlon, ralt = self._get_reference_origin()
        gps = GeoUtils.xyz_to_gps(float(dx_east_m), float(dy_north_m), float(dz_up_m), rlat, rlon, ralt)
        self.add_waypoint(
            lat=gps['lat'],
            lon=gps['lon'],
            alt_val=gps['alt'],
            alt_mode='AMSL',
            hold_sec=hold_sec,
            name=name,
        )

    # =========================================================================
    # QGC 风格离线二维地形与铁塔交互选点地图
    # =========================================================================

    def _center_map_on_origin(self):
        self._map_center_xy = [0.0, 0.0]
        self._redraw_interactive_map()

    def _center_map_on_airship(self):
        st = self._selected_airship_state()
        if st and st.get('global_position_valid'):
            rlat, rlon, ralt = self._get_reference_origin()
            xyz = GeoUtils.gps_to_xyz(float(st['latitude']), float(st['longitude']), 0.0, rlat, rlon, ralt)
            self._map_center_xy = [float(xyz['x']), float(xyz['y'])]
        else:
            self._map_center_xy = [0.0, 0.0]
        self._redraw_interactive_map()

    def _fit_map_to_dem_or_waypoints(self):
        rlat, rlon, ralt = self._get_reference_origin()
        pts_xy = [(0.0, 0.0)]
        for wp in self.waypoints:
            xyz = GeoUtils.gps_to_xyz(float(wp['lat']), float(wp['lon']), 0.0, rlat, rlon, ralt)
            pts_xy.append((xyz['x'], xyz['y']))
        if len(pts_xy) > 1:
            xs = [p[0] for p in pts_xy]
            ys = [p[1] for p in pts_xy]
            self._map_center_xy = [0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))]
            span = max(max(xs) - min(xs), max(ys) - min(ys), 400.0)
            self._map_half_span_m = max(250.0, min(25000.0, span * 0.72))
        else:
            s = self.terrain.get_summary()
            b = s.get('bounds')
            if b:
                la0, la1, lo0, lo1 = b
                sw = GeoUtils.gps_to_xyz(la0, lo0, 0.0, rlat, rlon, ralt)
                ne = GeoUtils.gps_to_xyz(la1, lo1, 0.0, rlat, rlon, ralt)
                self._map_center_xy = [0.5 * (sw['x'] + ne['x']), 0.5 * (sw['y'] + ne['y'])]
                span = max(abs(ne['x'] - sw['x']), abs(ne['y'] - sw['y']), 1000.0)
                self._map_half_span_m = max(500.0, min(25000.0, span * 0.52))
            else:
                self._map_center_xy = [0.0, 0.0]
                self._map_half_span_m = 1500.0
        self._redraw_interactive_map()

    def on_map_pick(self, x_east_m: float, y_north_m: float):
        """处理地图左键拾取 (ENU 米)：同步填充输入框，并在勾选“单击直接添加”时立即加入航点列表。"""
        rlat, rlon, ralt = self._get_reference_origin()
        gps = GeoUtils.xyz_to_gps(float(x_east_m), float(y_north_m), 0.0, rlat, rlon, ralt)
        lat, lon = float(gps['lat']), float(gps['lon'])
        ground = self.terrain.get_ground_elevation_amsl(lat, lon)
        self._map_pick_xy = (float(x_east_m), float(y_north_m))

        self._syncing_coords = True
        try:
            self.spin_lat.setValue(lat)
            self.spin_lon.setValue(lon)
            self.spin_off_x.setValue(float(x_east_m))
            self.spin_off_y.setValue(float(y_north_m))
        finally:
            self._syncing_coords = False

        if self.chk_click_add.isChecked():
            mode = 'AGL' if self.cb_alt_mode.currentIndex() == 1 else 'AMSL'
            self.add_waypoint(
                lat=lat,
                lon=lon,
                alt_val=float(self.spin_alt.value()),
                alt_mode=mode,
                hold_sec=float(self.spin_hold.value()),
            )
            g_str = f"{ground:.0f}m" if ground is not None else "未知"
            self.lbl_map_cursor.setText(
                f"🎯 已从地图添加航点: ({lat:.6f}, {lon:.6f}) | 偏移({x_east_m:+.0f}, {y_north_m:+.0f})m | 地面 {g_str}"
            )
        else:
            g_str = f"{ground:.0f}m" if ground is not None else "未知"
            self.lbl_map_cursor.setText(
                f"📌 已拾取坐标填入右侧: ({lat:.6f}, {lon:.6f}) | 偏移({x_east_m:+.0f}, {y_north_m:+.0f})m | 地面 {g_str}"
            )
            self._redraw_interactive_map()

    def _on_map_mouse_press(self, event):
        if event.inaxes != self.map_ax or event.xdata is None or event.ydata is None:
            return
        if event.button == 1:
            self.on_map_pick(float(event.xdata), float(event.ydata))
        elif event.button == 3:
            self._map_pan_start = (float(event.xdata), float(event.ydata))

    def _on_map_mouse_release(self, event):
        if event.button == 3 and self._map_pan_start is not None:
            self._map_pan_start = None
            self._redraw_interactive_map()

    def _on_map_mouse_move(self, event):
        if event.inaxes != self.map_ax or event.xdata is None or event.ydata is None:
            return
        x_m, y_m = float(event.xdata), float(event.ydata)
        if self._map_pan_start is not None:
            import time as _time
            now_t = _time.monotonic()
            dx = self._map_pan_start[0] - x_m
            dy = self._map_pan_start[1] - y_m
            self._map_center_xy[0] += dx
            self._map_center_xy[1] += dy
            if (now_t - self._last_pan_redraw_t) >= 0.06:
                self._last_pan_redraw_t = now_t
                self._redraw_interactive_map()
            return
        rlat, rlon, ralt = self._get_reference_origin()
        gps = GeoUtils.xyz_to_gps(x_m, y_m, 0.0, rlat, rlon, ralt)
        g = self.terrain.get_ground_elevation_amsl(gps['lat'], gps['lon'])
        g_str = f"{g:.1f}m" if g is not None else "无DEM"
        self.lbl_map_cursor.setText(
            f"纬 {gps['lat']:.6f}°  经 {gps['lon']:.6f}°  |  偏移 X={x_m:+.0f}m, Y={y_m:+.0f}m  |  地形海拔: {g_str}"
        )

    def _on_map_scroll(self, event):
        if event.inaxes != self.map_ax:
            return
        factor = 0.78 if event.button == 'up' else 1.28
        new_span = max(150.0, min(30000.0, self._map_half_span_m * factor))
        if event.xdata is not None and event.ydata is not None:
            mx, my = float(event.xdata), float(event.ydata)
            ratio = new_span / max(1.0, self._map_half_span_m)
            self._map_center_xy[0] = mx + (self._map_center_xy[0] - mx) * ratio
            self._map_center_xy[1] = my + (self._map_center_xy[1] - my) * ratio
        self._map_half_span_m = new_span
        self._redraw_interactive_map()

    def _redraw_interactive_map(self):
        """绘制离线 DEM 山体高程彩图、等高线、高塔/铁塔、高压线走廊、原点、飞艇与航线。"""
        ax = self.map_ax
        ax.clear()
        ax.set_facecolor('#101720')
        self.map_fig.patch.set_facecolor('#161b22')
        ax.tick_params(colors='#b0bec5', labelsize=7)
        for sp in ax.spines.values():
            sp.set_color('#355270')

        cx, cy = float(self._map_center_xy[0]), float(self._map_center_xy[1])
        half = float(self._map_half_span_m)
        x0, x1 = cx - half, cx + half
        y0, y1 = cy - half, cy + half

        rlat, rlon, ralt = self._get_reference_origin()
        sw = GeoUtils.xyz_to_gps(x0, y0, 0.0, rlat, rlon, ralt)
        ne = GeoUtils.xyz_to_gps(x1, y1, 0.0, rlat, rlon, ralt)

        # 1) 离线 DEM 高程彩图与等高线
        grid = self.terrain.sample_dem_grid(sw['lat'], ne['lat'], sw['lon'], ne['lon'], rows=84, cols=84)
        if grid is not None and np.any(np.isfinite(grid)):
            ax.imshow(
                grid,
                extent=[x0, x1, y0, y1],
                origin='upper',
                cmap='terrain',
                alpha=0.82,
                aspect='equal',
                interpolation='bilinear',
            )
            valid_vals = grid[np.isfinite(grid)]
            if valid_vals.size > 10 and (float(np.max(valid_vals)) - float(np.min(valid_vals))) > 5.0:
                xs_c = np.linspace(x0, x1, grid.shape[1])
                ys_c = np.linspace(y1, y0, grid.shape[0])
                try:
                    cs = ax.contour(xs_c, ys_c, grid, levels=6, colors='#cfd8dc', linewidths=0.45, alpha=0.55)
                    ax.clabel(cs, inline=True, fontsize=6, fmt='%.0fm', colors='#eceff1')
                except Exception:
                    pass
        else:
            ax.text(
                0.5, 0.94, "当前视野无离线DEM瓦片（点击下方“预下载三维地图”）",
                color='#ffb74d', ha='center', va='top', fontsize=7.5, transform=ax.transAxes,
            )

        # 2) 高压输电线走廊（直接读取内存缓存，避免重绘期间高频读写 SQLite）
        for cor in getattr(self.terrain, '_corridor_obstacles', ()):
            if len(cor.points) < 2:
                continue
            cxs, cys = [], []
            for la, lo in cor.points:
                p = GeoUtils.gps_to_xyz(la, lo, 0.0, rlat, rlon, ralt)
                cxs.append(p['x'])
                cys.append(p['y'])
            ax.plot(cxs, cys, '--', color='#ff9800', linewidth=1.4, alpha=0.85)

        # 3) 高塔 / 铁塔障碍物（直接读取内存缓存）
        for ob in getattr(self.terrain, '_point_obstacles', ()):
            p = GeoUtils.gps_to_xyz(ob.lat, ob.lon, 0.0, rlat, rlon, ralt)
            if x0 <= p['x'] <= x1 and y0 <= p['y'] <= y1:
                ax.plot(p['x'], p['y'], '^', color='#ff5252', markersize=6.5, markeredgecolor='#ffffff', markeredgewidth=0.6)
                ax.text(p['x'] + half * 0.015, p['y'] + half * 0.015, f"{ob.name}({ob.top_alt_amsl:.0f}m)",
                        color='#ff8a80', fontsize=6.5)

        # 4) 参考原点 (0, 0)
        ax.plot(0.0, 0.0, '+', color='#ffd54f', markersize=9, markeredgewidth=1.6)
        ax.text(half * 0.018, -half * 0.03, "原点(0,0)", color='#ffd54f', fontsize=7)

        # 5) 全部在线飞艇实时位置（当前选中飞艇高亮，其他飞艇同步显示便于多艇协同观察）
        cur_uid = self._current_uid()
        for u in self._get_airships():
            if not u.get('global_position_valid'):
                continue
            uid = str(u.get('namespace', 'airship')).lstrip('/')
            ap = GeoUtils.gps_to_xyz(float(u['latitude']), float(u['longitude']), 0.0, rlat, rlon, ralt)
            is_sel = (uid == cur_uid)
            col_v = '#00e676' if is_sel else '#81c784'
            ax.plot(ap['x'], ap['y'], 'o', color=col_v, markersize=7.8 if is_sel else 5.8,
                    markeredgecolor='#ffffff', markeredgewidth=1.0 if is_sel else 0.6)
            ax.text(ap['x'] + half * 0.02, ap['y'] + half * 0.02, uid,
                    color=col_v, fontsize=7.5 if is_sel else 6.5, fontweight='bold' if is_sel else 'normal')

        # 6) 已规划连续航点连线与编号
        if self.waypoints:
            wxs, wys = [], []
            for i, wp in enumerate(self.waypoints):
                p = GeoUtils.gps_to_xyz(float(wp['lat']), float(wp['lon']), 0.0, rlat, rlon, ralt)
                wxs.append(p['x'])
                wys.append(p['y'])
                col = '#ffb300' if wp.get('auto_inserted') else ('#00e676' if (self._mission_active and i == self._mission_idx) else '#00e5ff')
                ax.plot(p['x'], p['y'], 'o', color=col, markersize=6, markeredgecolor='#0d1b2a', markeredgewidth=0.8)
                ax.text(p['x'] + half * 0.018, p['y'] - half * 0.028, f"#{i + 1} ({float(wp['alt_amsl']):.0f}m)",
                        color=col, fontsize=7, fontweight='bold')
            if len(wxs) >= 2:
                ax.plot(wxs, wys, '-', color='#00e5ff', linewidth=1.6, alpha=0.9)

        # 7) 拾取准星
        if self._map_pick_xy is not None:
            px, py = self._map_pick_xy
            ax.plot(px, py, 'x', color='#ffffff', markersize=8, markeredgewidth=1.4)

        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
        ax.set_aspect('equal', adjustable='box')
        ax.set_xlabel("东向偏移 ΔX (m)", color='#cfd8dc', fontsize=7.5)
        ax.set_ylabel("北向偏移 ΔY (m)", color='#cfd8dc', fontsize=7.5)
        ax.grid(True, color='#263238', linestyle=':', linewidth=0.6)
        self.map_fig.tight_layout(pad=0.6)
        self.map_canvas.draw_idle()

    def _refresh_map_summary(self):
        s = self.terrain.get_summary()
        self.lbl_map_summary.setText(
            f"离线库: DEM瓦片 {s['dem_tile_count']} 块 | 高塔/铁塔 {s['point_obstacle_count']} 座 | "
            f"高压线走廊 {s['corridor_obstacle_count']} 条  ({s['map_dir']})"
        )

    # =========================================================================
    # 离线三维地图与障碍物交互
    # =========================================================================

    def _open_download_dialog(self):
        st = self._selected_airship_state()
        clat = float(st['latitude']) if (st and st.get('global_position_valid')) else float(self.spin_lat.value())
        clon = float(st['longitude']) if (st and st.get('global_position_valid')) else float(self.spin_lon.value())
        dlg = _DownloadRegionDialog(clat, clon, self)
        if dlg.exec_() != QDialog.Accepted:
            return
        la0, la1, lo0, lo1, zoom, inc_osm = dlg.get_bounds()
        self.btn_dl_map.setEnabled(False)
        self.dl_progress.setVisible(True)
        self.dl_progress.setValue(0)

        self._download_worker = _OfflineMapDownloadWorker(
            self.terrain, la0, la1, lo0, lo1, zoom=zoom, include_osm=inc_osm
        )
        self._download_worker.progress.connect(self._on_dl_progress)
        self._download_worker.finished_ok.connect(self._on_dl_done)
        self._download_worker.failed.connect(self._on_dl_failed)
        self._download_worker.start()

    def _on_dl_progress(self, cur: int, tot: int, msg: str):
        self.dl_progress.setMaximum(max(1, tot))
        self.dl_progress.setValue(cur)
        self.lbl_run_status.setText(msg)

    def _on_dl_done(self, res: dict):
        self.btn_dl_map.setEnabled(True)
        self.dl_progress.setVisible(False)
        self._refresh_map_summary()
        msg = (
            f"✅ 离线三维地图下载完成: DEM瓦片 {res.get('dem_tiles', 0)} 块, "
            f"高塔/铁塔 {res.get('towers_added', 0)} 座, 高压线走廊 {res.get('corridors_added', 0)} 条"
        )
        self.lbl_run_status.setText(msg)
        self.status_message.emit(msg)
        if self.waypoints and self.chk_auto_alt.isChecked():
            self.apply_terrain_safety_to_all()
        else:
            self._redraw_profile()
            self._redraw_interactive_map()

    def _on_dl_failed(self, err: str):
        self.btn_dl_map.setEnabled(True)
        self.dl_progress.setVisible(False)
        self.lbl_run_status.setText(f"⚠️ 离线地图下载失败: {err}")
        self.status_message.emit(f"⚠️ 离线三维地图下载失败: {err}")

    def _import_hgt_file(self):
        path, _ = QFileDialog.getOpenFileName(self, "导入本地 SRTM (.hgt) 离线高程文件", "", "SRTM HGT (*.hgt *.HGT);;All Files (*)")
        if not path:
            return
        try:
            self.terrain.import_srtm_hgt(path)
            self._refresh_map_summary()
            self.status_message.emit(f"✅ 已导入离线 SRTM 地形文件: {path}")
            self._redraw_profile()
            self._redraw_interactive_map()
        except Exception as exc:
            QMessageBox.warning(self, "导入失败", str(exc))

    def _open_tower_dialog(self):
        dlg = _TowerObstacleDialog(self.terrain, float(self.spin_lat.value()), float(self.spin_lon.value()), self)
        dlg.exec_()
        self._refresh_map_summary()
        if self.waypoints and self.chk_auto_alt.isChecked():
            self.apply_terrain_safety_to_all()
        else:
            self._redraw_profile()
            self._redraw_interactive_map()

    # =========================================================================
    # 航点 CRUD 与自动避障判高
    # =========================================================================

    def add_waypoint(
        self,
        lat: float,
        lon: float,
        alt_val: float,
        alt_mode: str = 'AMSL',
        hold_sec: float = 0.0,
        name: str = '',
    ) -> None:
        """程序化或 UI 添加单个经纬高目标点。"""
        ground = self.terrain.get_ground_elevation_amsl(lat, lon)
        if alt_mode.upper().startswith('AGL'):
            alt_amsl = (float(ground) if ground is not None else 0.0) + float(alt_val)
            mode_tag = 'AGL'
        else:
            alt_amsl = float(alt_val)
            mode_tag = 'AMSL'

        wp = {
            'name': name or f'WP{len(self.waypoints) + 1}',
            'lat': round(float(lat), 7),
            'lon': round(float(lon), 7),
            'alt_amsl': round(alt_amsl, 2),
            'alt_mode': mode_tag,
            'hold_sec': float(hold_sec),
            'auto_inserted': False,
            'terrain_ground_amsl': round(float(ground), 2) if ground is not None else 0.0,
            'auto_lifted_m': 0.0,
        }
        self.waypoints.append(wp)
        if self.chk_auto_alt.isChecked():
            self.apply_terrain_safety_to_all()
        else:
            self._refresh_table()
            self._redraw_profile()
            self._redraw_interactive_map()
            self._emit_3d_preview()

    def _on_add_waypoint(self):
        mode = 'AGL' if self.cb_alt_mode.currentIndex() == 1 else 'AMSL'
        self.add_waypoint(
            lat=float(self.spin_lat.value()),
            lon=float(self.spin_lon.value()),
            alt_val=float(self.spin_alt.value()),
            alt_mode=mode,
            hold_sec=float(self.spin_hold.value()),
        )

    def _on_pick_current_gps(self):
        st = self._selected_airship_state()
        if st and st.get('global_position_valid'):
            self.spin_lat.setValue(float(st['latitude']))
            self.spin_lon.setValue(float(st['longitude']))
            if float(st.get('altitude_amsl', 0.0)) != 0.0:
                self.spin_alt.setValue(float(st['altitude_amsl']))
            self.lbl_run_status.setText(
                f"📡 已拾取飞艇实时 GPS: ({st['latitude']:.6f}, {st['longitude']:.6f}, {st.get('altitude_amsl', 0.0):.1f}m)"
            )
        else:
            self.lbl_run_status.setText("⚠️ 所选飞艇尚未上报有效卫星 GPS 坐标")

    def _on_delete_selected(self):
        rows = sorted({idx.row() for idx in self.table.selectedIndexes()}, reverse=True)
        for r in rows:
            if 0 <= r < len(self.waypoints):
                self.waypoints.pop(r)
        self._refresh_table()
        self._redraw_profile()
        self._redraw_interactive_map()
        self._emit_3d_preview()

    def _move_selected(self, delta: int):
        rows = sorted({idx.row() for idx in self.table.selectedIndexes()})
        if len(rows) != 1:
            return
        r = rows[0]
        nr = r + delta
        if 0 <= nr < len(self.waypoints):
            self.waypoints[r], self.waypoints[nr] = self.waypoints[nr], self.waypoints[r]
            self._refresh_table()
            self.table.selectRow(nr)
            self._redraw_profile()
            self._redraw_interactive_map()
            self._emit_3d_preview()

    def _on_clear_all(self):
        if self._mission_active:
            self.stop_mission()
        self.waypoints.clear()
        self._refresh_table()
        self._redraw_profile()
        self._redraw_interactive_map()
        self._emit_3d_preview()

    def apply_terrain_safety_to_all(self):
        """对当前所有目标点与航段执行离线三维地形 + 高塔/铁塔自动判高与越障点生成。"""
        if not self.waypoints:
            return
        # 先移除历史自动插入的越障点，基于用户原始航点重新计算，避免重复叠加
        base_wps = [w for w in self.waypoints if not bool(w.get('auto_inserted', False))]
        safe_wps, notes = self.terrain.plan_terrain_safe_waypoints(
            base_wps,
            clearance_m=float(self.spin_clearance.value()),
        )
        self.waypoints = safe_wps
        self._refresh_table()
        self._redraw_profile()
        self._redraw_interactive_map()
        self._emit_3d_preview()
        if notes:
            summary = " | ".join(notes[:3]) + (f" (共{len(notes)}处避障修正)" if len(notes) > 3 else "")
            self.lbl_run_status.setText(f"🛡️ {summary}")
            for n in notes:
                self.status_message.emit(f"🛡️ [飞艇地形避障] {n}")
        else:
            self.lbl_run_status.setText("✅ 航线三维安全高度校验通过，无山体/铁塔冲突")

    def _refresh_table(self):
        rlat, rlon, ralt = self._get_reference_origin()
        self.table.setRowCount(len(self.waypoints))
        for i, wp in enumerate(self.waypoints):
            tag = "越障" if wp.get('auto_inserted') else (
                f"+{float(wp.get('auto_lifted_m', 0.0)):.0f}m" if float(wp.get('auto_lifted_m', 0.0)) > 0.1 else "OK"
            )
            if self._mission_active and i == self._mission_idx:
                tag = "▶ 飞往"
            elif self._mission_active and i < self._mission_idx:
                tag = "✅ 已过"
            xyz = GeoUtils.gps_to_xyz(float(wp['lat']), float(wp['lon']), float(wp['alt_amsl']), rlat, rlon, ralt)
            cols = [
                str(i + 1),
                f"{float(wp['lat']):.6f}",
                f"{float(wp['lon']):.6f}",
                f"{xyz['x']:+.0f},{xyz['y']:+.0f}",
                f"{float(wp['alt_amsl']):.1f}",
                f"{float(wp.get('hold_sec', 0.0)):.0f}s",
                f"{float(wp.get('terrain_ground_amsl', 0.0)):.0f}",
                tag,
            ]
            for c, txt in enumerate(cols):
                item = QTableWidgetItem(txt)
                if wp.get('auto_inserted'):
                    item.setForeground(QColor("#ffb300"))
                elif self._mission_active and i == self._mission_idx:
                    item.setForeground(QColor("#00e5ff"))
                self.table.setItem(i, c, item)

    def _redraw_profile(self):
        ax = self.profile_ax
        ax.clear()
        ax.set_facecolor('#161b22')
        self.profile_fig.patch.set_facecolor('#161b22')
        ax.tick_params(colors='#b0bec5', labelsize=7)
        for sp in ax.spines.values():
            sp.set_color('#355270')

        if len(self.waypoints) < 1:
            ax.text(0.5, 0.5, "添加 ≥2 个经纬高航点后显示三维地形与铁塔剖面", color='#90a4ae',
                    ha='center', va='center', fontsize=8, transform=ax.transAxes)
            self.profile_canvas.draw_idle()
            return

        xs, grounds, obs_tops = [], [], []
        wp_xs, wp_alts = [0.0], [float(self.waypoints[0]['alt_amsl'])]
        cum_d = 0.0
        for i in range(len(self.waypoints) - 1):
            w1, w2 = self.waypoints[i], self.waypoints[i + 1]
            prof = self.terrain.sample_corridor_profile(
                float(w1['lat']), float(w1['lon']), float(w2['lat']), float(w2['lon']),
                half_width_m=60.0, step_m=30.0,
            )
            for s in prof:
                xs.append(cum_d + s.dist_m)
                grounds.append(s.ground_amsl)
                obs_tops.append(s.obstacle_top_amsl)
            seg_d = prof[-1].dist_m if prof else 0.0
            cum_d += seg_d
            wp_xs.append(cum_d)
            wp_alts.append(float(w2['alt_amsl']))

        if xs:
            base_y = min(min(grounds), min(wp_alts)) - 15.0
            ax.fill_between(xs, base_y, grounds, color='#2e7d32', alpha=0.55, label='山体地形')
            # 标出高于地面的铁塔/高塔
            tower_x = [x for x, g, o in zip(xs, grounds, obs_tops) if o > g + 1.0]
            tower_o = [o for g, o in zip(grounds, obs_tops) if o > g + 1.0]
            tower_g = [g for g, o in zip(grounds, obs_tops) if o > g + 1.0]
            if tower_x:
                ax.vlines(tower_x, tower_g, tower_o, color='#ff5252', linewidth=2.2, label='高塔/铁塔')
            clr = float(self.spin_clearance.value()) + 4.4
            safe_env = [max(g, o) + clr for g, o in zip(grounds, obs_tops)]
            ax.plot(xs, safe_env, '--', color='#ff9800', linewidth=1.0, label='安全净空')

        ax.plot(wp_xs, wp_alts, '-o', color='#00e5ff', linewidth=1.6, markersize=4, label='飞艇航线')
        ax.set_xlabel("航程 (m)", color='#cfd8dc', fontsize=7)
        ax.set_ylabel("海拔 (m)", color='#cfd8dc', fontsize=7)
        ax.grid(True, color='#263238', linestyle=':', linewidth=0.6)
        self.profile_fig.tight_layout(pad=0.6)
        self.profile_canvas.draw_idle()

    def _emit_3d_preview(self):
        """将经纬高航点转换为局部 ENU 坐标供主界面 3D/2D 态势视图完整叠加绘制。"""
        if not self.waypoints:
            self.preview_waypoints_changed.emit([])
            return
        rlat, rlon, ralt = self._get_reference_origin()
        pts = []
        for idx, wp in enumerate(self.waypoints):
            xyz = GeoUtils.gps_to_xyz(float(wp['lat']), float(wp['lon']), float(wp['alt_amsl']), rlat, rlon, ralt)
            pts.append({'x': xyz['x'], 'y': xyz['y'], 'z': xyz['z'], 'name': f'WP{idx + 1}({float(wp["alt_amsl"]):.0f}m)'})
        self.preview_waypoints_changed.emit(pts)

    # =========================================================================
    # 保存 / 加载 QGC .plan 与 JSON
    # =========================================================================

    def _on_save_plan(self):
        if not self.waypoints:
            return
        path, _ = QFileDialog.getSaveFileName(self, "保存飞艇航线", "airship_mission.plan", "QGC Plan (*.plan);;JSON (*.json)")
        if not path:
            return
        if path.lower().endswith('.plan'):
            plan_obj = {
                'fileType': 'Plan',
                'version': 1,
                'groundStation': 'USV_Airship_GCS',
                'mission': {
                    'cruiseSpeed': 8,
                    'firmwareType': 12,
                    'vehicleType': 22,
                    'version': 2,
                    'items': [
                        {
                            'AMSLAltAboveTerrain': None,
                            'Altitude': float(wp['alt_amsl']),
                            'AltitudeMode': 2,  # AMSL
                            'autoContinue': True,
                            'command': 16,      # MAV_CMD_NAV_WAYPOINT
                            'doJumpId': i + 1,
                            'frame': 0,         # MAV_FRAME_GLOBAL (AMSL)
                            'params': [float(wp.get('hold_sec', 0.0)), 0, 0, None, float(wp['lat']), float(wp['lon']), float(wp['alt_amsl'])],
                            'type': 'SimpleItem',
                        }
                        for i, wp in enumerate(self.waypoints)
                    ],
                },
            }
            with open(path, 'w', encoding='utf-8') as f:
                json.dump(plan_obj, f, indent=2, ensure_ascii=False)
        else:
            with open(path, 'w', encoding='utf-8') as f:
                json.dump({'waypoints': self.waypoints}, f, indent=2, ensure_ascii=False)
        self.status_message.emit(f"💾 已保存飞艇经纬高航线 ({len(self.waypoints)} 点): {path}")

    def _on_load_plan(self):
        path, _ = QFileDialog.getOpenFileName(self, "加载飞艇航线", "", "QGC Plan / JSON (*.plan *.json)")
        if not path:
            return
        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = json.load(f)
            loaded: List[Dict[str, object]] = []
            if 'mission' in data and isinstance(data['mission'], dict):
                for idx, it in enumerate(data['mission'].get('items', [])):
                    params = it.get('params') or []
                    if len(params) >= 7 and params[4] is not None and params[5] is not None:
                        loaded.append({
                            'name': f'WP{idx + 1}',
                            'lat': float(params[4]),
                            'lon': float(params[5]),
                            'alt_amsl': float(params[6] if params[6] is not None else it.get('Altitude', 100.0)),
                            'alt_mode': 'AMSL',
                            'hold_sec': float(params[0] or 0.0),
                            'auto_inserted': False,
                            'terrain_ground_amsl': 0.0,
                            'auto_lifted_m': 0.0,
                        })
            elif 'waypoints' in data and isinstance(data['waypoints'], list):
                loaded = [dict(w) for w in data['waypoints']]
            self.waypoints = loaded
            if self.chk_auto_alt.isChecked():
                self.apply_terrain_safety_to_all()
            else:
                self._refresh_table()
                self._redraw_profile()
                self._emit_3d_preview()
            self.status_message.emit(f"📂 已加载飞艇航线 ({len(self.waypoints)} 点): {path}")
        except Exception as exc:
            QMessageBox.warning(self, "加载失败", str(exc))

    # =========================================================================
    # 多飞艇独立并行连续定点飞行执行引擎
    # =========================================================================

    def _set_vehicle_status(self, uid: str, text: str, emit_log: bool = False):
        ms = self._get_mission(uid)
        ms.status_text = text
        if uid == self._current_uid():
            self.lbl_run_status.setText(f"[{uid}] {text}")
        if emit_log:
            self.status_message.emit(f"[{uid}] {text}")

    def start_mission(self, uid: Optional[str] = None):
        target_uid = str(uid or self._current_uid()).lstrip('/')
        if not target_uid:
            return
        ms = self._get_mission(target_uid)
        if not ms.waypoints:
            QMessageBox.information(self, "提示", f"请先为飞艇 {target_uid} 添加至少一个经纬高目标点")
            return
        if target_uid == self._current_uid() and self.chk_auto_alt.isChecked():
            self.apply_terrain_safety_to_all()

        ms.active = True
        ms.paused = False
        ms.idx = 0
        ms.prep_stage = None
        ms.hold_deadline = None

        if target_uid == self._current_uid():
            self._sync_ui_for_current_vehicle()

        # 自动检查该飞艇是否已在空中就绪：未解锁自动解锁、在地面自动起飞，离地后无缝进入第 1 个航点
        st = self._airship_state_by_id(target_uid)
        if st is not None:
            is_armed = bool(st.get('armed', False))
            is_ready = bool(st.get('takeoff_ready', False)) or float((st.get('position') or {}).get('z', 0.0)) >= 8.0
            if (not is_armed) and self.arm_vehicle_func is not None:
                ms.prep_stage = 'arming'
                ms.prep_start_t = time.monotonic()
                self.arm_vehicle_func(target_uid)
                self._set_vehicle_status(target_uid, f"🔓 正在自动解锁飞艇 {target_uid}，解锁后立即起飞执行航线...", emit_log=True)
                self.refresh_airship_list()
                return
            if (not is_ready) and self.takeoff_vehicle_func is not None:
                self._start_auto_takeoff(target_uid)
                return

        self._dispatch_current_waypoint(target_uid)

    def _start_auto_takeoff(self, uid: str):
        ms = self._get_mission(uid)
        st = self._airship_state_by_id(uid) or {}
        takeoff_alt = max(15.0, float(st.get('takeoff_altitude') or 15.0))
        ms.prep_stage = 'taking_off'
        ms.prep_start_t = time.monotonic()
        if self.takeoff_vehicle_func is not None:
            self.takeoff_vehicle_func(uid, takeoff_alt)
        self._set_vehicle_status(uid, f"🛫 正在自动起飞飞艇 {uid} 至 {takeoff_alt:.0f}m 预高度，到位后立即执行连续航线...", emit_log=True)
        self.refresh_airship_list()

    def _tick_launch_prep(self):
        """250ms 统一轮询所有活跃飞艇的自动解锁/起飞准备及到点盘旋驻留倒计时（多飞艇互不干扰）。"""
        now_t = time.monotonic()
        for uid, ms in list(self._missions.items()):
            if not ms.active or ms.paused:
                continue

            # 1) 到点驻留倒计时推进
            if ms.hold_deadline is not None:
                rem = ms.hold_deadline - now_t
                if rem <= 0.0:
                    ms.hold_deadline = None
                    self._advance_next_waypoint(uid)
                else:
                    self._set_vehicle_status(uid, f"🌀 已到达航点 #{ms.idx + 1}，盘旋驻留剩余 {rem:.0f}s...")
                continue

            # 2) 自动解锁 / 起飞准备阶段推进
            if not ms.prep_stage:
                continue
            st = self._airship_state_by_id(uid) or {}
            elapsed = now_t - ms.prep_start_t
            cur_z = float((st.get('position') or {}).get('z', 0.0))

            if ms.prep_stage == 'arming':
                if bool(st.get('armed', False)):
                    is_ready = bool(st.get('takeoff_ready', False)) or cur_z >= 8.0
                    if is_ready or self.takeoff_vehicle_func is None:
                        ms.prep_stage = None
                        self._dispatch_current_waypoint(uid)
                    else:
                        self._start_auto_takeoff(uid)
                elif elapsed > 6.0:
                    ms.prep_stage = None
                    self._set_vehicle_status(uid, f"⚠️ 自动解锁 {uid} 超时，请检查预检后重试", emit_log=True)
                    self.stop_mission(uid)
                continue

            if ms.prep_stage == 'taking_off':
                if bool(st.get('takeoff_ready', False)) or cur_z >= 8.0:
                    ms.prep_stage = None
                    self._dispatch_current_waypoint(uid)
                else:
                    self._set_vehicle_status(uid, f"🛫 飞艇 {uid} 正在起飞离地 (当前 Z={cur_z:.1f}m)，离地后立即飞往航点 #1...")
                    if elapsed > 45.0:
                        ms.prep_stage = None
                        self._dispatch_current_waypoint(uid)

    def toggle_pause_mission(self, uid: Optional[str] = None):
        target_uid = str(uid or self._current_uid()).lstrip('/')
        ms = self._get_mission(target_uid)
        if not ms.active:
            return
        ms.paused = not ms.paused
        if ms.paused:
            ms.hold_deadline = None
            if self.stop_vehicle_func:
                self.stop_vehicle_func(target_uid)
            self._set_vehicle_status(target_uid, f"⏸ 飞艇 {target_uid} 已暂停，当前原地盘旋待命", emit_log=True)
        else:
            self._dispatch_current_waypoint(target_uid)
        if target_uid == self._current_uid():
            self._sync_ui_for_current_vehicle()
        self.refresh_airship_list()

    def stop_mission(self, uid: Optional[str] = None):
        target_uid = str(uid or self._current_uid()).lstrip('/')
        ms = self._get_mission(target_uid)
        ms.active = False
        ms.paused = False
        ms.idx = -1
        ms.prep_stage = None
        ms.hold_deadline = None
        if self.stop_vehicle_func and target_uid:
            self.stop_vehicle_func(target_uid)
        self._set_vehicle_status(target_uid, f"⏹ 飞艇 {target_uid} 定点航线任务已停止", emit_log=True)
        if target_uid == self._current_uid():
            self._sync_ui_for_current_vehicle()
        self.refresh_airship_list()

    def _dispatch_current_waypoint(self, uid: Optional[str] = None):
        target_uid = str(uid or self._current_uid()).lstrip('/')
        ms = self._get_mission(target_uid)
        if not ms.active or ms.paused:
            return
        if not (0 <= ms.idx < len(ms.waypoints)):
            ms.active = False
            ms.prep_stage = None
            ms.hold_deadline = None
            self._set_vehicle_status(target_uid, f"🎉 飞艇 {target_uid} 已完成全部 {len(ms.waypoints)} 个经纬高航点！", emit_log=True)
            if target_uid == self._current_uid():
                self._sync_ui_for_current_vehicle()
            self.refresh_airship_list()
            return

        wp = ms.waypoints[ms.idx]
        lat = float(wp['lat'])
        lon = float(wp['lon'])
        alt_amsl = float(wp['alt_amsl'])

        lx, ly, lz = 0.0, 0.0, alt_amsl
        st = self._airship_state_by_id(target_uid)
        if st and st.get('ref_origin_valid'):
            xyz = GeoUtils.gps_to_xyz(lat, lon, alt_amsl, float(st['ref_lat']), float(st['ref_lon']), float(st['ref_alt']))
            lx, ly, lz = xyz['x'], xyz['y'], xyz['z']

        ok = self.send_global_goal_func(
            usv_id=target_uid,
            x=lx,
            y=ly,
            z=lz,
            step=9000 + ms.idx + 1,
            task_name=f"airship_qgc_wp_{ms.idx + 1}",
            use_global_position=True,
            target_lat=lat,
            target_lon=lon,
            target_alt_amsl=alt_amsl,
            enable_terrain_avoidance=bool(ms.onboard_guard),
        )
        if ok:
            self._set_vehicle_status(
                target_uid,
                f"▶ 正在飞往航点 #{ms.idx + 1}/{len(ms.waypoints)}: ({lat:.6f}, {lon:.6f}, {alt_amsl:.1f}m AMSL)",
                emit_log=True,
            )
        else:
            self._set_vehicle_status(target_uid, f"❌ 航点 #{ms.idx + 1} 下发失败，请检查飞艇连接")
        if target_uid == self._current_uid():
            self._refresh_table()
        self.refresh_airship_list()

    def on_navigation_result(self, result_data: dict):
        """接收地面站导航到达结果信号，精准路由至对应编号飞艇独立推进下一航点。"""
        if not isinstance(result_data, dict):
            return
        uid = str(result_data.get('usv_id', '')).lstrip('/')
        ms = self._missions.get(uid)
        if ms is None or (not ms.active) or ms.paused:
            return
        if not bool(result_data.get('success', False)):
            ms.active = False
            ms.paused = False
            ms.prep_stage = None
            ms.hold_deadline = None
            self._set_vehicle_status(
                uid,
                f"⚠️ 航点 #{ms.idx + 1} 未成功到达: {result_data.get('message', '')}（任务已停止）",
                emit_log=True,
            )
            if uid == self._current_uid():
                self._sync_ui_for_current_vehicle()
            self.refresh_airship_list()
            return
        if 0 <= ms.idx < len(ms.waypoints):
            hold_s = float(ms.waypoints[ms.idx].get('hold_sec', 0.0) or 0.0)
            if hold_s > 0.5:
                ms.hold_deadline = time.monotonic() + hold_s
                self._set_vehicle_status(uid, f"🌀 已到达航点 #{ms.idx + 1}，盘旋驻留 {hold_s:.0f}s 后前往下一点...")
                return
        self._advance_next_waypoint(uid)

    def _advance_next_waypoint(self, uid: Optional[str] = None):
        target_uid = str(uid or self._current_uid()).lstrip('/')
        ms = self._get_mission(target_uid)
        if not ms.active or ms.paused:
            return
        ms.idx += 1
        self._dispatch_current_waypoint(target_uid)
