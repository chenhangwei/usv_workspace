#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2026 chenhangwei
# 
# This file is part of the USV Workspace project.
# 
# Implementation of geofence dialog.
#
# Author: chenhangwei
# Date: 2026-01-26
from PyQt5.QtWidgets import (QDialog, QVBoxLayout, QHBoxLayout, QLabel, 
                             QDoubleSpinBox, QCheckBox, QPushButton, QGroupBox)
from PyQt5.QtCore import Qt
from gs_gui.style_manager import is_dark_theme
from gs_gui.i18n import t as _i18n_t

class GeofenceDialog(QDialog):
    def __init__(self, parent=None, current_bounds=None, current_enabled=False):
        super().__init__(parent)
        self.setWindowTitle(_i18n_t("电子围栏设置", "Geofence Settings"))
        self.current_bounds = current_bounds or {'x_min': -50.0, 'x_max': 50.0, 'y_min': -50.0, 'y_max': 50.0}
        self.current_enabled = current_enabled
        self.resize(400, 300)
        self._init_ui()
        
    def _init_ui(self):
        layout = QVBoxLayout()
        
        # 说明
        info_label = QLabel(_i18n_t(
            "设置矩形电子围栏。\n当USV超出此范围时，将自动切换到HOLD模式。",
            "Configure rectangular geofence bounds.\nVehicles exceeding this boundary automatically switch to HOLD.",
        ))
        info_label.setWordWrap(True)
        _info_color = '#AAAAAA' if is_dark_theme() else '#666666'
        info_label.setStyleSheet(f"color: {_info_color}; margin-bottom: 10px;")
        layout.addWidget(info_label)

        # 启用开关
        self.enable_checkbox = QCheckBox(_i18n_t("启用电子围栏监控", "Enable Geofence Monitoring"))
        self.enable_checkbox.setChecked(self.current_enabled)
        self.enable_checkbox.setStyleSheet("font-weight: bold; font-size: 10pt;")
        layout.addWidget(self.enable_checkbox)
        
        # 边界设置
        group_box = QGroupBox(_i18n_t("矩形边界 (坐标系: Local Frame / 米)", "Rectangular Bounds (Local Frame / m)"))
        grid = QVBoxLayout()
        
        # X Range
        x_layout = QHBoxLayout()
        x_layout.addWidget(QLabel("X Min:"))
        self.x_min_spin = QDoubleSpinBox()
        self.x_min_spin.setRange(-10000.0, 10000.0)
        self.x_min_spin.setValue(float(self.current_bounds['x_min']))
        self.x_min_spin.setSingleStep(10.0)
        x_layout.addWidget(self.x_min_spin)
        
        x_layout.addWidget(QLabel("X Max:"))
        self.x_max_spin = QDoubleSpinBox()
        self.x_max_spin.setRange(-10000.0, 10000.0)
        self.x_max_spin.setValue(float(self.current_bounds['x_max']))
        self.x_max_spin.setSingleStep(10.0)
        x_layout.addWidget(self.x_max_spin)
        grid.addLayout(x_layout)
        
        # Y Range
        y_layout = QHBoxLayout()
        y_layout.addWidget(QLabel("Y Min:"))
        self.y_min_spin = QDoubleSpinBox()
        self.y_min_spin.setRange(-10000.0, 10000.0)
        self.y_min_spin.setValue(float(self.current_bounds['y_min']))
        self.y_min_spin.setSingleStep(10.0)
        y_layout.addWidget(self.y_min_spin)
        
        y_layout.addWidget(QLabel("Y Max:"))
        self.y_max_spin = QDoubleSpinBox()
        self.y_max_spin.setRange(-10000.0, 10000.0)
        self.y_max_spin.setValue(float(self.current_bounds['y_max']))
        self.y_max_spin.setSingleStep(10.0)
        y_layout.addWidget(self.y_max_spin)
        grid.addLayout(y_layout)
        
        group_box.setLayout(grid)
        layout.addWidget(group_box)
        
        layout.addStretch()
        
        # Buttons
        btn_layout = QHBoxLayout()
        self.ok_btn = QPushButton(_i18n_t("确定", "OK"))
        self.ok_btn.clicked.connect(self.accept)
        _btn_bg = '#2D5887' if is_dark_theme() else '#0078d7'
        self.ok_btn.setStyleSheet(f"background-color: {_btn_bg}; color: white; padding: 6px;")
        self.cancel_btn = QPushButton(_i18n_t("取消", "Cancel"))
        self.cancel_btn.clicked.connect(self.reject)
        
        btn_layout.addWidget(self.cancel_btn)
        btn_layout.addWidget(self.ok_btn)
        layout.addLayout(btn_layout)
        
        self.setLayout(layout)
        
    def get_settings(self):
        bounds = {
            'x_min': self.x_min_spin.value(),
            'x_max': self.x_max_spin.value(),
            'y_min': self.y_min_spin.value(),
            'y_max': self.y_max_spin.value()
        }
        enabled = self.enable_checkbox.isChecked()
        return bounds, enabled
