"""
Machine Config Widget - UI for configuring 2-wheel grinding machine
"""

import logging
from typing import Optional, List

from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
    QGroupBox, QLabel, QDoubleSpinBox, QSpinBox,
    QComboBox, QPushButton, QLineEdit, QMessageBox,
    QDialog, QDialogButtonBox, QTabWidget, QFrame,
    QTableWidget, QTableWidgetItem, QHeaderView,
    QCheckBox, QRadioButton, QButtonGroup
)
from PyQt6.QtCore import pyqtSignal, Qt
from PyQt6.QtGui import QColor

from ..managers.machine_config import (
    MachineConfig, WheelStation, OperationType, WheelChangeMethod,
    create_default_2wheel_config, GrindingSequence, MachineConfigManager
)
from ..managers.wheel_profile import WheelProfile, WheelProfileManager
from .wheel_profile_widget import WheelProfileWidget, WheelProfileDialog

logger = logging.getLogger(__name__)


class WheelStationWidget(QWidget):
    """Widget for configuring a single wheel station."""

    station_changed = pyqtSignal(int, object)  # station_id, WheelStation

    def __init__(self, station_id: int, parent=None):
        super().__init__(parent)
        self.station_id = station_id
        self.wheel_profile: Optional[WheelProfile] = None
        self._setup_ui()

    def _setup_ui(self):
        """Setup the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(5, 5, 5, 5)

        # Header
        header = QLabel(f"Station {self.station_id}")
        header.setStyleSheet("font-weight: bold; font-size: 14px;")
        layout.addWidget(header)

        # Wheel info frame
        frame = QFrame()
        frame.setFrameStyle(QFrame.Shape.StyledPanel)
        frame_layout = QVBoxLayout(frame)

        # Wheel name/type
        self.wheel_label = QLabel("No wheel assigned")
        self.wheel_label.setStyleSheet("color: gray;")
        frame_layout.addWidget(self.wheel_label)

        # Wheel details
        self.details_label = QLabel("")
        self.details_label.setStyleSheet("font-size: 11px;")
        frame_layout.addWidget(self.details_label)

        # Select wheel button
        self.select_btn = QPushButton("Select Wheel...")
        self.select_btn.clicked.connect(self._on_select_wheel)
        frame_layout.addWidget(self.select_btn)

        layout.addWidget(frame)

        # Operations this wheel handles
        ops_group = QGroupBox("Operations")
        ops_layout = QVBoxLayout(ops_group)

        self.op_checkboxes = {}
        for op in OperationType:
            cb = QCheckBox(op.value.replace("_", " ").title())
            cb.stateChanged.connect(self._on_operation_changed)
            self.op_checkboxes[op] = cb
            ops_layout.addWidget(cb)

        layout.addWidget(ops_group)

        # Position offsets
        offset_group = QGroupBox("Position Offsets")
        offset_layout = QFormLayout(offset_group)

        self.offset_x = QDoubleSpinBox()
        self.offset_x.setRange(-100, 100)
        self.offset_x.setSuffix(" mm")
        self.offset_x.valueChanged.connect(self._on_offset_changed)
        offset_layout.addRow("X:", self.offset_x)

        self.offset_y = QDoubleSpinBox()
        self.offset_y.setRange(-100, 100)
        self.offset_y.setSuffix(" mm")
        self.offset_y.valueChanged.connect(self._on_offset_changed)
        offset_layout.addRow("Y:", self.offset_y)

        self.offset_z = QDoubleSpinBox()
        self.offset_z.setRange(-100, 100)
        self.offset_z.setSuffix(" mm")
        self.offset_z.valueChanged.connect(self._on_offset_changed)
        offset_layout.addRow("Z:", self.offset_z)

        layout.addWidget(offset_group)

        layout.addStretch()

    def _on_select_wheel(self):
        """Open wheel selection dialog."""
        dialog = WheelProfileDialog(self)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            profile = dialog.get_selected_profile()
            if profile:
                self.set_wheel_profile(profile)
                self._emit_change()

    def _on_operation_changed(self, state):
        """Handle operation checkbox change."""
        self._emit_change()

    def _on_offset_changed(self):
        """Handle offset change."""
        self._emit_change()

    def _emit_change(self):
        """Emit station changed signal."""
        station = self.get_station()
        self.station_changed.emit(self.station_id, station)

    def set_wheel_profile(self, profile: WheelProfile):
        """Set the wheel profile for this station."""
        self.wheel_profile = profile
        self.wheel_label.setText(profile.name)
        self.wheel_label.setStyleSheet("color: black; font-weight: bold;")
        self.details_label.setText(
            f"{profile.wheel_type} | D{profile.diameter}mm | "
            f"{profile.abrasive_type}{profile.grit_size}"
        )

    def set_station(self, station: WheelStation):
        """Set station data."""
        if station.wheel_profile:
            self.set_wheel_profile(station.wheel_profile)

        # Set operations
        for op, cb in self.op_checkboxes.items():
            cb.blockSignals(True)
            cb.setChecked(op.value in station.operations)
            cb.blockSignals(False)

        # Set offsets
        self.offset_x.blockSignals(True)
        self.offset_y.blockSignals(True)
        self.offset_z.blockSignals(True)
        self.offset_x.setValue(station.position_offset_x)
        self.offset_y.setValue(station.position_offset_y)
        self.offset_z.setValue(station.position_offset_z)
        self.offset_x.blockSignals(False)
        self.offset_y.blockSignals(False)
        self.offset_z.blockSignals(False)

    def get_station(self) -> WheelStation:
        """Get current station configuration."""
        operations = [
            op.value for op, cb in self.op_checkboxes.items()
            if cb.isChecked()
        ]

        return WheelStation(
            station_id=self.station_id,
            wheel_profile=self.wheel_profile,
            operations=operations,
            position_offset_x=self.offset_x.value(),
            position_offset_y=self.offset_y.value(),
            position_offset_z=self.offset_z.value()
        )


class MachineConfigWidget(QWidget):
    """Widget for configuring the grinding machine."""

    config_changed = pyqtSignal(object)  # Emits MachineConfig

    def __init__(self, config: Optional[MachineConfig] = None):
        super().__init__()
        self.machine_config = config or create_default_2wheel_config()
        self._setup_ui()
        self._load_config(self.machine_config)

    def _setup_ui(self):
        """Setup the UI."""
        layout = QVBoxLayout(self)

        # Machine Info
        info_group = QGroupBox("Machine Information")
        info_layout = QFormLayout(info_group)

        self.name_edit = QLineEdit()
        self.name_edit.textChanged.connect(self._on_config_changed)
        info_layout.addRow("Name:", self.name_edit)

        self.controller_combo = QComboBox()
        self.controller_combo.addItems(["Mach3", "Mach4", "LinuxCNC", "Fanuc", "Siemens", "Other"])
        self.controller_combo.currentTextChanged.connect(self._on_config_changed)
        info_layout.addRow("Controller:", self.controller_combo)

        layout.addWidget(info_group)

        # Wheel Change Method
        change_group = QGroupBox("Wheel Change Method")
        change_layout = QVBoxLayout(change_group)

        self.change_method_group = QButtonGroup(self)

        self.manual_radio = QRadioButton("Manual (M0 pause)")
        self.manual_radio.setChecked(True)
        self.change_method_group.addButton(self.manual_radio)
        change_layout.addWidget(self.manual_radio)

        self.auto_radio = QRadioButton("Automatic (M6 tool change)")
        self.change_method_group.addButton(self.auto_radio)
        change_layout.addWidget(self.auto_radio)

        self.pack_radio = QRadioButton("Wheel Pack (multi-wheel spindle)")
        self.change_method_group.addButton(self.pack_radio)
        change_layout.addWidget(self.pack_radio)

        self.change_method_group.buttonClicked.connect(self._on_config_changed)

        layout.addWidget(change_group)

        # Wheel Stations
        stations_group = QGroupBox("Wheel Stations")
        stations_layout = QHBoxLayout(stations_group)

        self.station_widgets: List[WheelStationWidget] = []

        # Station 1
        self.station1_widget = WheelStationWidget(1)
        self.station1_widget.station_changed.connect(self._on_station_changed)
        stations_layout.addWidget(self.station1_widget)

        # Separator
        separator = QFrame()
        separator.setFrameShape(QFrame.Shape.VLine)
        separator.setFrameShadow(QFrame.Shadow.Sunken)
        stations_layout.addWidget(separator)

        # Station 2
        self.station2_widget = WheelStationWidget(2)
        self.station2_widget.station_changed.connect(self._on_station_changed)
        stations_layout.addWidget(self.station2_widget)

        self.station_widgets = [self.station1_widget, self.station2_widget]

        layout.addWidget(stations_group)

        # Operation Mapping Summary
        mapping_group = QGroupBox("Operation -> Wheel Mapping")
        mapping_layout = QVBoxLayout(mapping_group)

        self.mapping_table = QTableWidget()
        self.mapping_table.setColumnCount(2)
        self.mapping_table.setHorizontalHeaderLabels(["Operation", "Wheel Station"])
        self.mapping_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.mapping_table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.mapping_table.setMaximumHeight(150)
        mapping_layout.addWidget(self.mapping_table)

        layout.addWidget(mapping_group)

        # Safe Positions
        positions_group = QGroupBox("Safe Positions")
        positions_layout = QFormLayout(positions_group)

        # Safe Z
        self.safe_z_spin = QDoubleSpinBox()
        self.safe_z_spin.setRange(10, 200)
        self.safe_z_spin.setValue(50)
        self.safe_z_spin.setSuffix(" mm")
        self.safe_z_spin.valueChanged.connect(self._on_config_changed)
        positions_layout.addRow("Safe Z:", self.safe_z_spin)

        # Safe X
        self.safe_x_spin = QDoubleSpinBox()
        self.safe_x_spin.setRange(0, 300)
        self.safe_x_spin.setValue(100)
        self.safe_x_spin.setSuffix(" mm")
        self.safe_x_spin.valueChanged.connect(self._on_config_changed)
        positions_layout.addRow("Safe X:", self.safe_x_spin)

        layout.addWidget(positions_group)

        # Buttons
        btn_layout = QHBoxLayout()

        self.load_default_btn = QPushButton("Load Default")
        self.load_default_btn.clicked.connect(self._on_load_default)
        btn_layout.addWidget(self.load_default_btn)

        btn_layout.addStretch()

        self.apply_btn = QPushButton("Apply")
        self.apply_btn.clicked.connect(self._on_apply)
        btn_layout.addWidget(self.apply_btn)

        layout.addLayout(btn_layout)

    def _load_config(self, config: MachineConfig):
        """Load configuration into UI."""
        self.machine_config = config

        # Machine info
        self.name_edit.setText(config.name)
        idx = self.controller_combo.findText(config.controller)
        if idx >= 0:
            self.controller_combo.setCurrentIndex(idx)

        # Wheel change method
        if config.wheel_change_method == "manual":
            self.manual_radio.setChecked(True)
        elif config.wheel_change_method == "automatic":
            self.auto_radio.setChecked(True)
        elif config.wheel_change_method == "wheel_pack":
            self.pack_radio.setChecked(True)

        # Wheel stations
        for station in config.wheel_stations:
            if station.station_id == 1:
                self.station1_widget.set_station(station)
            elif station.station_id == 2:
                self.station2_widget.set_station(station)

        # Safe positions
        self.safe_z_spin.setValue(config.safe_z)
        self.safe_x_spin.setValue(config.safe_x)

        # Update mapping table
        self._update_mapping_table()

    def _update_mapping_table(self):
        """Update the operation mapping table."""
        # Build mapping from stations
        mapping = {}
        for widget in self.station_widgets:
            station = widget.get_station()
            for op_value in station.operations:
                mapping[op_value] = station.station_id

        # Update table
        self.mapping_table.setRowCount(len(OperationType))
        for row, op in enumerate(OperationType):
            # Operation name
            op_item = QTableWidgetItem(op.value.replace("_", " ").title())
            self.mapping_table.setItem(row, 0, op_item)

            # Assigned wheel
            station_id = mapping.get(op.value)
            if station_id:
                wheel_item = QTableWidgetItem(f"Station {station_id}")
                wheel_item.setForeground(QColor("green"))
            else:
                wheel_item = QTableWidgetItem("Not assigned")
                wheel_item.setForeground(QColor("gray"))
            self.mapping_table.setItem(row, 1, wheel_item)

    def _on_station_changed(self, station_id: int, station: WheelStation):
        """Handle station configuration change."""
        self._update_mapping_table()
        self._on_config_changed()

    def _on_config_changed(self):
        """Handle any config change."""
        config = self.get_config()
        self.config_changed.emit(config)

    def _on_load_default(self):
        """Load default 2-wheel configuration."""
        config = create_default_2wheel_config()
        self._load_config(config)
        QMessageBox.information(self, "Default Loaded",
                               "Default 2-wheel configuration loaded.\n"
                               "Station 1: 1A1 for End Face\n"
                               "Station 2: 12V9 for Clearances")

    def _on_apply(self):
        """Apply current configuration."""
        config = self.get_config()
        self.machine_config = config
        self.config_changed.emit(config)
        QMessageBox.information(self, "Applied", "Machine configuration applied.")

    def get_config(self) -> MachineConfig:
        """Get current configuration."""
        # Get wheel change method
        if self.manual_radio.isChecked():
            change_method = "manual"
        elif self.auto_radio.isChecked():
            change_method = "automatic"
        else:
            change_method = "wheel_pack"

        # Get stations
        stations = [w.get_station() for w in self.station_widgets]

        # Build operation map
        operation_map = {}
        for station in stations:
            for op_value in station.operations:
                operation_map[op_value] = station.station_id

        return MachineConfig(
            name=self.name_edit.text(),
            controller=self.controller_combo.currentText(),
            wheel_change_method=change_method,
            wheel_stations=stations,
            operation_wheel_map=operation_map,
            safe_z=self.safe_z_spin.value(),
            safe_x=self.safe_x_spin.value()
        )

    def set_config(self, config: MachineConfig):
        """Set the machine configuration."""
        self._load_config(config)


class MachineConfigDialog(QDialog):
    """Dialog for configuring the machine."""

    def __init__(self, parent=None, config: Optional[MachineConfig] = None):
        super().__init__(parent)
        self.setWindowTitle("Machine Configuration")
        self.setMinimumSize(700, 600)

        layout = QVBoxLayout(self)

        # Config widget
        self.config_widget = MachineConfigWidget(config)
        layout.addWidget(self.config_widget)

        # Dialog buttons
        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok |
            QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def get_config(self) -> MachineConfig:
        """Get the configured machine config."""
        return self.config_widget.get_config()
