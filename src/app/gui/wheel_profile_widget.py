"""
Wheel Profile Widget - UI for managing grinding wheel profiles
"""

import logging
from pathlib import Path
from typing import Optional

from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
    QGroupBox, QLabel, QDoubleSpinBox, QSpinBox,
    QComboBox, QPushButton, QLineEdit, QMessageBox,
    QDialog, QDialogButtonBox, QListWidget, QListWidgetItem,
    QTabWidget, QFrame
)
from PyQt6.QtCore import pyqtSignal, Qt

from ..managers.wheel_profile import (
    WheelProfile, WheelProfileManager, WheelType, AbrasiveType, BondType
)
from ..utils.config import Config

logger = logging.getLogger(__name__)


class WheelProfileWidget(QWidget):
    """Widget for displaying and editing wheel profile parameters."""

    # Signals
    profile_changed = pyqtSignal(object)  # Emits WheelProfile

    def __init__(self, config: Optional[Config] = None):
        super().__init__()
        self.config = config
        self.manager = WheelProfileManager()
        self.current_profile: Optional[WheelProfile] = None
        self._setup_ui()
        self._load_profiles()

    def _setup_ui(self):
        """Setup the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # Profile Selection Group
        select_group = QGroupBox("Wheel Profile")
        select_layout = QVBoxLayout(select_group)

        # Profile selector row
        selector_row = QHBoxLayout()

        self.profile_combo = QComboBox()
        self.profile_combo.setMinimumWidth(150)
        self.profile_combo.currentIndexChanged.connect(self._on_profile_selected)
        selector_row.addWidget(self.profile_combo, stretch=1)

        self.new_btn = QPushButton("New")
        self.new_btn.setMaximumWidth(50)
        self.new_btn.clicked.connect(self._on_new_profile)
        selector_row.addWidget(self.new_btn)

        self.save_btn = QPushButton("Save")
        self.save_btn.setMaximumWidth(50)
        self.save_btn.clicked.connect(self._on_save_profile)
        selector_row.addWidget(self.save_btn)

        select_layout.addLayout(selector_row)

        # Wheel Type
        type_row = QHBoxLayout()
        type_row.addWidget(QLabel("Type:"))
        self.type_combo = QComboBox()
        for wt in WheelType:
            self.type_combo.addItem(f"{wt.value} - {wt.name.replace('_', ' ').title()}", wt.value)
        self.type_combo.currentIndexChanged.connect(self._on_param_changed)
        type_row.addWidget(self.type_combo, stretch=1)
        select_layout.addLayout(type_row)

        layout.addWidget(select_group)

        # Geometry Group
        geom_group = QGroupBox("Geometry")
        geom_layout = QFormLayout(geom_group)

        # Diameter
        self.diameter_spin = QDoubleSpinBox()
        self.diameter_spin.setRange(50.0, 300.0)
        self.diameter_spin.setValue(125.0)
        self.diameter_spin.setSuffix(" mm")
        self.diameter_spin.setDecimals(1)
        self.diameter_spin.valueChanged.connect(self._on_param_changed)
        geom_layout.addRow("Diameter:", self.diameter_spin)

        # Width
        self.width_spin = QDoubleSpinBox()
        self.width_spin.setRange(3.0, 50.0)
        self.width_spin.setValue(15.0)
        self.width_spin.setSuffix(" mm")
        self.width_spin.setDecimals(1)
        self.width_spin.valueChanged.connect(self._on_param_changed)
        geom_layout.addRow("Width:", self.width_spin)

        # Wheel Angle (for dish/cup wheels)
        self.angle_spin = QDoubleSpinBox()
        self.angle_spin.setRange(0.0, 90.0)
        self.angle_spin.setValue(0.0)
        self.angle_spin.setSuffix(" deg")
        self.angle_spin.setDecimals(1)
        self.angle_spin.valueChanged.connect(self._on_param_changed)
        geom_layout.addRow("Wheel Angle:", self.angle_spin)

        # Edge Radius
        self.edge_radius_spin = QDoubleSpinBox()
        self.edge_radius_spin.setRange(0.0, 5.0)
        self.edge_radius_spin.setValue(0.5)
        self.edge_radius_spin.setSuffix(" mm")
        self.edge_radius_spin.setDecimals(2)
        self.edge_radius_spin.valueChanged.connect(self._on_param_changed)
        geom_layout.addRow("Edge Radius:", self.edge_radius_spin)

        layout.addWidget(geom_group)

        # Abrasive Group
        abrasive_group = QGroupBox("Abrasive")
        abrasive_layout = QFormLayout(abrasive_group)

        # Abrasive Type
        self.abrasive_combo = QComboBox()
        for at in AbrasiveType:
            self.abrasive_combo.addItem(f"{at.value} - {at.name.replace('_', ' ').title()}", at.value)
        self.abrasive_combo.currentIndexChanged.connect(self._on_param_changed)
        abrasive_layout.addRow("Type:", self.abrasive_combo)

        # Grit Size
        self.grit_spin = QSpinBox()
        self.grit_spin.setRange(60, 600)
        self.grit_spin.setValue(150)
        self.grit_spin.valueChanged.connect(self._on_param_changed)
        abrasive_layout.addRow("Grit Size:", self.grit_spin)

        # Bond Type
        self.bond_combo = QComboBox()
        for bt in BondType:
            self.bond_combo.addItem(f"{bt.value} - {bt.name.replace('_', ' ').title()}", bt.value)
        self.bond_combo.currentIndexChanged.connect(self._on_param_changed)
        abrasive_layout.addRow("Bond:", self.bond_combo)

        layout.addWidget(abrasive_group)

        # Operating Parameters Group
        oper_group = QGroupBox("Operating Parameters")
        oper_layout = QFormLayout(oper_group)

        # Recommended RPM
        self.rpm_spin = QSpinBox()
        self.rpm_spin.setRange(500, 10000)
        self.rpm_spin.setValue(3500)
        self.rpm_spin.setSuffix(" RPM")
        self.rpm_spin.valueChanged.connect(self._on_param_changed)
        oper_layout.addRow("Speed:", self.rpm_spin)

        # Max RPM
        self.max_rpm_spin = QSpinBox()
        self.max_rpm_spin.setRange(1000, 15000)
        self.max_rpm_spin.setValue(6000)
        self.max_rpm_spin.setSuffix(" RPM")
        self.max_rpm_spin.valueChanged.connect(self._on_param_changed)
        oper_layout.addRow("Max Speed:", self.max_rpm_spin)

        # Peripheral Speed
        self.peripheral_speed_spin = QDoubleSpinBox()
        self.peripheral_speed_spin.setRange(10.0, 50.0)
        self.peripheral_speed_spin.setValue(25.0)
        self.peripheral_speed_spin.setSuffix(" m/s")
        self.peripheral_speed_spin.setDecimals(1)
        self.peripheral_speed_spin.valueChanged.connect(self._on_param_changed)
        oper_layout.addRow("Peripheral:", self.peripheral_speed_spin)

        layout.addWidget(oper_group)

        # Wear Info (read-only display)
        wear_group = QGroupBox("Wear Status")
        wear_layout = QFormLayout(wear_group)

        self.wear_label = QLabel("0.000 mm")
        wear_layout.addRow("Current Wear:", self.wear_label)

        self.effective_dia_label = QLabel("125.0 mm")
        wear_layout.addRow("Effective Dia:", self.effective_dia_label)

        self.dress_btn = QPushButton("Reset After Dress")
        self.dress_btn.clicked.connect(self._on_dress_reset)
        wear_layout.addRow("", self.dress_btn)

        layout.addWidget(wear_group)

        layout.addStretch()

    def _load_profiles(self):
        """Load available profiles into combo box."""
        self.profile_combo.clear()
        self.profile_combo.addItem("-- Select Profile --", None)

        # Load from library
        self.manager._load_library()
        for name, profile in self.manager._profiles.items():
            self.profile_combo.addItem(name, name)

        # Add standard profiles if library is empty
        if self.profile_combo.count() <= 1:
            profiles = self.manager.create_standard_profiles()
            for p in profiles:
                self.profile_combo.addItem(p.name, p.name)

    def _on_profile_selected(self, index: int):
        """Handle profile selection from combo box."""
        if index <= 0:
            return

        name = self.profile_combo.currentData()
        if name:
            profile = self.manager.get_profile(name)
            if profile:
                self.set_profile(profile)

    def _on_new_profile(self):
        """Create a new profile."""
        dialog = NewProfileDialog(self)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            name = dialog.get_name()
            if name:
                # Create new profile with current values
                profile = self._get_current_values()
                profile.name = name
                self.manager.save_profile(profile)
                self._load_profiles()
                # Select the new profile
                idx = self.profile_combo.findData(name)
                if idx >= 0:
                    self.profile_combo.setCurrentIndex(idx)

    def _on_save_profile(self):
        """Save current profile."""
        if self.current_profile:
            profile = self._get_current_values()
            profile.name = self.current_profile.name
            self.manager.save_profile(profile)
            QMessageBox.information(self, "Saved", f"Profile '{profile.name}' saved.")
        else:
            self._on_new_profile()

    def _on_param_changed(self):
        """Handle parameter change."""
        profile = self._get_current_values()
        self._update_wear_display(profile)
        self._update_angle_visibility()
        self.profile_changed.emit(profile)

    def _update_angle_visibility(self):
        """Show/hide wheel angle based on type."""
        wheel_type = self.type_combo.currentData()
        # Dish and cup wheels need angle
        needs_angle = wheel_type in ["12V9", "11V9", "6A2"]
        self.angle_spin.setEnabled(needs_angle)
        if not needs_angle:
            self.angle_spin.setValue(0.0)

    def _update_wear_display(self, profile: WheelProfile):
        """Update wear status display."""
        self.wear_label.setText(f"{profile.current_wear:.3f} mm")
        self.effective_dia_label.setText(f"{profile.get_effective_diameter():.1f} mm")

    def _on_dress_reset(self):
        """Reset wear after dressing."""
        if self.current_profile:
            self.current_profile.reset_after_dress(0)
            self._update_wear_display(self.current_profile)
            QMessageBox.information(self, "Dress Reset", "Wear counter reset to 0.")

    def _get_current_values(self) -> WheelProfile:
        """Get current UI values as WheelProfile."""
        return WheelProfile(
            name=self.current_profile.name if self.current_profile else "New Profile",
            wheel_type=self.type_combo.currentData() or "1A1",
            diameter=self.diameter_spin.value(),
            width=self.width_spin.value(),
            wheel_angle=self.angle_spin.value(),
            edge_radius=self.edge_radius_spin.value(),
            abrasive_type=self.abrasive_combo.currentData() or "D",
            grit_size=self.grit_spin.value(),
            bond_type=self.bond_combo.currentData() or "B",
            recommended_rpm=self.rpm_spin.value(),
            max_rpm=self.max_rpm_spin.value(),
            peripheral_speed=self.peripheral_speed_spin.value(),
            current_wear=self.current_profile.current_wear if self.current_profile else 0.0
        )

    def set_profile(self, profile: WheelProfile):
        """Set the displayed profile."""
        self.current_profile = profile

        # Block signals during update
        self._block_signals(True)

        # Set wheel type
        idx = self.type_combo.findData(profile.wheel_type)
        if idx >= 0:
            self.type_combo.setCurrentIndex(idx)

        # Set geometry
        self.diameter_spin.setValue(profile.diameter)
        self.width_spin.setValue(profile.width)
        self.angle_spin.setValue(profile.wheel_angle)
        self.edge_radius_spin.setValue(profile.edge_radius)

        # Set abrasive
        idx = self.abrasive_combo.findData(profile.abrasive_type)
        if idx >= 0:
            self.abrasive_combo.setCurrentIndex(idx)
        self.grit_spin.setValue(profile.grit_size)
        idx = self.bond_combo.findData(profile.bond_type)
        if idx >= 0:
            self.bond_combo.setCurrentIndex(idx)

        # Set operating params
        self.rpm_spin.setValue(profile.recommended_rpm)
        self.max_rpm_spin.setValue(profile.max_rpm)
        self.peripheral_speed_spin.setValue(profile.peripheral_speed)

        self._block_signals(False)

        # Update displays
        self._update_wear_display(profile)
        self._update_angle_visibility()
        self.profile_changed.emit(profile)

    def _block_signals(self, block: bool):
        """Block/unblock signals from all input widgets."""
        widgets = [
            self.type_combo, self.diameter_spin, self.width_spin,
            self.angle_spin, self.edge_radius_spin, self.abrasive_combo,
            self.grit_spin, self.bond_combo, self.rpm_spin,
            self.max_rpm_spin, self.peripheral_speed_spin
        ]
        for w in widgets:
            w.blockSignals(block)

    def get_profile(self) -> Optional[WheelProfile]:
        """Get the current wheel profile."""
        return self._get_current_values()


class NewProfileDialog(QDialog):
    """Dialog for creating a new profile."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("New Wheel Profile")
        self.setMinimumWidth(300)

        layout = QVBoxLayout(self)

        # Name input
        form = QFormLayout()
        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText("Enter profile name...")
        form.addRow("Name:", self.name_edit)
        layout.addLayout(form)

        # Buttons
        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok |
            QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def get_name(self) -> str:
        return self.name_edit.text().strip()


class WheelProfileDialog(QDialog):
    """Dialog for selecting/editing wheel profiles."""

    def __init__(self, parent=None, manager: Optional[WheelProfileManager] = None):
        super().__init__(parent)
        self.setWindowTitle("Wheel Profile Library")
        self.setMinimumSize(600, 500)

        self.manager = manager or WheelProfileManager()
        self.selected_profile: Optional[WheelProfile] = None

        self._setup_ui()
        self._load_profiles()

    def _setup_ui(self):
        """Setup the UI."""
        layout = QHBoxLayout(self)

        # Left side - profile list
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)

        left_layout.addWidget(QLabel("Available Profiles:"))

        self.profile_list = QListWidget()
        self.profile_list.currentItemChanged.connect(self._on_selection_changed)
        left_layout.addWidget(self.profile_list)

        # List buttons
        list_buttons = QHBoxLayout()
        self.add_btn = QPushButton("Add")
        self.add_btn.clicked.connect(self._on_add)
        list_buttons.addWidget(self.add_btn)

        self.delete_btn = QPushButton("Delete")
        self.delete_btn.clicked.connect(self._on_delete)
        list_buttons.addWidget(self.delete_btn)
        left_layout.addLayout(list_buttons)

        layout.addWidget(left_panel, stretch=1)

        # Right side - profile editor
        self.profile_widget = WheelProfileWidget()
        layout.addWidget(self.profile_widget, stretch=2)

        # Dialog buttons
        button_layout = QVBoxLayout()
        button_layout.addStretch()

        self.select_btn = QPushButton("Select")
        self.select_btn.clicked.connect(self._on_select)
        button_layout.addWidget(self.select_btn)

        self.cancel_btn = QPushButton("Cancel")
        self.cancel_btn.clicked.connect(self.reject)
        button_layout.addWidget(self.cancel_btn)

        layout.addLayout(button_layout)

    def _load_profiles(self):
        """Load profiles into list."""
        self.profile_list.clear()
        self.manager._load_library()

        for name, profile in self.manager._profiles.items():
            item = QListWidgetItem(name)
            item.setData(Qt.ItemDataRole.UserRole, profile)
            self.profile_list.addItem(item)

        # Add standard profiles if empty
        if self.profile_list.count() == 0:
            for profile in self.manager.create_standard_profiles():
                item = QListWidgetItem(profile.name)
                item.setData(Qt.ItemDataRole.UserRole, profile)
                self.profile_list.addItem(item)

    def _on_selection_changed(self, current: QListWidgetItem, previous: QListWidgetItem):
        """Handle list selection change."""
        if current:
            profile = current.data(Qt.ItemDataRole.UserRole)
            if profile:
                self.profile_widget.set_profile(profile)

    def _on_add(self):
        """Add new profile."""
        self.profile_widget._on_new_profile()
        self._load_profiles()

    def _on_delete(self):
        """Delete selected profile."""
        current = self.profile_list.currentItem()
        if current:
            name = current.text()
            reply = QMessageBox.question(
                self, "Delete Profile",
                f"Delete profile '{name}'?",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No
            )
            if reply == QMessageBox.StandardButton.Yes:
                self.manager.delete_profile(name)
                self._load_profiles()

    def _on_select(self):
        """Select current profile and close."""
        self.selected_profile = self.profile_widget.get_profile()
        self.accept()

    def get_selected_profile(self) -> Optional[WheelProfile]:
        """Get the selected profile."""
        return self.selected_profile
