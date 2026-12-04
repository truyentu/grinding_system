"""
Tool Setup Widget - Input parameters for end mill
"""

from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
    QGroupBox, QLabel, QDoubleSpinBox, QSpinBox,
    QComboBox, QPushButton
)
from PyQt6.QtCore import pyqtSignal

from ..utils.config import Config


class ToolSetupWidget(QWidget):
    """Widget for setting up tool parameters."""

    # Signals
    parameters_changed = pyqtSignal()

    def __init__(self, config: Config):
        super().__init__()
        self.config = config
        self._setup_ui()

    def _setup_ui(self):
        """Setup the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # Tool Parameters Group
        tool_group = QGroupBox("Tool Parameters")
        tool_layout = QFormLayout(tool_group)

        # Diameter
        self.diameter_spin = QDoubleSpinBox()
        self.diameter_spin.setRange(1.0, 50.0)
        self.diameter_spin.setValue(10.0)
        self.diameter_spin.setSuffix(" mm")
        self.diameter_spin.setDecimals(2)
        self.diameter_spin.valueChanged.connect(self._on_param_changed)
        tool_layout.addRow("Diameter:", self.diameter_spin)

        # Number of flutes
        self.flutes_spin = QSpinBox()
        self.flutes_spin.setRange(2, 6)
        self.flutes_spin.setValue(4)
        self.flutes_spin.valueChanged.connect(self._on_param_changed)
        tool_layout.addRow("Flutes:", self.flutes_spin)

        # Helix angle
        self.helix_spin = QDoubleSpinBox()
        self.helix_spin.setRange(0.0, 60.0)
        self.helix_spin.setValue(30.0)
        self.helix_spin.setSuffix("°")
        self.helix_spin.valueChanged.connect(self._on_param_changed)
        tool_layout.addRow("Helix Angle:", self.helix_spin)

        layout.addWidget(tool_group)

        # Clearance Angles Group
        angle_group = QGroupBox("Clearance Angles")
        angle_layout = QFormLayout(angle_group)

        # Primary clearance
        self.primary_spin = QDoubleSpinBox()
        self.primary_spin.setRange(2.0, 20.0)
        self.primary_spin.setValue(8.0)
        self.primary_spin.setSuffix("°")
        self.primary_spin.valueChanged.connect(self._on_param_changed)
        angle_layout.addRow("Primary:", self.primary_spin)

        # Secondary clearance
        self.secondary_spin = QDoubleSpinBox()
        self.secondary_spin.setRange(10.0, 35.0)
        self.secondary_spin.setValue(20.0)
        self.secondary_spin.setSuffix("°")
        self.secondary_spin.valueChanged.connect(self._on_param_changed)
        angle_layout.addRow("Secondary:", self.secondary_spin)

        # Primary land width
        self.land_spin = QDoubleSpinBox()
        self.land_spin.setRange(0.2, 5.0)
        self.land_spin.setValue(1.0)
        self.land_spin.setSuffix(" mm")
        self.land_spin.setDecimals(2)
        self.land_spin.valueChanged.connect(self._on_param_changed)
        angle_layout.addRow("Land Width:", self.land_spin)

        layout.addWidget(angle_group)

        # Wheel Parameters Group
        wheel_group = QGroupBox("Wheel Parameters")
        wheel_layout = QFormLayout(wheel_group)

        # Wheel diameter
        self.wheel_dia_spin = QDoubleSpinBox()
        self.wheel_dia_spin.setRange(50.0, 300.0)
        self.wheel_dia_spin.setValue(125.0)
        self.wheel_dia_spin.setSuffix(" mm")
        self.wheel_dia_spin.valueChanged.connect(self._on_param_changed)
        wheel_layout.addRow("Diameter:", self.wheel_dia_spin)

        # Wheel width
        self.wheel_width_spin = QDoubleSpinBox()
        self.wheel_width_spin.setRange(5.0, 50.0)
        self.wheel_width_spin.setValue(15.0)
        self.wheel_width_spin.setSuffix(" mm")
        self.wheel_width_spin.valueChanged.connect(self._on_param_changed)
        wheel_layout.addRow("Width:", self.wheel_width_spin)

        # Spindle speed
        self.speed_spin = QSpinBox()
        self.speed_spin.setRange(1000, 10000)
        self.speed_spin.setValue(3500)
        self.speed_spin.setSuffix(" RPM")
        self.speed_spin.valueChanged.connect(self._on_param_changed)
        wheel_layout.addRow("Speed:", self.speed_spin)

        layout.addWidget(wheel_group)

        # Measured Values Group
        measured_group = QGroupBox("Measured Values")
        measured_layout = QFormLayout(measured_group)

        self.measured_dia_label = QLabel("--.-")
        measured_layout.addRow("Diameter:", self.measured_dia_label)

        self.measured_len_label = QLabel("--.-")
        measured_layout.addRow("Length:", self.measured_len_label)

        for i in range(4):
            label = QLabel("--°")
            setattr(self, f"flute_{i}_label", label)
            measured_layout.addRow(f"Flute {i+1}:", label)

        layout.addWidget(measured_group)

        # Measure button
        self.measure_btn = QPushButton("Measure Tool")
        self.measure_btn.clicked.connect(self._on_measure)
        layout.addWidget(self.measure_btn)

    def _on_param_changed(self):
        """Handle parameter change."""
        self.parameters_changed.emit()

    def _on_measure(self):
        """Handle measure button click."""
        # TODO: Implement measurement
        pass

    def reset(self):
        """Reset all parameters to defaults."""
        self.diameter_spin.setValue(10.0)
        self.flutes_spin.setValue(4)
        self.helix_spin.setValue(30.0)
        self.primary_spin.setValue(8.0)
        self.secondary_spin.setValue(20.0)
        self.land_spin.setValue(1.0)
        self.wheel_dia_spin.setValue(125.0)
        self.wheel_width_spin.setValue(15.0)
        self.speed_spin.setValue(3500)

    def get_tool_params(self) -> dict:
        """Get current tool parameters as dictionary."""
        return {
            "diameter": self.diameter_spin.value(),
            "num_flutes": self.flutes_spin.value(),
            "helix_angle": self.helix_spin.value(),
            "primary_clearance": self.primary_spin.value(),
            "secondary_clearance": self.secondary_spin.value(),
            "primary_land_width": self.land_spin.value(),
        }

    def get_wheel_params(self) -> dict:
        """Get current wheel parameters as dictionary."""
        return {
            "diameter": self.wheel_dia_spin.value(),
            "width": self.wheel_width_spin.value(),
            "spindle_speed": self.speed_spin.value(),
        }

    def set_measured_values(self, diameter: float, length: float,
                           flute_positions: list[float]):
        """Set measured values from probe."""
        self.measured_dia_label.setText(f"{diameter:.3f} mm")
        self.measured_len_label.setText(f"{length:.3f} mm")

        for i, pos in enumerate(flute_positions):
            if hasattr(self, f"flute_{i}_label"):
                getattr(self, f"flute_{i}_label").setText(f"{pos:.2f}°")
