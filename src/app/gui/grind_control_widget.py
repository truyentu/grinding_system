"""
Grind Control Widget - Controls for grinding operation
"""

from PyQt6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QFormLayout,
    QGroupBox, QLabel, QDoubleSpinBox, QSpinBox,
    QPushButton, QProgressBar, QTextEdit, QCheckBox
)
from PyQt6.QtCore import pyqtSignal

from ..utils.config import Config


class GrindControlWidget(QWidget):
    """Widget for controlling the grinding operation."""

    # Signals
    generate_path = pyqtSignal()
    start_grinding = pyqtSignal()
    stop_grinding = pyqtSignal()

    def __init__(self, config: Config):
        super().__init__()
        self.config = config
        self._setup_ui()

    def _setup_ui(self):
        """Setup the UI."""
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        # Grinding Parameters Group
        params_group = QGroupBox("Grinding Parameters")
        params_layout = QFormLayout(params_group)

        # Depth of cut
        self.doc_spin = QDoubleSpinBox()
        self.doc_spin.setRange(0.01, 0.5)
        self.doc_spin.setValue(0.05)
        self.doc_spin.setSuffix(" mm")
        self.doc_spin.setDecimals(3)
        params_layout.addRow("Depth of Cut:", self.doc_spin)

        # Feed rate
        self.feed_spin = QDoubleSpinBox()
        self.feed_spin.setRange(10.0, 1000.0)
        self.feed_spin.setValue(200.0)
        self.feed_spin.setSuffix(" mm/min")
        params_layout.addRow("Feed Rate:", self.feed_spin)

        # Plunge rate
        self.plunge_spin = QDoubleSpinBox()
        self.plunge_spin.setRange(5.0, 200.0)
        self.plunge_spin.setValue(50.0)
        self.plunge_spin.setSuffix(" mm/min")
        params_layout.addRow("Plunge Rate:", self.plunge_spin)

        # Spark-out passes
        self.sparkout_spin = QSpinBox()
        self.sparkout_spin.setRange(0, 5)
        self.sparkout_spin.setValue(2)
        params_layout.addRow("Spark-out:", self.sparkout_spin)

        # Coolant
        self.coolant_check = QCheckBox("Enable Coolant")
        self.coolant_check.setChecked(True)
        params_layout.addRow("", self.coolant_check)

        layout.addWidget(params_group)

        # Control Buttons
        buttons_layout = QHBoxLayout()

        self.generate_btn = QPushButton("Generate Path")
        self.generate_btn.clicked.connect(self._on_generate)
        buttons_layout.addWidget(self.generate_btn)

        self.simulate_btn = QPushButton("Simulate")
        self.simulate_btn.clicked.connect(self._on_simulate)
        buttons_layout.addWidget(self.simulate_btn)

        layout.addLayout(buttons_layout)

        # Start/Stop buttons
        start_stop_layout = QHBoxLayout()

        self.start_btn = QPushButton("Start Grinding")
        self.start_btn.setStyleSheet("background-color: #4CAF50; color: white;")
        self.start_btn.clicked.connect(self._on_start)
        start_stop_layout.addWidget(self.start_btn)

        self.stop_btn = QPushButton("STOP")
        self.stop_btn.setStyleSheet("background-color: #f44336; color: white;")
        self.stop_btn.clicked.connect(self._on_stop)
        self.stop_btn.setEnabled(False)
        start_stop_layout.addWidget(self.stop_btn)

        layout.addLayout(start_stop_layout)

        # Progress
        self.progress_bar = QProgressBar()
        self.progress_bar.setValue(0)
        layout.addWidget(self.progress_bar)

        # Status/Log
        log_group = QGroupBox("Operation Log")
        log_layout = QVBoxLayout(log_group)

        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(150)
        log_layout.addWidget(self.log_text)

        layout.addWidget(log_group)

    def _on_generate(self):
        """Handle generate path button."""
        self.log("Generating toolpath...")
        self.generate_path.emit()

    def _on_simulate(self):
        """Handle simulate button."""
        self.log("Starting simulation...")
        # TODO: Implement simulation

    def _on_start(self):
        """Handle start grinding button."""
        self.log("Starting grinding operation...")
        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.start_grinding.emit()

    def _on_stop(self):
        """Handle stop button."""
        self.log("STOPPING...")
        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.stop_grinding.emit()

    def log(self, message: str):
        """Add message to log."""
        from datetime import datetime
        timestamp = datetime.now().strftime("%H:%M:%S")
        self.log_text.append(f"[{timestamp}] {message}")

    def set_progress(self, value: int):
        """Set progress bar value (0-100)."""
        self.progress_bar.setValue(value)

    def get_grinding_params(self) -> dict:
        """Get current grinding parameters."""
        return {
            "depth_of_cut": self.doc_spin.value(),
            "feed_rate": self.feed_spin.value(),
            "plunge_rate": self.plunge_spin.value(),
            "spark_out_passes": self.sparkout_spin.value(),
            "coolant_on": self.coolant_check.isChecked(),
        }
