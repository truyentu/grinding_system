"""
Main Window for Grinding Control System
"""

import logging
from pathlib import Path

from PyQt6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QSplitter, QMenuBar, QMenu, QToolBar, QStatusBar,
    QPushButton, QLabel, QMessageBox, QTabWidget,
    QFileDialog
)
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QAction, QKeySequence

from .tool_setup_widget import ToolSetupWidget
from .grind_control_widget import GrindControlWidget
from .viewport_3d import Viewport3DWidget
from .wheel_profile_widget import WheelProfileWidget
from .machine_config_widget import MachineConfigWidget, MachineConfigDialog
from ..utils.config import Config
from ..managers.machine_config import MachineConfig, create_default_2wheel_config
from ..managers.grind_planner import GrindPlanner, AlgorithmMode
from ..managers.tool_manager import ToolProfile
from ..gcode.generator import GCodeGenerator

logger = logging.getLogger(__name__)


class MainWindow(QMainWindow):
    """Main application window."""

    def __init__(self, config: Config):
        super().__init__()
        self.config = config

        # Initialize managers
        self.machine_config = create_default_2wheel_config()
        self.planner = GrindPlanner(
            mode=AlgorithmMode.RESEARCH,
            machine_config=self.machine_config
        )
        self.gcode_generator = GCodeGenerator()

        self.setWindowTitle("Grinding Control System")
        self.resize(
            config.ui.get("window_width", 1280),
            config.ui.get("window_height", 800)
        )

        self._setup_ui()
        self._setup_menubar()
        self._setup_toolbar()
        self._setup_statusbar()
        self._connect_signals()

        logger.info("Main window initialized")

    def _setup_ui(self):
        """Setup the main UI layout."""
        # Central widget with horizontal splitter
        central_widget = QWidget()
        self.setCentralWidget(central_widget)

        main_layout = QHBoxLayout(central_widget)
        main_layout.setContentsMargins(5, 5, 5, 5)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        # Left panel - Tabbed controls
        left_panel = QWidget()
        left_layout = QVBoxLayout(left_panel)
        left_layout.setContentsMargins(0, 0, 0, 0)

        # Tab widget for different settings
        self.settings_tabs = QTabWidget()

        # Tab 1: Tool Setup
        self.tool_setup = ToolSetupWidget(self.config)
        self.settings_tabs.addTab(self.tool_setup, "Tool")

        # Tab 2: Wheel Profile
        self.wheel_profile = WheelProfileWidget(self.config)
        self.settings_tabs.addTab(self.wheel_profile, "Wheel")

        # Tab 3: Grinding Control
        self.grind_control = GrindControlWidget(self.config)
        self.settings_tabs.addTab(self.grind_control, "Grinding")

        left_layout.addWidget(self.settings_tabs)

        # Right panel - 3D viewport
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)

        self.viewport = Viewport3DWidget()
        right_layout.addWidget(self.viewport)

        # Add panels to splitter
        splitter.addWidget(left_panel)
        splitter.addWidget(right_panel)
        splitter.setSizes([350, 930])

        main_layout.addWidget(splitter)

    def _setup_menubar(self):
        """Setup the menu bar."""
        menubar = self.menuBar()

        # File menu
        file_menu = menubar.addMenu("&File")

        new_action = QAction("&New", self)
        new_action.setShortcut(QKeySequence.StandardKey.New)
        new_action.triggered.connect(self._on_new)
        file_menu.addAction(new_action)

        open_action = QAction("&Open...", self)
        open_action.setShortcut(QKeySequence.StandardKey.Open)
        open_action.triggered.connect(self._on_open)
        file_menu.addAction(open_action)

        save_action = QAction("&Save", self)
        save_action.setShortcut(QKeySequence.StandardKey.Save)
        save_action.triggered.connect(self._on_save)
        file_menu.addAction(save_action)

        file_menu.addSeparator()

        export_action = QAction("&Export G-code...", self)
        export_action.setShortcut("Ctrl+E")
        export_action.triggered.connect(self._on_export_gcode)
        file_menu.addAction(export_action)

        file_menu.addSeparator()

        exit_action = QAction("E&xit", self)
        exit_action.setShortcut(QKeySequence.StandardKey.Quit)
        exit_action.triggered.connect(self.close)
        file_menu.addAction(exit_action)

        # Machine menu
        machine_menu = menubar.addMenu("&Machine")

        connect_action = QAction("&Connect", self)
        connect_action.triggered.connect(self._on_connect)
        machine_menu.addAction(connect_action)

        home_action = QAction("&Home All", self)
        home_action.triggered.connect(self._on_home)
        machine_menu.addAction(home_action)

        # Tools menu
        tools_menu = menubar.addMenu("&Tools")

        probe_action = QAction("&Probe Tool", self)
        probe_action.triggered.connect(self._on_probe)
        tools_menu.addAction(probe_action)

        # Settings menu
        settings_menu = menubar.addMenu("&Settings")

        machine_config_action = QAction("&Machine Configuration...", self)
        machine_config_action.triggered.connect(self._on_machine_config)
        settings_menu.addAction(machine_config_action)

        wheel_library_action = QAction("&Wheel Library...", self)
        wheel_library_action.triggered.connect(self._on_wheel_library)
        settings_menu.addAction(wheel_library_action)

        # Help menu
        help_menu = menubar.addMenu("&Help")

        about_action = QAction("&About", self)
        about_action.triggered.connect(self._on_about)
        help_menu.addAction(about_action)

    def _setup_toolbar(self):
        """Setup the main toolbar."""
        toolbar = QToolBar("Main Toolbar")
        toolbar.setMovable(False)
        self.addToolBar(toolbar)

        # File actions
        toolbar.addAction("New")
        toolbar.addAction("Open")
        toolbar.addAction("Save")
        toolbar.addSeparator()

        # Machine actions
        toolbar.addAction("Connect")
        toolbar.addAction("Home")
        toolbar.addAction("Stop")
        toolbar.addSeparator()

        # Operation actions
        toolbar.addAction("Probe")
        toolbar.addAction("Grind")
        toolbar.addAction("Verify")

    def _setup_statusbar(self):
        """Setup the status bar."""
        statusbar = self.statusBar()

        # Status label
        self.status_label = QLabel("Ready")
        statusbar.addWidget(self.status_label)

        # Position display
        self.position_label = QLabel("X: 0.000  Y: 0.000  Z: 0.000  A: 0.000")
        statusbar.addPermanentWidget(self.position_label)

    # Event handlers
    def _on_new(self):
        """Handle new file action."""
        logger.info("New file")
        self.tool_setup.reset()

    def _on_open(self):
        """Handle open file action."""
        logger.info("Open file")
        # TODO: Implement file open dialog

    def _on_save(self):
        """Handle save file action."""
        logger.info("Save file")
        # TODO: Implement file save

    def _on_export_gcode(self):
        """Handle G-code export."""
        logger.info("Export G-code")

        # Generate toolpath if not exists
        if not self.planner.toolpath:
            self._on_generate_path()

        if not self.planner.toolpath:
            QMessageBox.warning(self, "No Toolpath",
                               "Please generate a toolpath first.")
            return

        # Get save path
        filepath, _ = QFileDialog.getSaveFileName(
            self, "Export G-code",
            "output/grinding_program.nc",
            "G-code Files (*.nc *.ngc *.gcode);;All Files (*)"
        )

        if filepath:
            try:
                gcode = self.gcode_generator.generate(
                    path=self.planner.toolpath,
                    tool=self.planner.tool,
                    planner=self.planner
                )
                with open(filepath, 'w') as f:
                    f.write(gcode)

                self.grind_control.log(f"G-code exported to {filepath}")
                self.status_label.setText(f"Exported: {Path(filepath).name}")
                QMessageBox.information(self, "Export Complete",
                                        f"G-code saved to:\n{filepath}")
            except Exception as e:
                logger.error(f"Export failed: {e}")
                QMessageBox.critical(self, "Export Failed", str(e))

    def _on_connect(self):
        """Handle machine connect."""
        logger.info("Connect to machine")
        self.status_label.setText("Connecting...")
        # TODO: Implement connection

    def _on_home(self):
        """Handle home all axes."""
        logger.info("Home all axes")
        # TODO: Implement homing

    def _on_probe(self):
        """Handle probe tool."""
        logger.info("Probe tool")
        # TODO: Implement probing

    def _on_about(self):
        """Show about dialog."""
        QMessageBox.about(
            self,
            "About Grinding Control System",
            "Grinding Control System v1.0.0\n\n"
            "CNC Tool Grinding Control System\n"
            "for regrinding end mills.\n\n"
            "Features:\n"
            "- 2-wheel support (1A1 + 12V9)\n"
            "- G93 inverse time feed\n"
            "- PSO optimization\n"
            "- Y-axis compensation\n\n"
            "2026 Development Team"
        )

    def _on_machine_config(self):
        """Open machine configuration dialog."""
        dialog = MachineConfigDialog(self, self.machine_config)
        if dialog.exec():
            self.machine_config = dialog.get_config()
            self.planner.set_machine_config(self.machine_config)
            self.grind_control.log(f"Machine config updated: {self.machine_config.name}")
            self.status_label.setText("Machine configuration updated")
            logger.info(f"Machine config updated: {self.machine_config.name}")

    def _on_wheel_library(self):
        """Open wheel library dialog."""
        from .wheel_profile_widget import WheelProfileDialog
        dialog = WheelProfileDialog(self)
        if dialog.exec():
            profile = dialog.get_selected_profile()
            if profile:
                self.wheel_profile.set_profile(profile)
                self.grind_control.log(f"Wheel selected: {profile.name}")

    def _connect_signals(self):
        """Connect widget signals."""
        # Tool setup changes
        self.tool_setup.parameters_changed.connect(self._on_tool_params_changed)

        # Wheel profile changes
        self.wheel_profile.profile_changed.connect(self._on_wheel_profile_changed)

        # Grinding control
        self.grind_control.generate_path.connect(self._on_generate_path)
        self.grind_control.start_grinding.connect(self._on_start_grinding)
        self.grind_control.stop_grinding.connect(self._on_stop_grinding)

    def _on_tool_params_changed(self):
        """Handle tool parameter changes."""
        params = self.tool_setup.get_tool_params()
        tool = ToolProfile(
            diameter=params["diameter"],
            num_flutes=params["num_flutes"],
            helix_angle=params["helix_angle"],
            primary_clearance=params["primary_clearance"],
            secondary_clearance=params["secondary_clearance"],
            primary_land_width=params["primary_land_width"]
        )
        self.planner.set_tool(tool)
        self.viewport.set_tool_params(params)
        logger.debug(f"Tool params updated: D{params['diameter']}mm, {params['num_flutes']} flutes")

    def _on_wheel_profile_changed(self, profile):
        """Handle wheel profile changes."""
        self.planner.set_wheel_profile(profile)
        self.viewport.gl_widget.wheel_params = {
            "diameter": profile.diameter,
            "width": profile.width
        }
        self.viewport.gl_widget.update()
        logger.debug(f"Wheel profile updated: {profile.name}")

    def _on_generate_path(self):
        """Generate toolpath."""
        # Update planner with current params
        self._on_tool_params_changed()

        grind_params = self.grind_control.get_grinding_params()
        self.planner.params.depth_of_cut = grind_params["depth_of_cut"]
        self.planner.params.feed_rate = grind_params["feed_rate"]
        self.planner.params.plunge_rate = grind_params["plunge_rate"]
        self.planner.params.spark_out_passes = grind_params["spark_out_passes"]
        self.planner.params.coolant_on = grind_params["coolant_on"]

        # Generate path
        try:
            path = self.planner.generate_endface_path()
            self.viewport.set_toolpath(path)
            self.grind_control.log(f"Generated {len(path)} path points")
            self.status_label.setText(f"Path generated: {len(path)} points")
        except Exception as e:
            logger.error(f"Path generation failed: {e}")
            self.grind_control.log(f"ERROR: {e}")
            QMessageBox.critical(self, "Error", f"Path generation failed:\n{e}")

    def _on_start_grinding(self):
        """Start grinding operation."""
        self.grind_control.log("Starting grinding operation...")
        self.status_label.setText("Grinding in progress...")
        # TODO: Send G-code to machine

    def _on_stop_grinding(self):
        """Stop grinding operation."""
        self.grind_control.log("Grinding stopped")
        self.status_label.setText("Stopped")

    def closeEvent(self, event):
        """Handle window close."""
        reply = QMessageBox.question(
            self,
            "Confirm Exit",
            "Are you sure you want to exit?",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No
        )

        if reply == QMessageBox.StandardButton.Yes:
            logger.info("Application closing")
            event.accept()
        else:
            event.ignore()
