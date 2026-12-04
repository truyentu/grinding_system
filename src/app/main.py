"""
Grinding Control System - Main Entry Point
"""

import sys
import logging
from pathlib import Path

from PyQt6.QtWidgets import QApplication
from PyQt6.QtCore import Qt

from .gui.main_window import MainWindow
from .utils.config import Config
from .utils.logger import setup_logging


def main():
    """Main entry point for the application."""
    # Setup logging
    setup_logging()
    logger = logging.getLogger(__name__)
    logger.info("Starting Grinding Control System")

    # Load configuration
    config_path = Path("config.yaml")
    if config_path.exists():
        config = Config.load(config_path)
        logger.info(f"Loaded configuration from {config_path}")
    else:
        config = Config()
        logger.warning("No config.yaml found, using defaults")

    # Create Qt application
    app = QApplication(sys.argv)
    app.setApplicationName("Grinding Control System")
    app.setApplicationVersion("1.0.0")
    app.setOrganizationName("GrindingControl")

    # Set application style
    app.setStyle("Fusion")

    # Create and show main window
    window = MainWindow(config)
    window.show()

    logger.info("Application started successfully")

    # Run event loop
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
