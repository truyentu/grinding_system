"""
Logging Configuration
"""

import logging
import sys
from pathlib import Path
from datetime import datetime


def setup_logging(level: int = logging.INFO,
                  log_file: bool = True,
                  log_dir: Path = None):
    """
    Setup application logging.

    Args:
        level: Logging level (default: INFO)
        log_file: Whether to also log to file
        log_dir: Directory for log files (default: ./logs)
    """
    # Create formatter
    formatter = logging.Formatter(
        fmt='%(asctime)s [%(levelname)s] %(name)s: %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )

    # Setup root logger
    root_logger = logging.getLogger()
    root_logger.setLevel(level)

    # Clear existing handlers
    root_logger.handlers.clear()

    # Console handler
    console_handler = logging.StreamHandler(sys.stdout)
    console_handler.setLevel(level)
    console_handler.setFormatter(formatter)
    root_logger.addHandler(console_handler)

    # File handler
    if log_file:
        if log_dir is None:
            log_dir = Path("logs")

        log_dir.mkdir(parents=True, exist_ok=True)

        log_filename = datetime.now().strftime("grinding_%Y%m%d_%H%M%S.log")
        log_path = log_dir / log_filename

        file_handler = logging.FileHandler(log_path, encoding='utf-8')
        file_handler.setLevel(logging.DEBUG)  # Log everything to file
        file_handler.setFormatter(formatter)
        root_logger.addHandler(file_handler)

        logging.info(f"Logging to file: {log_path}")

    # Reduce noise from third-party libraries
    logging.getLogger("PyQt6").setLevel(logging.WARNING)
    logging.getLogger("OpenGL").setLevel(logging.WARNING)

    logging.info("Logging initialized")
