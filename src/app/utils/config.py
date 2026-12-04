"""
Configuration Management
"""

import logging
from pathlib import Path
from typing import Any, Optional
from dataclasses import dataclass, field

import yaml

logger = logging.getLogger(__name__)


@dataclass
class AxisConfig:
    """Single axis configuration."""
    min: float = -100.0
    max: float = 100.0
    home: float = 0.0


@dataclass
class Config:
    """Application configuration."""

    # Machine settings
    machine_name: str = "4-Axis Tool Grinder"
    controller: str = "mach3"

    # Axis limits
    axes: dict = field(default_factory=lambda: {
        'x': {'min': -150, 'max': 150, 'home': 0},
        'y': {'min': -100, 'max': 100, 'home': 0},
        'z': {'min': -100, 'max': 100, 'home': 50},
        'a': {'min': 0, 'max': 360, 'home': 0},
    })

    safe_z: float = 50.0
    rapid_rate: float = 5000.0

    # Probe settings
    probe: dict = field(default_factory=lambda: {
        'type': 'touch',
        'position': {'x': 100, 'y': 0, 'z': 50},
        'diameter': 4.0,
        'feed_rate': 100.0,
    })

    # Wheel defaults
    wheel: dict = field(default_factory=lambda: {
        'default_diameter': 125.0,
        'default_width': 15.0,
        'default_speed': 3500,
    })

    # Grinding defaults
    grinding: dict = field(default_factory=lambda: {
        'default_depth_of_cut': 0.05,
        'default_feed_rate': 200.0,
        'default_plunge_rate': 50.0,
        'spark_out_passes': 2,
        'coolant_enabled': True,
    })

    # Paths
    paths: dict = field(default_factory=lambda: {
        'gcode_output': './output',
        'tool_library': './resources/tool_library',
    })

    # UI settings
    ui: dict = field(default_factory=lambda: {
        'window_width': 1280,
        'window_height': 800,
        'theme': 'dark',
    })

    @classmethod
    def load(cls, filepath: Path) -> 'Config':
        """Load configuration from YAML file."""
        config = cls()

        try:
            with open(filepath, 'r') as f:
                data = yaml.safe_load(f)

            if data:
                # Machine settings
                if 'machine' in data:
                    machine = data['machine']
                    config.machine_name = machine.get('name', config.machine_name)
                    config.controller = machine.get('controller', config.controller)
                    if 'axes' in machine:
                        config.axes = machine['axes']
                    config.safe_z = machine.get('safe_z', config.safe_z)
                    config.rapid_rate = machine.get('rapid_rate', config.rapid_rate)

                # Probe settings
                if 'probe' in data:
                    config.probe.update(data['probe'])

                # Wheel settings
                if 'wheel' in data:
                    config.wheel.update(data['wheel'])

                # Grinding settings
                if 'grinding' in data:
                    config.grinding.update(data['grinding'])

                # Paths
                if 'paths' in data:
                    config.paths.update(data['paths'])

                # UI settings
                if 'ui' in data:
                    config.ui.update(data['ui'])

            logger.info(f"Configuration loaded from {filepath}")

        except FileNotFoundError:
            logger.warning(f"Config file not found: {filepath}, using defaults")
        except yaml.YAMLError as e:
            logger.error(f"Failed to parse config file: {e}")
        except Exception as e:
            logger.error(f"Failed to load config: {e}")

        return config

    def save(self, filepath: Path):
        """Save configuration to YAML file."""
        data = {
            'machine': {
                'name': self.machine_name,
                'controller': self.controller,
                'axes': self.axes,
                'safe_z': self.safe_z,
                'rapid_rate': self.rapid_rate,
            },
            'probe': self.probe,
            'wheel': self.wheel,
            'grinding': self.grinding,
            'paths': self.paths,
            'ui': self.ui,
        }

        try:
            with open(filepath, 'w') as f:
                yaml.dump(data, f, default_flow_style=False, sort_keys=False)
            logger.info(f"Configuration saved to {filepath}")
        except Exception as e:
            logger.error(f"Failed to save config: {e}")

    def get(self, key: str, default: Any = None) -> Any:
        """Get a configuration value by key."""
        return getattr(self, key, default)
