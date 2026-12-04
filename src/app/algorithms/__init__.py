"""
Grinding Algorithms - Based on Research Papers

Key algorithms:
1. Slicing Method - Discretize 3D problem to 2D optimization at each Z-slice
2. PSO Optimization - Find optimal wheel position (X, Y offset, A phase)
3. Y-Axis Compensation - Y as pseudo-orientation for fixed B-axis
4. G93 Inverse Time Feed - Essential for 4-axis simultaneous motion

Research sources:
- "4-Axis CNC Grinder Kinematics Research"
- "4-Axis CNC Post-Processor Development"
- "An Accurate and Efficient Approach to Calculating Wheel Location"
"""

from .endface_algorithm import EndfaceGrindingAlgorithm
from .pso_optimizer import PSOOptimizer
from .inverse_time_feed import InverseTimeFeedCalculator

__all__ = [
    'EndfaceGrindingAlgorithm',
    'PSOOptimizer',
    'InverseTimeFeedCalculator'
]
