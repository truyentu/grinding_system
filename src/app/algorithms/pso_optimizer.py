"""
PSO Optimizer - Particle Swarm Optimization for wheel position

Based on: "4-Axis CNC Grinder Kinematics Research"

The PSO finds optimal (X_offset, Y_offset, A_phase) for each Z-slice
to minimize profile error between wheel projection and target profile.
"""

import numpy as np
from dataclasses import dataclass
from typing import Callable, Tuple, List
import logging

logger = logging.getLogger(__name__)


@dataclass
class PSOConfig:
    """PSO configuration parameters."""
    num_particles: int = 30
    max_iterations: int = 100
    w: float = 0.7       # Inertia weight
    c1: float = 1.5      # Cognitive coefficient
    c2: float = 1.5      # Social coefficient
    tolerance: float = 1e-6


@dataclass
class PSOBounds:
    """Search bounds for optimization variables."""
    x_min: float = -50.0
    x_max: float = 50.0
    y_min: float = -30.0
    y_max: float = 30.0
    a_min: float = -10.0  # A phase offset (degrees)
    a_max: float = 10.0


class PSOOptimizer:
    """
    Particle Swarm Optimization for finding optimal wheel position.

    Variables to optimize:
    - x_offset: X-axis offset from nominal position
    - y_offset: Y-axis offset (critical for 4-axis compensation)
    - a_phase: A-axis phase adjustment

    The Y-axis acts as a "pseudo-orientation" variable to compensate
    for the fixed B-axis (missing 5th axis in 4-axis configuration).
    """

    def __init__(self, config: PSOConfig = None, bounds: PSOBounds = None):
        self.config = config or PSOConfig()
        self.bounds = bounds or PSOBounds()

    def optimize(self,
                 objective_func: Callable[[np.ndarray], float],
                 constraint_func: Callable[[np.ndarray], bool] = None
                 ) -> Tuple[np.ndarray, float]:
        """
        Run PSO optimization.

        Args:
            objective_func: Function to minimize, takes [x, y, a] returns error
            constraint_func: Optional constraint function, returns True if valid

        Returns:
            Tuple of (best_position, best_fitness)
        """
        n_particles = self.config.num_particles
        n_dims = 3  # x_offset, y_offset, a_phase

        # Initialize bounds arrays
        lower = np.array([self.bounds.x_min, self.bounds.y_min, self.bounds.a_min])
        upper = np.array([self.bounds.x_max, self.bounds.y_max, self.bounds.a_max])

        # Initialize particles
        positions = np.random.uniform(lower, upper, (n_particles, n_dims))
        velocities = np.zeros((n_particles, n_dims))

        # Initialize personal best
        personal_best_pos = positions.copy()
        personal_best_val = np.full(n_particles, np.inf)

        # Evaluate initial positions
        for i in range(n_particles):
            if constraint_func is None or constraint_func(positions[i]):
                personal_best_val[i] = objective_func(positions[i])

        # Initialize global best
        global_best_idx = np.argmin(personal_best_val)
        global_best_pos = personal_best_pos[global_best_idx].copy()
        global_best_val = personal_best_val[global_best_idx]

        # Main PSO loop
        for iteration in range(self.config.max_iterations):
            for i in range(n_particles):
                # Update velocity
                r1 = np.random.random(n_dims)
                r2 = np.random.random(n_dims)

                cognitive = self.config.c1 * r1 * (personal_best_pos[i] - positions[i])
                social = self.config.c2 * r2 * (global_best_pos - positions[i])

                velocities[i] = (self.config.w * velocities[i] +
                                cognitive + social)

                # Update position
                positions[i] = positions[i] + velocities[i]

                # Clamp to bounds
                positions[i] = np.clip(positions[i], lower, upper)

                # Evaluate if constraints satisfied
                if constraint_func is None or constraint_func(positions[i]):
                    fitness = objective_func(positions[i])

                    # Update personal best
                    if fitness < personal_best_val[i]:
                        personal_best_pos[i] = positions[i].copy()
                        personal_best_val[i] = fitness

                        # Update global best
                        if fitness < global_best_val:
                            global_best_pos = positions[i].copy()
                            global_best_val = fitness

            # Check convergence
            if global_best_val < self.config.tolerance:
                logger.debug(f"PSO converged at iteration {iteration}")
                break

        return global_best_pos, global_best_val

    def optimize_slice(self,
                       target_profile: np.ndarray,
                       wheel_profile_func: Callable[[float, float], np.ndarray],
                       clearance_angle: float,
                       collision_check: Callable[[np.ndarray], bool] = None
                       ) -> Tuple[float, float, float, float]:
        """
        Optimize wheel position for a single Z-slice.

        Args:
            target_profile: Target 2D profile points at this Z
            wheel_profile_func: Function(y_offset, B_angle) -> wheel 2D profile
            clearance_angle: Required clearance angle
            collision_check: Optional collision detection function

        Returns:
            Tuple of (x_offset, y_offset, a_phase, error)
        """
        def objective(params):
            x_off, y_off, a_phase = params

            # Get wheel profile with Y offset
            wheel_profile = wheel_profile_func(y_off, clearance_angle)

            # Rotate target by A phase
            theta = np.radians(a_phase)
            cos_t, sin_t = np.cos(theta), np.sin(theta)
            rotated_target = target_profile.copy()
            rotated_target[:, 0] = (target_profile[:, 0] * cos_t -
                                   target_profile[:, 1] * sin_t)
            rotated_target[:, 1] = (target_profile[:, 0] * sin_t +
                                   target_profile[:, 1] * cos_t)

            # Calculate RMSE between profiles with X offset
            shifted_wheel = wheel_profile.copy()
            shifted_wheel[:, 0] += x_off

            # Find minimum distance for each target point
            errors = []
            for pt in rotated_target:
                dists = np.linalg.norm(shifted_wheel - pt, axis=1)
                errors.append(np.min(dists))

            return np.sqrt(np.mean(np.array(errors)**2))

        # Collision constraint
        def constraint(params):
            if collision_check is None:
                return True
            return collision_check(params)

        best_pos, best_val = self.optimize(objective, constraint)

        return best_pos[0], best_pos[1], best_pos[2], best_val
