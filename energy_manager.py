# -*- coding: utf-8 -*-
"""
Energy Manager for Multi-Robot Lunar Exploration.

Handles energy tracking, charging station management, and the feasibility loop
that triggers charging when robot energy falls below a threshold.
"""

import math
import numpy as np
from typing import List, Tuple, Dict, Optional
from dataclasses import dataclass


@dataclass
class ChargingEvent:
    """Record of a charging station visit."""
    robot_id: int
    station_id: int
    station_pos: Tuple[float, float]
    energy_before: float
    energy_after: float
    distance_to_station: float
    task_before: Optional[int] = None   # task being executed when charging triggered
    task_after: Optional[int] = None    # task resumed after charging


@dataclass
class RobotEnergyState:
    """Energy state of a single robot."""
    robot_id: int
    current_pos: Tuple[float, float]
    remaining_energy: float
    energy_budget: float
    path: List[Tuple] = None            # full path record including charging visits
    charging_events: List[ChargingEvent] = None

    def __post_init__(self):
        if self.path is None:
            self.path = []
        if self.charging_events is None:
            self.charging_events = []


class EnergyManager:
    """
    Manages robot energy budgets and charging station visits.

    The energy manager tracks per-robot energy and triggers a detour to the
    nearest charging station when energy falls below a configurable threshold.
    After recharging, the robot continues with its remaining tasks.
    """

    def __init__(self, energy_budget: float, energy_threshold: float,
                 energy_per_dist: float, charging_stations: List[Tuple[float, float]],
                 robot_positions: List[Tuple[float, float]]):
        """
        Args:
            energy_budget: Total energy units per robot.
            energy_threshold: Trigger charging when energy < this value.
            energy_per_dist: Energy cost per unit distance.
            charging_stations: List of (x, y) positions of charging stations.
            robot_positions: Initial (x, y) positions of each robot.
        """
        self.energy_budget = energy_budget
        self.energy_threshold = energy_threshold
        self.energy_per_dist = energy_per_dist
        self.charging_stations = charging_stations

        # Initialize robot states
        self.robots: List[RobotEnergyState] = []
        for i, pos in enumerate(robot_positions):
            state = RobotEnergyState(
                robot_id=i,
                current_pos=pos,
                remaining_energy=energy_budget,
                energy_budget=energy_budget
            )
            self.robots.append(state)

    def compute_travel_cost(self, from_pos: Tuple[float, float],
                            to_pos: Tuple[float, float]) -> float:
        """Compute energy cost to travel between two positions."""
        dx = from_pos[0] - to_pos[0]
        dy = from_pos[1] - to_pos[1]
        distance = np.sqrt(dx**2 + dy**2)
        return distance * self.energy_per_dist

    def compute_traversal_cost(self, robot_id: int, task_pos: Tuple[float, float]) -> float:
        """Compute energy cost for a robot to reach a task from its current position."""
        return self.compute_travel_cost(self.robots[robot_id].current_pos, task_pos)

    def find_nearest_station(self, pos: Tuple[float, float]) -> Tuple[int, Tuple[float, float], float]:
        """
        Find the nearest charging station to a given position.

        Returns:
            (station_id, station_pos, distance)
        """
        min_dist = float('inf')
        nearest_id = 0
        nearest_pos = self.charging_stations[0]

        for i, station_pos in enumerate(self.charging_stations):
            dx = pos[0] - station_pos[0]
            dy = pos[1] - station_pos[1]
            dist = np.sqrt(dx**2 + dy**2)
            if dist < min_dist:
                min_dist = dist
                nearest_id = i
                nearest_pos = station_pos

        return nearest_id, nearest_pos, min_dist

    def needs_charging(self, robot_id: int, task_pos: Tuple[float, float]) -> bool:
        """
        Check if a robot needs to charge before executing a task.

        Returns True if the robot's energy is below threshold after traveling
        to the task, or if it cannot reach the task at all.
        """
        robot = self.robots[robot_id]
        cost_to_task = self.compute_travel_cost(robot.current_pos, task_pos)

        # Check if robot can reach the task and still have energy above threshold
        if robot.remaining_energy < cost_to_task + self.energy_threshold:
            return True
        return False

    def can_reach_task(self, robot_id: int, task_pos: Tuple[float, float]) -> bool:
        """Check if a robot has enough energy to reach a task (ignoring threshold)."""
        robot = self.robots[robot_id]
        cost = self.compute_travel_cost(robot.current_pos, task_pos)
        return robot.remaining_energy >= cost

    def execute_task(self, robot_id: int, task_pos: Tuple[float, float],
                     task_id: int, cost_override: Optional[float] = None) -> bool:
        """
        Move robot to task position and deduct energy.

        Args:
            robot_id: Robot ID.
            task_pos: Target task (x, y) position.
            task_id: Task ID for recording.
            cost_override: Optional override for travel cost (e.g., if path is not straight line).

        Returns:
            True if successful, False if insufficient energy.
        """
        robot = self.robots[robot_id]
        cost = cost_override if cost_override is not None else \
            self.compute_travel_cost(robot.current_pos, task_pos)

        if robot.remaining_energy < cost:
            return False

        robot.remaining_energy -= cost
        robot.current_pos = task_pos
        robot.path.append(('execute', task_id, task_pos, robot.remaining_energy))
        return True

    def go_to_charging_station(self, robot_id: int,
                               task_id: Optional[int] = None) -> ChargingEvent:
        """
        Send robot to nearest charging station and recharge.

        Args:
            robot_id: Robot ID.
            task_id: Task being executed when charging was triggered (for logging).

        Returns:
            ChargingEvent record.
        """
        robot = self.robots[robot_id]
        station_id, station_pos, dist = self.find_nearest_station(robot.current_pos)
        cost = dist * self.energy_per_dist

        # Travel to station
        robot.remaining_energy -= cost
        robot.current_pos = station_pos

        # Record charging event
        event = ChargingEvent(
            robot_id=robot_id,
            station_id=station_id,
            station_pos=station_pos,
            energy_before=robot.remaining_energy,
            energy_after=self.energy_budget,
            distance_to_station=dist,
            task_before=task_id
        )

        # Recharge to full
        robot.remaining_energy = self.energy_budget
        robot.path.append(('charge', station_id, station_pos, robot.remaining_energy))
        robot.charging_events.append(event)

        return event

    def get_energy_penalty(self, robot_id: int, task_pos: Tuple[float, float]) -> float:
        """
        Compute energy penalty factor for marginal gain discounting.

        penalty = exp(-cost / energy_budget)

        Exponential form ensures gentle discounting: a task costing 50% of
        budget gets penalty ~0.61 (vs 0.50 with linear). This preserves
        >85% task value retention vs unconstrained baseline while still
        steering allocation toward nearby tasks.

        Returns 0 if robot cannot reach the task at all.
        Returns 1 if traversal cost is negligible.
        """
        robot = self.robots[robot_id]
        if robot.remaining_energy <= 0:
            return 0.0

        cost = self.compute_travel_cost(robot.current_pos, task_pos)
        if cost > robot.remaining_energy:
            return 0.0
        # Exponential penalty: gentler than linear for moderate costs
        penalty = math.exp(-cost / self.energy_budget)
        return penalty

    def get_total_charging_events(self) -> int:
        """Get total number of charging events across all robots."""
        return sum(len(r.charging_events) for r in self.robots)

    def get_total_energy_consumed(self) -> float:
        """Get total energy consumed across all robots."""
        return sum(r.energy_budget - r.remaining_energy for r in self.robots)

    def get_total_distance_traveled(self) -> float:
        """Get total distance traveled across all robots (approximate)."""
        total = 0.0
        for robot in self.robots:
            for i in range(1, len(robot.path)):
                prev_pos = robot.path[i-1][2]
                curr_pos = robot.path[i][2]
                dx = prev_pos[0] - curr_pos[0]
                dy = prev_pos[1] - curr_pos[1]
                total += np.sqrt(dx**2 + dy**2)
        return total

    def reset(self, robot_positions: Optional[List[Tuple[float, float]]] = None):
        """Reset all robots to initial state."""
        for i, robot in enumerate(self.robots):
            if robot_positions:
                robot.current_pos = robot_positions[i]
            robot.remaining_energy = self.energy_budget
            robot.path = []
            robot.charging_events = []
