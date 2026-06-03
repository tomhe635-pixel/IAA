# -*- coding: utf-8 -*-
"""
Configuration for H-LTLf + Energy-Aware DTTA Framework.
"""

from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Optional


@dataclass
class ScenarioConfig:
    """Lunar exploration scenario configuration."""
    num_robots: int = 4
    num_tasks: int = 10
    workspace_size: float = 100.0      # km, side length of square workspace
    d_0: float = 10.0                  # km, characteristic distance for proximity bonus


@dataclass
class EnergyConfig:
    """Energy management configuration."""
    energy_budget: float = 200.0       # total energy units per robot
    energy_threshold: float = 40.0     # trigger charging when energy falls below this
    energy_per_dist: float = 1.0       # energy cost per km of travel
    charging_time: float = 0.0         # time cost of charging (0 = instant)
    num_charging_stations: int = 2     # number of charging stations


@dataclass
class DTTAConfig:
    """DTTA algorithm configuration."""
    eps: float = 0.1                   # epsilon, threshold decay parameter
    monotonicity: int = 1              # 1: monotone, 0: non-monotone
    lambda_x: float = 0.01            # penalty scaling (non-monotone only)


@dataclass
class HLTLConfig:
    """H-LTL specification configuration."""
    task_type: str = "nav"             # "nav" or "man"
    case_num: int = 14                 # specification case number (12-31)
    domain: str = "bosch"              # workspace domain
    domain_file: str = ""              # path to domain JSON file


@dataclass
class ExperimentConfig:
    """Full experiment configuration."""
    scenario: ScenarioConfig = field(default_factory=ScenarioConfig)
    energy: EnergyConfig = field(default_factory=EnergyConfig)
    dtta: DTTAConfig = field(default_factory=DTTAConfig)
    hltl: HLTLConfig = field(default_factory=HLTLConfig)
    seed: int = 42
    num_mc_runs: int = 100             # Monte Carlo runs for statistical validation
