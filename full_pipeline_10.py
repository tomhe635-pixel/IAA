# -*- coding: utf-8 -*-
"""
Full Pipeline: 3-Level H-LTLf + DTTA + A* + Energy Charging.
6 heterogeneous robots, 19 tasks, parallel phase execution.
Lunar base construction scenario.

Uses project modules:
  - config.py          : ExperimentConfig for all parameters
  - hltl_specification.py : HFormula, HierarchyGraph for 3-level H-LTLf
  - adapter.py         : HLTLtoDTTAAdapter for DTTA input conversion
  - energy_aware_dtta.py : EnergyAwareDTTA for allocation
  - energy_manager.py  : EnergyManager for charging logic
  - automaton_filter.py: AutomatonFilter for temporal filtering

H-LTLf Specification [Luo & Liu, IEEE T-RO 2025]:

L1: φ^1_1 = ♦(φ^1_2 ∧ φ^2_2) ∧ ♦φ^3_2 ∧ □◇φ^4_2

L2: φ^1_2 = ♦(φ^1_3 ∧ ♦φ^2_3)                    — Site survey phase
    φ^2_2 = ♦(φ^3_3 ∧ ♦φ^4_3)                    — Installation phase
    φ^3_2 = ♦(φ^5_3 ∧ ♦φ^6_3)                    — Acceptance testing
    φ^4_2 = □◇(patrol_north) ∧ □◇(patrol_south)   — Cyclic patrol

L3: φ^1_3 = ♦(site_sci ∧ ♦(site_sto ∧ ♦site_lss))
    φ^2_3 = ♦(site_mrs ∧ ♦(site_reg ∧ ♦site_obs))
    φ^3_3 = ♦(install_air ∧ ♦(install_hab ∧ ♦install_lab))
    φ^4_3 = ♦(setup_comm ∧ ♦(install_sol ∧ ♦build_wtp))
    φ^5_3 = ♦(test_pressure ∧ ♦calibrate_sensors)
    φ^6_3 = ♦(seal_module ∧ ♦(verify_integrity ∧ ♦commission_system))

patrol_north := SCI <-> STO   (north zone monitoring)
patrol_south := LSS <-> MRS   (south zone monitoring)
"""

import os
import io
import math
import time
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyBboxPatch, Circle
from matplotlib.lines import Line2D
import imageio
from PIL import Image
from typing import List, Tuple, Dict
import heapq

# ── Project modules ───────────────────────────────────────────────
from grid_environment import ZONES, BUILDINGS, CHARGING_STATIONS, _generate_dense_craters
from config import ExperimentConfig, ScenarioConfig, EnergyConfig, DTTAConfig
from hltl_specification import HFormula, HierarchyGraph, TaskNode
from adapter import HLTLtoDTTAAdapter
from energy_aware_dtta import EnergyAwareDTTA
from energy_manager import EnergyManager
from automaton_filter import AutomatonFilter

# ── Style ─────────────────────────────────────────────────────────
mpl.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'],
    'font.size': 7,
    'axes.linewidth': 0.5,
    'axes.spines.top': False,
    'axes.spines.right': False,
    'xtick.major.width': 0.4,
    'ytick.major.width': 0.4,
    'xtick.major.size': 2.5,
    'ytick.major.size': 2.5,
    'xtick.labelsize': 6,
    'ytick.labelsize': 6,
    'figure.dpi': 150,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
    'savefig.pad_inches': 0.05,
})

ROBOT_COLORS = ['#2166AC', '#B2182B', '#1B7837', '#E08214', '#762A83', '#0097A7']
ROBOT_NAMES  = ['R1', 'R2', 'R3', 'R4', 'R5', 'R6']
ROBOT_MARKERS = ['o', 's', '^', 'D', 'P', 'X']
ROBOT_TYPES   = ['Builder', 'Builder', 'Installer', 'Installer', 'Patrol', 'Multi-purpose']

CRATER_FC = '#9E9E9E'
CRATER_EC = '#424242'

# Grid resolution for A* (10km x 10km map)
GRID_RES = 200
MAP_SIZE = 10.0  # km


# ════════════════════════════════════════════════════════════════════
#  Experiment Configuration
# ════════════════════════════════════════════════════════════════════

def build_config() -> ExperimentConfig:
    """Build experiment configuration for the 6-robot 18-task lunar mission."""
    return ExperimentConfig(
        scenario=ScenarioConfig(
            num_robots=6,
            num_tasks=19,
            workspace_size=10.0,   # 10km x 10km
            d_0=5.0,               # characteristic distance for proximity bonus
        ),
        energy=EnergyConfig(
            energy_budget=100.0,   # 100 units per robot
            energy_threshold=30.0, # charge when below 30
            energy_per_dist=3.0,   # 3.0 units per km
            charging_time=0.0,     # instant charging
            num_charging_stations=5,
        ),
        dtta=DTTAConfig(
            eps=0.1,               # threshold decay
            monotonicity=1,        # monotone submodular
        ),
        seed=42,
    )


# ════════════════════════════════════════════════════════════════════
#  Environment (10km x 10km, matching grid_environment.py)
# ════════════════════════════════════════════════════════════════════

class LunarMap:
    def __init__(self):
        self.w, self.h = MAP_SIZE, MAP_SIZE
        self.craters = []
        self.buildings = []
        self.zones = []
        self.charging = []
        self._cost_grid = None

    def generate(self):
        """Generate environment using grid_environment.py data."""
        self.craters = _generate_dense_craters(seed=42)
        for key, b in BUILDINGS.items():
            self.buildings.append(dict(
                cx=b['cx'], cy=b['cy'], w=b['w'], h=b['h'],
                label=key, type=key
            ))
        for key, z in ZONES.items():
            self.zones.append(dict(cx=z['cx'], cy=z['cy'], r=z['r'], key=key))
        for key, (cx, cy) in CHARGING_STATIONS.items():
            self.charging.append((cx, cy))

    def build_cost_grid(self, res=GRID_RES):
        if self._cost_grid is not None:
            return self._cost_grid
        grid = np.ones((res, res), dtype=float)
        cell_x = self.w / res
        cell_y = self.h / res
        for i in range(res):
            for j in range(res):
                x = (j + 0.5) * cell_x
                y = (i + 0.5) * cell_y
                for cx, cy, r in self.craters:
                    dist = math.sqrt((x-cx)**2 + (y-cy)**2)
                    if dist < r:
                        grid[i, j] = 1000
                    elif dist < r + 0.2:
                        grid[i, j] = max(grid[i, j], 10)
                for b in self.buildings:
                    bx = b['cx'] - b['w']/2
                    by = b['cy'] - b['h']/2
                    if bx <= x <= bx+b['w'] and by <= y <= by+b['h']:
                        grid[i, j] = 1000
        self._cost_grid = grid
        return grid


# ════════════════════════════════════════════════════════════════════
#  3-Level H-LTLf Specification [Luo & Liu, IEEE T-RO 2025]
# ════════════════════════════════════════════════════════════════════

# Robot capabilities (heterogeneous)
ROBOT_CAPABILITIES = {
    0: ['site_sci', 'site_sto', 'site_lss', 'test_pressure', 'calibrate_sensors'],
    1: ['site_mrs', 'site_reg', 'site_obs', 'seal_module', 'verify_integrity', 'commission_system'],
    2: ['install_air', 'install_hab', 'install_lab'],
    3: ['setup_comm', 'install_sol', 'build_wtp'],
    4: ['patrol_north', 'patrol_south'],
    5: None,  # Multi-purpose: can do any task
}


def build_hltl_mission(cfg: ExperimentConfig):
    """Build 3-level H-LTLf mission using HFormula and HierarchyGraph.

    Lunar base construction scenario with 19 tasks across 4 phases.

    Returns:
        mission_formula: HFormula — top-level H-LTLf formula
        hierarchy: HierarchyGraph — 3-level task hierarchy
        cyclic_routes: dict — patrol route definitions
    """
    # ── Task definitions ──────────────────────────────────────────
    zone_pos = {z['key']: (z['cx'], z['cy']) for z in
                [{'key':'SCI','cx':1.3,'cy':8.3}, {'key':'STO','cx':7.8,'cy':7.3},
                 {'key':'LSS','cx':8.8,'cy':3.8}, {'key':'MRS','cx':2.7,'cy':4.0},
                 {'key':'REG','cx':5.3,'cy':2.2}, {'key':'OBS','cx':6.0,'cy':8.8}]}
    bldg_pos = {'AIR': (4.3,6.2), 'HAB': (4.7,6.8), 'LAB': (4.2,5.6),
                'CC': (5.2,6.2), 'SOL': (4.2,7.3), 'WTP': (3.3,5.8)}

    # (task_name, location_key, complexity)
    task_defs = [
        # Phase 1: Site survey
        ('site_sci',       'SCI',  4.0), ('site_sto',       'STO',  4.5),
        ('site_lss',       'LSS',  4.0), ('site_mrs',       'MRS',  3.5),
        ('site_reg',       'REG',  4.0), ('site_obs',       'OBS',  3.0),
        # Phase 2: Installation
        ('install_air',    'AIR',  3.0), ('install_hab',    'HAB',  3.5),
        ('install_lab',    'LAB',  3.5), ('setup_comm',     'CC',   2.5),
        ('install_sol',    'SOL',  3.0), ('build_wtp',      'WTP',  3.0),
        # Phase 3: Acceptance testing
        ('test_pressure',  'SCI',  5.0), ('calibrate_sensors','STO', 5.5),
        ('seal_module',    'LSS',  5.0), ('verify_integrity','MRS',  4.5),
        ('commission_system','REG', 5.0),
        # Phase 4: Cyclic patrol
        ('patrol_north',   'SCI',  2.0), ('patrol_south',   'LSS',  2.0),
    ]

    # ── Build H-LTLf formula tree ─────────────────────────────────
    #   Following Luo & Liu (IEEE T-RO 2025) standard notation:
    #     L_k: φ^i_k = ...   where k = level, i = index within level
    #     Composite propositions reference child specs by name.

    # L3: leaf formulas (task-level specifications)
    phi_13 = HFormula.seq(                              # North survey
        HFormula.atom('site_sci'),
        HFormula.atom('site_sto'),
        HFormula.atom('site_lss'),
    )
    phi_23 = HFormula.seq(                              # South survey
        HFormula.atom('site_mrs'),
        HFormula.atom('site_reg'),
        HFormula.atom('site_obs'),
    )
    phi_33 = HFormula.seq(                              # Structural installation
        HFormula.atom('install_air'),
        HFormula.atom('install_hab'),
        HFormula.atom('install_lab'),
    )
    phi_43 = HFormula.seq(                              # Facility installation
        HFormula.atom('setup_comm'),
        HFormula.atom('install_sol'),
        HFormula.atom('build_wtp'),
    )
    phi_53 = HFormula.seq(                              # Acceptance A
        HFormula.atom('test_pressure'),
        HFormula.atom('calibrate_sensors'),
    )
    phi_63 = HFormula.seq(                              # Acceptance B
        HFormula.atom('seal_module'),
        HFormula.atom('verify_integrity'),
        HFormula.atom('commission_system'),
    )

    # L2: phase formulas (composite propositions referencing L3 specs)
    phi_12 = HFormula.eventually(HFormula.and_(phi_13, HFormula.eventually(phi_23)))  # Site survey
    phi_22 = HFormula.eventually(HFormula.and_(phi_33, HFormula.eventually(phi_43)))  # Installation
    phi_32 = HFormula.eventually(HFormula.and_(phi_53, HFormula.eventually(phi_63)))  # Acceptance
    phi_42 = HFormula.and_(                           # Cyclic patrol
        HFormula.globally(HFormula.eventually(HFormula.atom('patrol_north'))),
        HFormula.globally(HFormula.eventually(HFormula.atom('patrol_south'))),
    )

    # L1: mission formula (root specification)
    mission_formula = HFormula.and_(
        HFormula.eventually(HFormula.and_(phi_12, HFormula.eventually(phi_22))),
        HFormula.eventually(phi_32),
        phi_42,
    )

    # ── Build hierarchy graph ─────────────────────────────────────
    hierarchy = HierarchyGraph()

    # Root (L0)
    root = TaskNode(name='lunar_base_mission', level=0, formula=mission_formula,
                    agent_types=['builder', 'installer', 'patrol'])
    hierarchy.add_task(root)

    # Phase nodes (L1)
    for phase_name, formula in [('survey_phase', phi_12), ('install_phase', phi_22),
                                 ('accept_phase', phi_32), ('patrol_phase', phi_42)]:
        phase = TaskNode(name=phase_name, level=1, formula=formula)
        hierarchy.add_task(phase, parent='lunar_base_mission')

    # Leaf task nodes (L2)
    phase_map = {
        'site_sci': 'survey_phase', 'site_sto': 'survey_phase',
        'site_lss': 'survey_phase', 'site_mrs': 'survey_phase',
        'site_reg': 'survey_phase', 'site_obs': 'survey_phase',
        'install_air': 'install_phase', 'install_hab': 'install_phase',
        'install_lab': 'install_phase', 'setup_comm': 'install_phase',
        'install_sol': 'install_phase', 'build_wtp': 'install_phase',
        'test_pressure': 'accept_phase', 'calibrate_sensors': 'accept_phase',
        'seal_module': 'accept_phase', 'verify_integrity': 'accept_phase',
        'commission_system': 'accept_phase',
        'patrol_north': 'patrol_phase', 'patrol_south': 'patrol_phase',
    }
    for name, loc, complexity in task_defs:
        region = loc if loc in zone_pos else ''
        leaf = TaskNode(name=name, level=2, formula=HFormula.atom(name),
                        region=region, duration_est=complexity, energy_cost=complexity)
        hierarchy.add_task(leaf, parent=phase_map[name])

    # ── Extract leaf specs and build auxiliary data ────────────────
    leaf_names = hierarchy.get_leaf_names()
    task_to_idx = {name: i for i, name in enumerate(leaf_names)}

    rng = np.random.RandomState(cfg.seed)
    task_positions = {}
    task_complexities = {}
    for name, loc, complexity in task_defs:
        base = zone_pos.get(loc) or bldg_pos.get(loc) or (5.0, 5.0)
        jx = rng.uniform(-0.15, 0.15)
        jy = rng.uniform(-0.15, 0.15)
        task_positions[name] = (
            np.clip(base[0] + jx, 0.2, 9.8),
            np.clip(base[1] + jy, 0.2, 9.8),
        )
        task_complexities[name] = complexity

    # Manual precedence edges matching the H-LTLf spec structure.
    # Each edge (A, B) means task A must complete before task B.
    precedence_edges = [
        # φ^1_3: north survey sequence
        ('site_sci', 'site_sto'), ('site_sto', 'site_lss'),
        # φ^2_3: south survey sequence
        ('site_mrs', 'site_reg'), ('site_reg', 'site_obs'),
        # φ^3_3: structural installation sequence
        ('install_air', 'install_hab'), ('install_hab', 'install_lab'),
        # φ^4_3: facility installation sequence
        ('setup_comm', 'install_sol'), ('install_sol', 'build_wtp'),
        # φ^5_3: acceptance A sequence
        ('test_pressure', 'calibrate_sensors'),
        # φ^6_3: acceptance B sequence
        ('seal_module', 'verify_integrity'), ('verify_integrity', 'commission_system'),
        # Cross-phase: survey → installation
        ('site_sci', 'install_air'), ('site_mrs', 'setup_comm'),
        # Cross-phase: installation → acceptance
        ('install_air', 'test_pressure'), ('install_lab', 'seal_module'),
        # Cross-phase: survey → patrol
        ('site_sci', 'patrol_north'), ('site_sto', 'patrol_north'),
        ('site_lss', 'patrol_south'), ('site_mrs', 'patrol_south'),
    ]

    cyclic_routes = {
        'patrol_north': {'waypoints': ['SCI', 'STO', 'SCI'], 'desc': 'SCI <-> STO'},
        'patrol_south': {'waypoints': ['LSS', 'MRS', 'LSS'], 'desc': 'LSS <-> MRS'},
    }

    return mission_formula, hierarchy, {
        'leaf_names': leaf_names,
        'task_to_idx': task_to_idx,
        'task_positions': task_positions,
        'task_complexities': task_complexities,
        'precedence_edges': precedence_edges,
        'cyclic_routes': cyclic_routes,
    }


# ════════════════════════════════════════════════════════════════════
#  A* Path Planning
# ════════════════════════════════════════════════════════════════════

def astar(env: LunarMap, start: Tuple[float,float], goal: Tuple[float,float],
          res: int = GRID_RES) -> List[Tuple[float,float]]:
    cost_grid = env.build_cost_grid(res)
    cx = env.w / res
    cy = env.h / res
    sx = np.clip(int(start[0]/cx), 0, res-1)
    sy = np.clip(int(start[1]/cy), 0, res-1)
    gx = np.clip(int(goal[0]/cx), 0, res-1)
    gy = np.clip(int(goal[1]/cy), 0, res-1)

    nb = [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    df = [1,1,1,1,1.414,1.414,1.414,1.414]
    h = lambda ax,ay: math.sqrt((ax-gx)**2+(ay-gy)**2)*cx

    open_set = [(h(sx,sy), 0, sx, sy)]
    came = {}
    g = {(sx,sy): 0}
    vis = set()

    while open_set:
        f, gc, cx_, cy_ = heapq.heappop(open_set)
        if (cx_,cy_) in vis: continue
        vis.add((cx_,cy_))
        if cx_==gx and cy_==gy:
            path = []
            nd = (gx,gy)
            while nd in came:
                path.append((nd[0]*cx, nd[1]*cy))
                nd = came[nd]
            path.append(start)
            path.reverse()
            return path
        for (dx,dy),d in zip(nb,df):
            nx, ny = cx_+dx, cy_+dy
            if 0<=nx<res and 0<=ny<res and (nx,ny) not in vis:
                mc = cost_grid[ny,nx]*d*cx
                ng = gc+mc
                if ng < g.get((nx,ny), float('inf')):
                    g[(nx,ny)] = ng
                    came[(nx,ny)] = (cx_,cy_)
                    heapq.heappush(open_set, (ng+h(nx,ny), ng, nx, ny))
    return [start, goal]


def nearest_charging(env: LunarMap, pos: Tuple[float,float]) -> Tuple[float,float]:
    return min(env.charging, key=lambda c: (c[0]-pos[0])**2 + (c[1]-pos[1])**2)


# ════════════════════════════════════════════════════════════════════
#  Path Planning with EnergyManager
# ════════════════════════════════════════════════════════════════════

def plan_paths_with_energy_manager(env: LunarMap, allocation: Dict,
                                    em: EnergyManager, cfg: ExperimentConfig,
                                    cyclic_routes: Dict) -> Tuple:
    """Plan A* paths with EnergyManager-based charging logic.

    Returns:
        all_paths: List[List[Tuple]] — per-robot A* waypoint paths
        all_charging_steps: List[List[int]] — per-robot charging step indices
        all_energy_trajs: List[List[float]] — per-robot energy trajectory
    """
    selected = allocation['selected']
    task_pos = allocation['task_positions']
    task_names = allocation['task_names']
    Na = len(selected)
    depot = (3.3, 7.0)
    zone_pos = {'SCI': (1.3,8.3), 'STO': (7.8,7.3), 'LSS': (8.8,3.8),
                'MRS': (2.7,4.0), 'REG': (5.3,2.2), 'OBS': (6.0,8.8)}

    all_paths = []
    all_charging_steps = []
    all_energy_trajs = []

    for a in range(Na):
        tasks_a = selected[a][1:]  # skip agent_id
        if not tasks_a:
            all_paths.append([depot])
            all_charging_steps.append([])
            all_energy_trajs.append([cfg.energy.energy_budget])
            continue

        path = [depot]
        energy_traj = [cfg.energy.energy_budget]
        charging_steps = []
        current = depot

        def compute_path_cost(p):
            """Compute A* path cost in energy units."""
            if len(p) < 2:
                return 0.0
            total = 0.0
            for i in range(1, len(p)):
                dx = p[i][0] - p[i-1][0]
                dy = p[i][1] - p[i-1][1]
                total += math.sqrt(dx*dx + dy*dy)
            return total * cfg.energy.energy_per_dist

        def go_to_cs(from_pos):
            """Navigate to nearest charging station via A*, recharge."""
            cs = nearest_charging(env, from_pos)
            seg = astar(env, from_pos, cs)
            if seg and len(seg) > 1:
                for pt in seg[1:]:
                    path.append(pt)
                    energy_traj.append(em.robots[a].remaining_energy)
            cost_to_cs = compute_path_cost(seg)
            em.execute_task(a, cs, -1, cost_override=cost_to_cs)
            em.go_to_charging_station(a)
            charging_steps.append(len(path) - 1)
            energy_traj[-1] = cfg.energy.energy_budget
            return cs

        def go_to(target_pos, task_id):
            """Navigate to target via A*, update energy via EnergyManager."""
            seg = astar(env, current, target_pos)
            if seg and len(seg) > 1:
                for pt in seg[1:]:
                    path.append(pt)
                    energy_traj.append(em.robots[a].remaining_energy)
            a_star_cost = compute_path_cost(seg)
            em.execute_task(a, target_pos, task_id, cost_override=a_star_cost)

        for i, tid in enumerate(tasks_a):
            task_name = task_names[tid]

            # First task: go directly (full energy, no check)
            if i == 0:
                if task_name in cyclic_routes:
                    waypoints = cyclic_routes[task_name]['waypoints']
                    for wp_name in waypoints:
                        wp_pos = zone_pos[wp_name]
                        go_to(wp_pos, tid)
                        current = wp_pos
                else:
                    go_to(task_pos[task_name], tid)
                    current = task_pos[task_name]
                continue

            # Subsequent tasks: check energy, charge if needed
            if task_name in cyclic_routes:
                waypoints = cyclic_routes[task_name]['waypoints']
                for wp_name in waypoints:
                    wp_pos = zone_pos[wp_name]
                    if em.needs_charging(a, wp_pos):
                        current = go_to_cs(current)
                    go_to(wp_pos, tid)
                    current = wp_pos
            else:
                target = task_pos[task_name]
                if em.needs_charging(a, target):
                    current = go_to_cs(current)
                go_to(target, tid)
                current = target

        # Final energy trajectory value
        energy_traj.append(em.robots[a].remaining_energy)

        all_paths.append(path)
        all_charging_steps.append(charging_steps)
        all_energy_trajs.append(energy_traj)

    return all_paths, all_charging_steps, all_energy_trajs


# ════════════════════════════════════════════════════════════════════
#  Animation
# ════════════════════════════════════════════════════════════════════

def build_animation(env: LunarMap, allocation: Dict,
                    robot_paths, charging_events, energy_trajectories,
                    cfg: ExperimentConfig, cyclic_routes: Dict,
                    output_path='figures/full_pipeline_10.gif', n_frames=400):
    Na = len(robot_paths)
    task_pos = allocation['task_positions']
    task_names = allocation['task_names']
    selected = allocation['selected']
    E0 = cfg.energy.energy_budget
    THRESH = cfg.energy.energy_threshold

    max_steps = max(len(p) for p in robot_paths) if robot_paths else 1
    SPEED = max(1, max_steps // n_frames)

    fig = plt.figure(figsize=(12, 7))
    gs = fig.add_gridspec(2, 3, height_ratios=[5, 1], width_ratios=[2.2, 0.8, 0.8],
                          wspace=0.35, hspace=0.40)
    ax_map = fig.add_subplot(gs[0, 0])
    ax_energy = fig.add_subplot(gs[0, 1])
    ax_progress = fig.add_subplot(gs[0, 2])
    ax_legend = fig.add_subplot(gs[1, :])
    ax_legend.axis('off')

    # ── Map (0.1km grid matching grid_environment.py) ──
    ax_map.set_facecolor('white')
    for x in np.arange(0, MAP_SIZE+0.01, 0.1):
        ax_map.axvline(x, color='#E0E0E0', lw=0.25, zorder=0)
    for y in np.arange(0, MAP_SIZE+0.01, 0.1):
        ax_map.axhline(y, color='#E0E0E0', lw=0.25, zorder=0)

    # Zones (colors/hatch from grid_environment.py ZONES)
    for z in env.zones:
        key = z['key']
        zdata = ZONES[key]
        ax_map.add_patch(Circle((z['cx'],z['cy']), z['r'],
                         fc=zdata['fc'], ec=zdata['ec'],
                         lw=1.2, alpha=0.6, zorder=1, hatch=zdata['hatch']))
        ax_map.text(z['cx'], z['cy'], z['key'], fontsize=8, ha='center', va='center',
                    fontweight='bold', color=zdata['ec'], zorder=10)

    # Craters
    for cx, cy, r in env.craters:
        ax_map.add_patch(Circle((cx,cy), r, fc=CRATER_FC, ec=CRATER_EC,
                         lw=0.3 if r<0.15 else 0.5, alpha=0.55, zorder=2))

    # Buildings (colors from grid_environment.py BUILDINGS)
    for b in env.buildings:
        key = b['label']
        fc = BUILDINGS[key]['fc']
        ec = BUILDINGS[key]['ec']
        x, y = b['cx']-b['w']/2, b['cy']-b['h']/2
        ax_map.add_patch(FancyBboxPatch((x,y), b['w'], b['h'], boxstyle='round,pad=0.03',
                         fc=fc, ec=ec, lw=1.0, alpha=0.85, zorder=3))
        ax_map.text(b['cx'], b['cy'], b['label'], fontsize=5.5, ha='center', va='center',
                    fontweight='bold', color='#212121', zorder=4)

    # Charging stations
    for cx, cy in env.charging:
        ax_map.add_patch(Circle((cx,cy), 0.15, fc='#FFD600', ec='#F9A825',
                         lw=0.8, alpha=0.85, zorder=4))
        ax_map.text(cx, cy, 'CS', fontsize=4, ha='center', va='center',
                    fontweight='bold', color='#E65100', zorder=5)

    # Task waypoints
    for i, name in enumerate(task_names):
        tx, ty = task_pos[name]
        ax_map.plot(tx, ty, 'o', color='#E91E63', markersize=4,
                    markeredgecolor='#880E4F', markeredgewidth=0.5, zorder=5)

    ax_map.set_xlim(0, MAP_SIZE)
    ax_map.set_ylim(0, MAP_SIZE)
    ax_map.set_aspect('equal')
    ax_map.set_xlabel('X (km)', fontsize=7)
    ax_map.set_ylabel('Y (km)', fontsize=7)
    ax_map.set_title('3-Level H-LTLf + DTTA: Multi-Robot Lunar Base Construction',
                     fontsize=9, fontweight='bold', loc='left', pad=8)

    # Robot trails and dots
    trail_lines, robot_dots = [], []
    for a in range(Na):
        ln, = ax_map.plot([], [], '-', color=ROBOT_COLORS[a], lw=0.7, alpha=0.5)
        trail_lines.append(ln)
        dot, = ax_map.plot([], [], ROBOT_MARKERS[a], color=ROBOT_COLORS[a],
                           markersize=5.5, markeredgecolor='white', markeredgewidth=0.4, zorder=7)
        robot_dots.append(dot)

    charge_flashes = []
    for a in range(Na):
        fl, = ax_map.plot([], [], '*', color='#FFB300', markersize=12,
                          markeredgecolor='#E65100', markeredgewidth=0.5, zorder=9, visible=False)
        charge_flashes.append(fl)

    # Legend below figure (Map Elements, matching grid_environment.py style)
    leg_els = [mpatches.Patch(fc=CRATER_FC, ec=CRATER_EC, alpha=0.6, label='Crater')]
    for key in ['SCI', 'STO', 'LSS', 'MRS', 'REG', 'OBS']:
        zdata = ZONES[key]
        leg_els.append(mpatches.Patch(fc=zdata['fc'], ec=zdata['ec'], alpha=0.6,
                                       label=f"{key}  {zdata['name']}"))
    for key in ['AIR', 'HAB', 'LAB', 'WH', 'CC', 'SOL', 'GAR', 'WTP', 'RD']:
        bdata = BUILDINGS[key]
        leg_els.append(mpatches.Patch(fc=bdata['fc'], ec=bdata['ec'], alpha=0.8,
                                       label=f"{key}  {bdata['name']}"))
    leg_els.append(mpatches.Patch(fc='#FFD600', ec='#F9A825', alpha=0.8,
                                   label='CS  Charging Station'))
    for a in range(Na):
        leg_els.append(Line2D([0],[0], marker=ROBOT_MARKERS[a], color='w',
                       markerfacecolor=ROBOT_COLORS[a], markersize=4.5,
                       label=f'{ROBOT_NAMES[a]} ({ROBOT_TYPES[a]})'))
    leg_els.append(Line2D([0],[0], marker='o', color='w', markerfacecolor='#E91E63',
                   markeredgecolor='#880E4F', markersize=4, label='Task'))
    leg_els.append(Line2D([0],[0], marker='*', color='w', markerfacecolor='#FFB300',
                   markeredgecolor='#E65100', markersize=7, label='Charging'))

    leg = ax_legend.legend(handles=leg_els, loc='upper center', fontsize=5.5,
                           frameon=False, ncol=3, title='Map Elements')
    leg.get_title().set_fontsize(6.5)
    leg.get_title().set_fontweight('bold')

    # Energy bars
    bar_y = np.arange(Na)
    bars = ax_energy.barh(bar_y, [E0]*Na, height=0.55, color=ROBOT_COLORS[:Na],
                          edgecolor='white', lw=0.3)
    ax_energy.axvline(x=THRESH, color='#E53935', ls='--', lw=1.0, alpha=0.8)
    ax_energy.text(THRESH+2, Na-0.3, 'threshold', fontsize=5, color='#E53935', va='top')
    ax_energy.set_yticks(bar_y)
    ax_energy.set_yticklabels([f'{ROBOT_NAMES[a]}\n({ROBOT_TYPES[a][:4]})' for a in range(Na)], fontsize=5)
    ax_energy.set_xlabel('Energy', fontsize=7)
    ax_energy.set_title('Energy', fontsize=8, fontweight='bold', loc='left', pad=6)
    ax_energy.set_xlim(0, E0*1.1)
    ax_energy.invert_yaxis()
    ax_energy.spines['top'].set_visible(False)
    ax_energy.spines['right'].set_visible(False)

    # Progress bars
    total_t = [max(len(selected[a])-1, 1) for a in range(Na)]
    prog_bars = ax_progress.barh(bar_y, [0]*Na, height=0.55, color=ROBOT_COLORS[:Na],
                                  edgecolor='white', lw=0.3, alpha=0.7)
    ax_progress.set_yticks(bar_y)
    ax_progress.set_yticklabels(['']*Na)
    ax_progress.set_xlabel('Tasks done', fontsize=7)
    ax_progress.set_title('Progress', fontsize=8, fontweight='bold', loc='left', pad=6)
    ax_progress.set_xlim(0, max(total_t)+0.5)
    ax_progress.invert_yaxis()
    ax_progress.spines['top'].set_visible(False)
    ax_progress.spines['right'].set_visible(False)

    title_text = fig.suptitle('', fontsize=9, fontweight='bold', y=0.99)

    # Precompute charging lookup from EnergyManager data
    robot_charging_at = {a: set(charging_events[a]) for a in range(Na)}

    def update(frame):
        step = min(frame * SPEED, max_steps - 1)

        for a in range(Na):
            path = robot_paths[a]
            energy_traj = energy_trajectories[a]
            if not path: continue
            idx = min(step, len(path)-1)

            if idx > 0:
                trail_lines[a].set_data([p[0] for p in path[:idx+1]],
                                        [p[1] for p in path[:idx+1]])
            robot_dots[a].set_data([path[idx][0]], [path[idx][1]])

            # Energy from trajectory (precomputed from EnergyManager)
            e_idx = min(idx, len(energy_traj)-1)
            energy = max(0, energy_traj[e_idx])
            bars[a].set_width(energy)
            bars[a].set_facecolor('#E53935' if energy < THRESH else ROBOT_COLORS[a])

            is_charging = any(abs(idx - s) < 3 for s in robot_charging_at[a])
            charge_flashes[a].set_visible(is_charging)
            if is_charging:
                charge_flashes[a].set_data([path[idx][0]], [path[idx][1]])

            n_t = len(selected[a]) - 1
            done = min(int(idx / max(len(path)-1,1) * n_t), n_t) if n_t > 0 else 0
            prog_bars[a].set_width(done)

        # Phase display
        frac = frame / max(n_frames-1, 1)
        if frac < 0.3:
            phase = 'Phase 1+2: Survey & Installation (Parallel)'
        elif frac < 0.6:
            phase = 'Phase 3: Acceptance Testing'
        else:
            phase = 'Phase 4: Cyclic Patrol'
        n_charge = sum(1 for a in range(Na) for s in robot_charging_at[a] if s <= step)
        title_text.set_text(f'3-Level H-LTLf + DTTA — {phase}  |  Charging: {n_charge}')

        return trail_lines + robot_dots + list(bars) + list(prog_bars) + charge_flashes + [title_text]

    total_frames = min(n_frames, max_steps//SPEED + 1)
    os.makedirs(os.path.dirname(output_path), exist_ok=True)

    # Render frames and save as GIF
    frames = []
    for f in range(total_frames):
        update(f)
        buf = io.BytesIO()
        fig.savefig(buf, format='png', dpi=100, facecolor='white')
        buf.seek(0)
        img = np.array(Image.open(buf).convert('RGB'))
        frames.append(img)
        if (f+1) % 50 == 0:
            print(f"  Rendered frame {f+1}/{total_frames}")

    imageio.mimsave(output_path, frames, fps=20, loop=0)
    print(f"Saved: {output_path} ({total_frames} frames)")

    snap = output_path.replace('.gif', '_snapshot.png')
    fig.savefig(snap, dpi=300, bbox_inches='tight', facecolor='white')
    print(f"Saved: {snap}")
    plt.close(fig)


# ════════════════════════════════════════════════════════════════════
#  Main
# ════════════════════════════════════════════════════════════════════

def main():
    print("=" * 60)
    print("Full Pipeline: 3-Level H-LTLf + EnergyAwareDTTA + A*")
    print("6 Heterogeneous Robots, 19 Tasks, Parallel Execution")
    print("=" * 60)

    total_start = time.time()
    Na = 6

    # ── [1/6] Configuration ──────────────────────────────────────
    print("\n[1/6] Building configuration...")
    cfg = build_config()
    print(f"  Energy budget: {cfg.energy.energy_budget}, threshold: {cfg.energy.energy_threshold}")
    print(f"  Cost/km: {cfg.energy.energy_per_dist}, DTTA eps: {cfg.dtta.eps}")

    # ── [2/6] Environment ────────────────────────────────────────
    print("\n[2/6] Loading lunar base environment from grid_environment.py...")
    t0 = time.time()
    env = LunarMap()
    env.generate()
    env.build_cost_grid(GRID_RES)
    print(f"  Craters: {len(env.craters)}, Buildings: {len(env.buildings)}")
    print(f"  Zones: {len(env.zones)}, Charging: {len(env.charging)}")
    print(f"  Time: {time.time()-t0:.3f}s")

    # ── [3/6] H-LTLf Specification ───────────────────────────────
    print("\n[3/6] Building 3-Level H-LTLf mission (HFormula + HierarchyGraph)...")
    t0 = time.time()
    mission_formula, hierarchy, mission_data = build_hltl_mission(cfg)
    leaf_names = mission_data['leaf_names']
    task_to_idx = mission_data['task_to_idx']
    task_positions = mission_data['task_positions']
    task_complexities = mission_data['task_complexities']
    precedence_edges = mission_data['precedence_edges']
    cyclic_routes = mission_data['cyclic_routes']

    print(f"  Leaf tasks: {len(leaf_names)}")
    print(f"  Precedence edges: {len(precedence_edges)}")
    print(f"  H-LTLf formula structure:")
    print(f"    L1: survey_install ∥ acceptance ∥ cyclic_patrol")
    print(f"    L2: {len([n for n in leaf_names if n.startswith('site')])} survey + "
          f"{len([n for n in leaf_names if n.startswith(('install','setup','build'))])} install + "
          f"{len([n for n in leaf_names if n.startswith(('test','calibrate','seal','verify','commission'))])} accept + "
          f"{len([n for n in leaf_names if n.startswith('patrol')])} patrol")
    for edge in precedence_edges:
        print(f"    {edge[0]} -> {edge[1]}")
    print(f"  Time: {time.time()-t0:.3f}s")

    # ── [4/6] DTTA Input Conversion ──────────────────────────────
    print("\n[4/6] Converting to DTTA input (HLTLtoDTTAAdapter)...")
    t0 = time.time()
    depot = (3.3, 7.0)
    robot_positions = [depot] * Na
    cs_list = list(env.charging)

    adapter = HLTLtoDTTAAdapter(num_robots=Na, workspace_size=cfg.scenario.workspace_size)
    dtta_input = adapter.convert_from_specs(
        task_ids=leaf_names,
        precedence_edges=precedence_edges,
        task_complexities=task_complexities,
        task_positions=task_positions,
        robot_positions=robot_positions,
        charging_stations=cs_list,
    )

    # Encode robot capability constraints into fitness matrix M.
    # M[a][j] = 0 for tasks that robot a cannot perform (except R6 which can do any).
    for a in range(Na):
        caps = ROBOT_CAPABILITIES.get(a)
        if caps is not None:
            for j, name in enumerate(leaf_names):
                if name not in caps:
                    dtta_input['M'][a][j] = 0.0

    print(f"  Nt={dtta_input['Nt']}, Na={dtta_input['Na']}")
    print(f"  Precedence matrix: {dtta_input['precedence'].sum():.0f} edges")
    print(f"  Task values (V): [{min(dtta_input['V']):.3f}, {max(dtta_input['V']):.3f}]")
    print(f"  Time: {time.time()-t0:.3f}s")

    # ── [5/6] Energy-Aware DTTA Allocation ───────────────────────
    print("\n[5/6] Running EnergyAwareDTTA allocation...")
    t0 = time.time()

    em = EnergyManager(
        energy_budget=cfg.energy.energy_budget,
        energy_threshold=cfg.energy.energy_threshold,
        energy_per_dist=cfg.energy.energy_per_dist,
        charging_stations=cs_list,
        robot_positions=robot_positions,
    )
    af = AutomatonFilter(
        precedence=dtta_input['precedence'],
        decomp_map=dtta_input.get('decomp_map'),
    )
    dtta = EnergyAwareDTTA(
        V=dtta_input['V'],
        M=dtta_input['M'],
        Dist_mat=dtta_input['Dist_mat'],
        d_0=cfg.scenario.d_0,
        precedence=dtta_input['precedence'],
        energy_manager=em,
        automaton_filter=af,
        eps=cfg.dtta.eps,
    )

    Agents = list(range(Na))
    Tasks = list(range(dtta_input['Nt']))
    dtta.set_task_positions(dtta_input['task_positions'])
    result = dtta.run(Agents, Tasks)

    # Post-allocation: ensure all tasks are assigned to capable robots.
    # DTTA's greedy algorithm may leave some tasks unallocated due to
    # precedence constraints or energy penalties. Reassign unallocated
    # tasks to the capable robot with the fewest current tasks.
    selected = result['selected']
    allocated_tasks = set()
    for bundle in selected:
        allocated_tasks.update(bundle[1:])

    unallocated = [t for t in Tasks if t not in allocated_tasks]
    if unallocated:
        for t in unallocated:
            task_name = leaf_names[t]
            # Find capable robot with fewest tasks
            best_robot = None
            best_count = float('inf')
            for a in range(Na):
                caps = ROBOT_CAPABILITIES.get(a)
                if caps is None or task_name in caps:
                    count = len(selected[a]) - 1
                    if count < best_count:
                        best_count = count
                        best_robot = a
            if best_robot is not None:
                selected[best_robot].append(t)
                allocated_tasks.add(t)
                print(f"  Reassigned {task_name} -> {ROBOT_NAMES[best_robot]}")
    task_names_list = dtta_input['task_ids']

    alloc = {
        'selected': selected,
        'total_value': result['total_value'],
        'robot_positions': robot_positions,
        'task_positions': task_positions,
        'task_names': task_names_list,
        'cyclic_routes': cyclic_routes,
    }

    print(f"  Total value: {result['total_value']:.4f}")
    print(f"  DTTA time: {result['dt']:.3f}s, consensus steps: {result['consensus_steps']}")
    for a in range(Na):
        tids = selected[a][1:]
        names = [task_names_list[t] for t in tids]
        print(f"  {ROBOT_NAMES[a]} ({ROBOT_TYPES[a][:4]}): {len(tids)} tasks -> {names}")
    print(f"  Time: {time.time()-t0:.3f}s")

    # ── [6/6] Path Planning + Animation ──────────────────────────
    print("\n[6/6] Planning paths with EnergyManager + A*...")
    t0 = time.time()

    # Reset EnergyManager for path planning (allocation used its own energy tracking)
    em.reset(robot_positions)

    paths, charge_steps, energy_trajs = plan_paths_with_energy_manager(
        env, alloc, em, cfg, cyclic_routes,
    )
    for a in range(Na):
        print(f"  {ROBOT_NAMES[a]}: {len(paths[a])} waypoints, "
              f"{len(charge_steps[a])} charging events")
    print(f"  Path planning time: {time.time()-t0:.3f}s")

    total_time = time.time() - total_start
    total_charge = sum(len(c) for c in charge_steps)
    print(f"\n{'='*60}")
    print(f"Summary (excluding animation):")
    print(f"  Total time: {total_time:.3f}s")
    print(f"  Total charging events: {total_charge}")
    print(f"  Energy budget: {cfg.energy.energy_budget} units, "
          f"threshold: {cfg.energy.energy_threshold} units")
    print(f"{'='*60}")

    print("\nBuilding animation...")
    build_animation(env, alloc, paths, charge_steps, energy_trajs,
                    cfg, cyclic_routes,
                    output_path='figures/full_pipeline_10.gif', n_frames=350)

    print("\nDone.")


if __name__ == '__main__':
    main()
