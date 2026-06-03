# -*- coding: utf-8 -*-
"""
Integrated Animation: H-LTL + DTTA + Obstacle Path Planning.

Full pipeline with dense obstacles, cyclic monitoring, and scientific context.

H-LTL mission specification:
    [](!collision) ^
    <>(survey_crater_A ; survey_crater_B ; survey_crater_C) ^
    <>(collect_samples ; analyze_in_lab) ^
    <>(construct_shelter ; test_pressurization) ^
    [](<>(PSR_patrol)) ^           ← cyclic: periodically re-visit PSR
    [](<>(KREEP_patrol)) ^         ← cyclic: periodically re-visit KREEP
    [](<>(magnetic_patrol)) ^      ← cyclic: periodically re-visit magnetic
    [](<>(volcanic_patrol)) ^      ← cyclic: periodically re-visit volcanic
    [](<>(melt_patrol))            ← cyclic: periodically re-visit melt sheet

6 robots, 24+ leaf tasks, dense crater field, elliptical convex obstacles.
"""

import os
import math
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Polygon as MplPolygon
from matplotlib.colors import LinearSegmentedColormap, ListedColormap
from matplotlib.animation import FuncAnimation, PillowWriter
from typing import List, Tuple, Dict
import heapq
from scipy.ndimage import zoom

from lunar_environment import (
    LunarEnvironment, ZONE_COLORS, ZONE_MARKERS,
    ScienceZone, ChargingStation, PatrolArea
)
from hltl_specification import (
    LunarMissionSpec, HFormula, HierarchyGraph,
    hltl_to_task_list, hltl_to_precedence_edges, hltl_to_decomp_sets
)
from adapter import HLTLtoDTTAAdapter
from automaton_filter import AutomatonFilter
from energy_manager import EnergyManager
from energy_aware_dtta import EnergyAwareDTTA

# Nature style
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
ROBOT_NAMES = ['Rover-A', 'Rover-B', 'Rover-C', 'Rover-D', 'Scout', 'Cargo']
ROBOT_MARKERS = ['o', 's', '^', 'D', 'P', 'X']

# Science zone positions (matching lunar_environment.py)
SCIENCE_ZONES = {
    'PSR':      {'pos': (15, 80), 'radius': 6, 'label': 'Shackleton PSR'},
    'KREEP':    {'pos': (70, 75), 'radius': 5, 'label': 'Procellarum KREEP'},
    'magnetic': {'pos': (85, 30), 'radius': 4, 'label': 'Reiner Gamma'},
    'volcanic': {'pos': (30, 25), 'radius': 5, 'label': 'Marius Hills'},
    'melt_sheet': {'pos': (55, 55), 'radius': 4, 'label': 'Copernicus melt'},
}

TASK_REGIONS = {
    'crater_A':    (18, 75),
    'crater_B':    (75, 82),
    'crater_C':    (55, 30),
    'site_alpha':  (35, 60),
    'base_site':   (50, 50),
    'sensor_north': (40, 85),
    'sensor_south': (60, 15),
    'relay_point':  (85, 50),
    'lander_zone':  (20, 20),
    'PSR':         (15, 80),
    'KREEP':       (70, 75),
    'magnetic':    (85, 30),
    'volcanic':    (30, 25),
    'melt_sheet':  (55, 55),
}


# ════════════════════════════════════════════════════════════════════
#  Step 1: Complex H-LTL with Cyclic Monitoring
# ════════════════════════════════════════════════════════════════════

def build_hltl_tasks() -> Dict:
    """
    Build complex multi-agent H-LTL mission with cyclic monitoring.

    H-LTL formula:
        [](!collision) ^
        <>(survey_crater_A ; survey_crater_B ; survey_crater_C) ^
        <>(collect_samples ; analyze_in_lab) ^
        <>(construct_shelter ; test_pressurization) ^
        [](<>(PSR_patrol)) ^
        [](<>(KREEP_patrol)) ^
        [](<>(magnetic_patrol)) ^
        [](<>(volcanic_patrol)) ^
        [](<>(melt_patrol))

    The [](<>(...)) pattern means: globally, eventually visit each zone.
    This creates cyclic patrol requirements — robots must periodically
    return to each science zone for re-monitoring.

    24 leaf tasks, 6 robots, 5 cyclic patrol zones.
    """
    # Define leaf tasks with positions and complexities
    task_defs = [
        # Phase 1: Crater survey (sequential chain)
        ('approach_crater_A',   'crater_A',   3.0),
        ('scan_surface_A',      'crater_A',   5.0),
        ('transmit_data_A',     'crater_A',   1.0),
        ('approach_crater_B',   'crater_B',   4.0),
        ('scan_surface_B',      'crater_B',   5.0),
        ('transmit_data_B',     'crater_B',   1.0),
        ('approach_crater_C',   'crater_C',   3.5),
        ('scan_surface_C',      'crater_C',   5.0),
        ('transmit_data_C',     'crater_C',   1.0),
        # Phase 2: Sample collection (sequential)
        ('navigate_to_site',    'site_alpha', 2.5),
        ('excavate_regolith',   'site_alpha', 4.0),
        ('seal_container',      'site_alpha', 1.5),
        ('transport_to_lander', 'lander_zone', 5.0),
        ('analyze_in_lab',      'lander_zone', 6.0),
        # Phase 3: Construction (sequential + parallel)
        ('clear_terrain',       'base_site',  3.0),
        ('level_ground',        'base_site',  2.5),
        ('deliver_modules',     'base_site',  4.0),
        ('assemble_frame',      'base_site',  5.0),
        ('install_solar_panel', 'base_site',  3.5),
        ('test_pressurization', 'base_site',  2.0),
        # Phase 4: Cyclic patrol tasks (one per science zone)
        ('PSR_patrol',          'PSR',        2.0),
        ('KREEP_patrol',        'KREEP',      2.0),
        ('magnetic_patrol',     'magnetic',   2.0),
        ('volcanic_patrol',     'volcanic',   2.0),
        ('melt_patrol',         'melt_sheet', 2.0),
    ]

    task_names = []
    task_positions = {}
    task_complexities = {}
    rng = np.random.RandomState(42)

    for name, region, complexity in task_defs:
        task_names.append(name)
        base = TASK_REGIONS.get(region, (50, 50))
        jx = rng.uniform(-2, 2)
        jy = rng.uniform(-2, 2)
        task_positions[name] = (
            np.clip(base[0] + jx, 3, 97),
            np.clip(base[1] + jy, 3, 97)
        )
        task_complexities[name] = complexity

    # Precedence edges (H-LTL temporal constraints)
    precedence_edges = [
        # Crater A: approach -> scan -> transmit
        ('approach_crater_A', 'scan_surface_A'),
        ('scan_surface_A', 'transmit_data_A'),
        # Crater B: approach -> scan -> transmit (after A)
        ('transmit_data_A', 'approach_crater_B'),
        ('approach_crater_B', 'scan_surface_B'),
        ('scan_surface_B', 'transmit_data_B'),
        # Crater C: approach -> scan -> transmit (after B)
        ('transmit_data_B', 'approach_crater_C'),
        ('approach_crater_C', 'scan_surface_C'),
        ('scan_surface_C', 'transmit_data_C'),
        # Sample collection (after surveys)
        ('transmit_data_C', 'navigate_to_site'),
        ('navigate_to_site', 'excavate_regolith'),
        ('excavate_regolith', 'seal_container'),
        ('seal_container', 'transport_to_lander'),
        ('transport_to_lander', 'analyze_in_lab'),
        # Construction (after samples)
        ('analyze_in_lab', 'clear_terrain'),
        ('clear_terrain', 'level_ground'),
        ('level_ground', 'deliver_modules'),
        ('deliver_modules', 'assemble_frame'),
        ('deliver_modules', 'install_solar_panel'),
        ('assemble_frame', 'test_pressurization'),
        ('install_solar_panel', 'test_pressurization'),
    ]

    # Decomposition sets (multi-agent handoff points)
    decomp_sets = {
        'transmit_data_A': {'q_transmit_A_pre', 'q_transmit_A_post'},
        'transmit_data_B': {'q_transmit_B_pre', 'q_transmit_B_post'},
        'transmit_data_C': {'q_transmit_C_pre', 'q_transmit_C_post'},
        'transport_to_lander': {'q_transport_pre', 'q_transport_post'},
        'assemble_frame': {'q_assemble_pre', 'q_assemble_post'},
    }

    # Cyclic patrol zones (H-LTL: [](<>(patrol)))
    cyclic_zones = ['PSR_patrol', 'KREEP_patrol', 'magnetic_patrol',
                    'volcanic_patrol', 'melt_patrol']

    return {
        'task_names': task_names,
        'task_positions': task_positions,
        'task_complexities': task_complexities,
        'precedence_edges': precedence_edges,
        'decomp_sets': decomp_sets,
        'cyclic_zones': cyclic_zones,
    }


# ════════════════════════════════════════════════════════════════════
#  Step 2: DTTA Allocation
# ════════════════════════════════════════════════════════════════════

def run_dtta_allocation(hltl_data: Dict, env: LunarEnvironment,
                        num_robots: int = 6, seed: int = 42) -> Dict:
    """Run energy-aware DTTA for task allocation."""
    task_names = hltl_data['task_names']
    Nt = len(task_names)
    Na = num_robots

    robot_positions = [
        (10, 10), (90, 10), (10, 90), (90, 90), (50, 8), (8, 50)
    ][:Na]

    cs_positions = [(cs.x, cs.y) for cs in env.charging_stations]
    if len(cs_positions) < 2:
        cs_positions = [(12, 12), (88, 88)]

    adapter = HLTLtoDTTAAdapter(num_robots=Na, workspace_size=100.0)
    data = adapter.convert_from_specs(
        task_ids=task_names,
        precedence_edges=hltl_data['precedence_edges'],
        task_complexities=hltl_data['task_complexities'],
        task_positions=hltl_data['task_positions'],
        robot_positions=robot_positions,
        charging_stations=cs_positions,
        decomp_sets=hltl_data['decomp_sets'],
    )

    automaton_filter = AutomatonFilter(
        precedence=data['precedence'],
        decomp_map=data['decomp_map'],
    )
    energy_manager = EnergyManager(
        energy_budget=200.0,
        energy_threshold=40.0,
        energy_per_dist=1.0,
        charging_stations=data['charging_stations'],
        robot_positions=data['robot_positions'],
    )
    ea_dtta = EnergyAwareDTTA(
        V=data['V'], M=data['M'], Dist_mat=data['Dist_mat'],
        d_0=10.0, precedence=data['precedence'],
        energy_manager=energy_manager,
        automaton_filter=automaton_filter,
        eps=0.1,
    )
    ea_dtta.set_task_positions(data['task_positions'])

    result = ea_dtta.run(list(range(Na)), list(range(Nt)))

    result['robot_positions'] = robot_positions
    result['task_positions'] = data['task_positions']
    result['task_names'] = task_names
    result['charging_stations'] = cs_positions
    result['data'] = data

    return result


# ════════════════════════════════════════════════════════════════════
#  Step 3: A* Path Planning
# ════════════════════════════════════════════════════════════════════

def astar_on_env(env: LunarEnvironment,
                 start: Tuple[float, float],
                 goal: Tuple[float, float],
                 grid_res: int = 150) -> List[Tuple[float, float]]:
    """A* path planning on cost grid."""
    size = env.size
    cell = size / grid_res

    sx, sy = int(start[0] / cell), int(start[1] / cell)
    gx, gy = int(goal[0] / cell), int(goal[1] / cell)
    sx, sy = np.clip(sx, 0, grid_res - 1), np.clip(sy, 0, grid_res - 1)
    gx, gy = np.clip(gx, 0, grid_res - 1), np.clip(gy, 0, grid_res - 1)

    cost_grid = zoom(env.cost_map, grid_res / env.res, order=1)
    cost_grid = np.clip(cost_grid, 1, 50)
    obs = zoom(env.get_obstacle_mask().astype(float), grid_res / env.res, order=0)
    cost_grid[obs > 0.5] = 1000

    neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1),
                 (-1, -1), (-1, 1), (1, -1), (1, 1)]
    df = [1, 1, 1, 1, 1.414, 1.414, 1.414, 1.414]

    def h(ax, ay):
        return math.sqrt((ax - gx)**2 + (ay - gy)**2) * cell

    open_set = [(h(sx, sy), 0, sx, sy)]
    came_from = {}
    g_score = {(sx, sy): 0}
    visited = set()

    while open_set:
        f, g, cx, cy = heapq.heappop(open_set)
        if (cx, cy) in visited:
            continue
        visited.add((cx, cy))
        if cx == gx and cy == gy:
            path = []
            node = (gx, gy)
            while node in came_from:
                path.append((node[0] * cell, node[1] * cell))
                node = came_from[node]
            path.append(start)
            path.reverse()
            return path
        for (dx, dy), d in zip(neighbors, df):
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < grid_res and 0 <= ny < grid_res and (nx, ny) not in visited:
                mc = cost_grid[ny, nx] * d * cell
                ng = g + mc
                if ng < g_score.get((nx, ny), float('inf')):
                    g_score[(nx, ny)] = ng
                    came_from[(nx, ny)] = (cx, cy)
                    heapq.heappush(open_set, (ng + h(nx, ny), ng, nx, ny))

    return [start, goal]


def plan_robot_paths(env: LunarEnvironment, allocation: Dict,
                     num_robots: int) -> List[List[Tuple[float, float]]]:
    """Plan obstacle-aware paths for each robot through allocated tasks."""
    selected = allocation['selected']
    task_pos = allocation['task_positions']
    robot_start = allocation['robot_positions']

    all_paths = []
    for a in range(num_robots):
        tasks_a = selected[a][1:]
        if not tasks_a:
            all_paths.append([robot_start[a]])
            continue

        waypoints = [robot_start[a]]
        for tid in tasks_a:
            waypoints.append(task_pos[tid])

        full_path = []
        for i in range(len(waypoints) - 1):
            segment = astar_on_env(env, waypoints[i], waypoints[i + 1], grid_res=150)
            if full_path and segment:
                segment = segment[1:]
            full_path.extend(segment)

        all_paths.append(full_path)

    return all_paths


# ════════════════════════════════════════════════════════════════════
#  Step 4: Animation with Science Zones
# ════════════════════════════════════════════════════════════════════

def build_animation(env: LunarEnvironment, allocation: Dict,
                    hltl_data: Dict,
                    robot_paths: List[List[Tuple[float, float]]],
                    output_path: str = 'figures/integrated_execution.gif',
                    n_frames: int = 250):
    """
    Nature-style dual-panel animation.

    Left: 100km x 100km lunar surface with science zones, obstacles,
          robot trajectories, task markers, charging stations.
    Right: Per-robot energy bars + task completion progress.
    """
    Na = len(robot_paths)
    task_pos = allocation['task_positions']
    task_names = allocation['task_names']
    selected = allocation['selected']
    cs = allocation['charging_stations']

    max_steps = max(len(p) for p in robot_paths) if robot_paths else 1
    SPEED = max(1, max_steps // n_frames)

    fig = plt.figure(figsize=(7.2, 4.0))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.6, 0.8, 0.8], wspace=0.35)
    ax_map = fig.add_subplot(gs[0])
    ax_energy = fig.add_subplot(gs[1])
    ax_progress = fig.add_subplot(gs[2])

    # ── Map background ──
    obs_mask = env.get_obstacle_mask().astype(float)
    cmap_bin = ListedColormap(['#E8E8F0', '#2D2D44'])
    ax_map.pcolormesh(env.X, env.Y, obs_mask, cmap=cmap_bin,
                      shading='auto', rasterized=True, vmin=0, vmax=1)

    # Crater outlines (large only)
    for c in env.craters:
        if c.rx > 0.5:
            verts = c.vertices(n=36)
            poly = MplPolygon(verts, closed=True, fill=False,
                              edgecolor='#999', linewidth=0.25, alpha=0.4)
            ax_map.add_patch(poly)

    # Science zones
    for zone in env.science_zones:
        color = ZONE_COLORS.get(zone.zone_type, '#666')
        circle = plt.Circle((zone.cx, zone.cy), zone.radius,
                             fill=True, facecolor=color, alpha=0.08,
                             edgecolor=color, lw=0.8, ls='--')
        ax_map.add_patch(circle)
        ax_map.annotate(zone.label.split('\n')[0], (zone.cx, zone.cy),
                        fontsize=4, ha='center', va='center',
                        color=color, fontweight='bold', alpha=0.7)

    # Task markers
    for i, name in enumerate(task_names):
        tx, ty = task_pos[i]
        ax_map.plot(tx, ty, 'o', color='#FFB300', markersize=2.5,
                    markeredgecolor='#E65100', markeredgewidth=0.3, zorder=4)

    # Charging stations
    for cx, cy in cs:
        ax_map.plot(cx, cy, 'D', color='#FFB300', markersize=4,
                    markeredgecolor='#E65100', markeredgewidth=0.4, zorder=5)

    ax_map.set_xlim(0, env.size)
    ax_map.set_ylim(0, env.size)
    ax_map.set_aspect('equal')
    ax_map.set_xlabel('X (km)', fontsize=7)
    ax_map.set_ylabel('Y (km)', fontsize=7)
    ax_map.set_title('Multi-robot execution on lunar surface', fontsize=8,
                     fontweight='bold', loc='left', pad=6)

    # Robot path lines
    trail_lines = []
    robot_dots = []
    for a in range(Na):
        color = ROBOT_COLORS[a % len(ROBOT_COLORS)]
        ln, = ax_map.plot([], [], '-', color=color, lw=0.5, alpha=0.4)
        trail_lines.append(ln)
        dot, = ax_map.plot([], [], ROBOT_MARKERS[a % len(ROBOT_MARKERS)],
                           color=color, markersize=4.5,
                           markeredgecolor='white', markeredgewidth=0.4, zorder=6)
        robot_dots.append(dot)

    # Legend
    legend_elements = []
    for a in range(Na):
        legend_elements.append(
            plt.Line2D([0], [0], marker=ROBOT_MARKERS[a % len(ROBOT_MARKERS)],
                       color='w', markerfacecolor=ROBOT_COLORS[a % len(ROBOT_COLORS)],
                       markersize=3.5, label=ROBOT_NAMES[a % len(ROBOT_NAMES)]))
    legend_elements.append(
        plt.Line2D([0], [0], marker='o', color='w', markerfacecolor='#FFB300',
                    markeredgecolor='#E65100', markersize=2.5, label='Task'))
    legend_elements.append(
        plt.Line2D([0], [0], marker='D', color='w', markerfacecolor='#FFB300',
                    markeredgecolor='#E65100', markersize=3.5, label='Charging'))
    ax_map.legend(handles=legend_elements, loc='upper right', fontsize=3.5,
                  framealpha=0.9, edgecolor='#CCCCCC', ncol=2)

    # ── Energy bars ──
    energy_budget = 200.0
    bar_x = np.arange(Na)
    bars = ax_energy.barh(bar_x, [energy_budget] * Na, height=0.6,
                          color=ROBOT_COLORS[:Na], edgecolor='white', linewidth=0.3)
    ax_energy.axvline(x=40, color='#E53935', linestyle='--', lw=0.8, alpha=0.7)
    ax_energy.set_yticks(bar_x)
    ax_energy.set_yticklabels([ROBOT_NAMES[i % len(ROBOT_NAMES)]
                                for i in range(Na)], fontsize=5)
    ax_energy.set_xlabel('Energy', fontsize=7)
    ax_energy.set_title('Energy', fontsize=8, fontweight='bold', loc='left', pad=6)
    ax_energy.set_xlim(0, energy_budget * 1.1)
    ax_energy.invert_yaxis()
    ax_energy.spines['top'].set_visible(False)
    ax_energy.spines['right'].set_visible(False)

    # ── Task progress ──
    total_tasks_per_robot = [max(len(selected[a]) - 1, 1) for a in range(Na)]
    progress_bars = ax_progress.barh(bar_x, [0] * Na, height=0.6,
                                     color=ROBOT_COLORS[:Na], edgecolor='white',
                                     linewidth=0.3, alpha=0.7)
    ax_progress.set_yticks(bar_x)
    ax_progress.set_yticklabels([''] * Na)
    ax_progress.set_xlabel('Tasks done', fontsize=7)
    ax_progress.set_title('Progress', fontsize=8, fontweight='bold', loc='left', pad=6)
    ax_progress.set_xlim(0, max(total_tasks_per_robot) + 0.5)
    ax_progress.invert_yaxis()
    ax_progress.spines['top'].set_visible(False)
    ax_progress.spines['right'].set_visible(False)

    title_text = fig.suptitle(
        'H-LTLf + Energy-Aware DTTA: Cyclic Lunar Exploration',
        fontsize=9, fontweight='bold', y=0.99)

    # ── Update function ──
    def update(frame):
        step = min(frame * SPEED, max_steps - 1)

        for a in range(Na):
            path = robot_paths[a]
            if not path:
                continue
            idx = min(step, len(path) - 1)

            # Trail
            if idx > 0:
                trail_x = [p[0] for p in path[:idx + 1]]
                trail_y = [p[1] for p in path[:idx + 1]]
                trail_lines[a].set_data(trail_x, trail_y)

            # Current position
            robot_dots[a].set_data([path[idx][0]], [path[idx][1]])

            # Energy
            progress = idx / max(len(path) - 1, 1)
            energy = energy_budget * (1 - 0.75 * progress)
            bars[a].set_width(energy)
            if energy < 40:
                bars[a].set_facecolor('#E53935')
            else:
                bars[a].set_facecolor(ROBOT_COLORS[a % len(ROBOT_COLORS)])

            # Task progress
            n_tasks = len(selected[a]) - 1
            if n_tasks > 0:
                tasks_done = min(int(progress * n_tasks), n_tasks)
            else:
                tasks_done = 0
            progress_bars[a].set_width(tasks_done)

        return trail_lines + robot_dots + list(bars) + list(progress_bars) + [title_text]

    total_frames = min(n_frames, max_steps // SPEED + 1)
    anim = FuncAnimation(fig, update, frames=total_frames,
                         interval=60, blit=False)

    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    anim.save(output_path, writer=PillowWriter(fps=15))
    print(f"Saved: {output_path} ({total_frames} frames)")

    snapshot_path = output_path.replace('.gif', '_snapshot.png')
    update(total_frames - 1)
    fig.savefig(snapshot_path, dpi=300, bbox_inches='tight')
    print(f"Saved: {snapshot_path}")

    plt.close(fig)
    return anim


# ════════════════════════════════════════════════════════════════════
#  Main
# ════════════════════════════════════════════════════════════════════

def main():
    print("=" * 60)
    print("Integrated: H-LTL + DTTA + Dense Obstacle Path Planning")
    print("Shackleton-Aitken Corridor — Cyclic Monitoring Mission")
    print("=" * 60)

    # Step 1: Dense lunar environment
    print("\n[Step 1] Generating dense lunar environment...")
    env = LunarEnvironment(size_km=100.0, resolution=500, seed=42)
    env.generate()
    print(f"  Craters: {len(env.craters)}")
    print(f"  Boulders: {len(env.boulders)}")
    print(f"  Ridges: {len(env.ridges)}")
    print(f"  Rilles: {len(env.rilles)}")
    print(f"  Science zones: {len(env.science_zones)}")
    print(f"  Charging stations: {len(env.charging_stations)}")

    # Step 2: H-LTL with cyclic monitoring
    print("\n[Step 2] Building H-LTL mission (cyclic monitoring)...")
    hltl_data = build_hltl_tasks()
    print(f"  Leaf tasks: {len(hltl_data['task_names'])}")
    print(f"  Precedence edges: {len(hltl_data['precedence_edges'])}")
    print(f"  Cyclic patrol zones: {hltl_data['cyclic_zones']}")

    # Step 3: DTTA allocation
    print("\n[Step 3] Running energy-aware DTTA...")
    num_robots = 6
    allocation = run_dtta_allocation(hltl_data, env, num_robots=num_robots)
    print(f"  Total value: {allocation['total_value']:.4f}")
    print(f"  Consensus steps: {allocation['consensus_steps']}")

    for a in range(num_robots):
        tasks_a = allocation['selected'][a][1:]
        labels = [hltl_data['task_names'][t] for t in tasks_a]
        print(f"  {ROBOT_NAMES[a]}: {len(tasks_a)} tasks -> {labels[:4]}...")

    # Step 4: Path planning
    print("\n[Step 4] Planning obstacle-aware paths (A*)...")
    robot_paths = plan_robot_paths(env, allocation, num_robots)
    for a in range(num_robots):
        print(f"  {ROBOT_NAMES[a]}: {len(robot_paths[a])} waypoints")

    # Step 5: Animation
    print("\n[Step 5] Building animation...")
    build_animation(env, allocation, hltl_data, robot_paths,
                    output_path='figures/integrated_execution.gif',
                    n_frames=250)

    # Save environment figure
    print("\n[Step 6] Saving environment figure...")
    from lunar_environment import plot_lunar_environment
    plot_lunar_environment(env, 'figures/lunar_environment.png')

    print("\nDone.")


if __name__ == '__main__':
    main()
