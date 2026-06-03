# -*- coding: utf-8 -*-
"""
Nature-style Animation: H-LTLf + Energy-Aware DTTA Execution Trace.

Generates a two-panel animation showing:
  Left  — Robot paths, task execution, charging station visits on lunar workspace
  Right — Per-robot energy bar chart with threshold line

Uses LunarMissionSpec from hltl_specification.py for realistic task definitions.
"""

import os
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import matplotlib.animation as animation
from matplotlib.lines import Line2D

from config import ExperimentConfig, ScenarioConfig, EnergyConfig, DTTAConfig
from automaton_filter import AutomatonFilter
from energy_manager import EnergyManager
from energy_aware_dtta import EnergyAwareDTTA
from hltl_specification import LunarMissionSpec


# ── Nature Journal Style ──────────────────────────────────────────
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
    'legend.fontsize': 6,
    'legend.framealpha': 0.85,
    'legend.edgecolor': '#CCCCCC',
    'figure.dpi': 150,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
    'savefig.pad_inches': 0.05,
})

# Nature-style muted palette
ROBOT_COLORS = ['#2166AC', '#B2182B', '#1B7837', '#E08214',
                '#7B3294', '#0088B0', '#D6604D', '#5AAE61']
TASK_COLOR = '#999999'
TASK_DONE_COLOR = '#2166AC'
CHARGE_COLOR = '#F4A460'
STATION_COLOR = '#CD5C5C'
BG_COLOR = '#FAFAFA'


# ── H-LTL Based Scenario ─────────────────────────────────────────

# Meaningful spatial layout for lunar exploration (100km x 100km)
LUNAR_REGIONS = {
    'crater_A':    (18, 75),
    'crater_B':    (75, 82),
    'crater_C':    (50, 90),
    'sample_site': (55, 25),
    'base_site':   (50, 50),
    'lander_zone': (25, 45),
    'sensor_field':(80, 40),
    'relay_point': (35, 65),
}


def build_hltl_scenario(num_robots=4, seed=42):
    """
    Build a scenario from H-LTL specification.

    Extracts leaf tasks, precedence constraints, and decomposition sets
    from the LunarMissionSpec, then assigns spatial positions.
    """
    rng = np.random.RandomState(seed)
    spec = LunarMissionSpec()
    spec.define_mission()

    # Get leaf tasks from hierarchy
    leaf_tasks = spec.task_hierarchy.get_leaf_tasks()

    # Filter: keep only meaningful L2 tasks (skip monitoring_phase leaf)
    tasks = [t for t in leaf_tasks if t.level == 2]

    # Assign positions from LUNAR_REGIONS
    task_positions = []
    task_names = []
    task_values = []
    task_agents = []
    region_keys = list(LUNAR_REGIONS.keys())

    for i, t in enumerate(tasks):
        # Match task to region by name or assign cyclically
        pos = None
        for rname, rpos in LUNAR_REGIONS.items():
            if rname.split('_')[0] in t.name.lower():
                pos = (rpos[0] + rng.uniform(-3, 3),
                       rpos[1] + rng.uniform(-3, 3))
                break
        if pos is None:
            rk = region_keys[i % len(region_keys)]
            pos = (LUNAR_REGIONS[rk][0] + rng.uniform(-5, 5),
                   LUNAR_REGIONS[rk][1] + rng.uniform(-5, 5))

        task_positions.append(pos)
        task_names.append(t.name)
        task_values.append(max(0.5, t.duration_est / 10000.0))
        task_agents.append(t.agent_types[0] if t.agent_types else 'rover')

    Nt = len(tasks)

    # Build precedence edges from hierarchy DAG
    dag = spec.task_hierarchy.to_dag()
    precedence = np.zeros((Nt, Nt), dtype=int)
    name_to_idx = {name: i for i, name in enumerate(task_names)}
    for src, dst in dag.edges():
        if src in name_to_idx and dst in name_to_idx:
            precedence[name_to_idx[src]][name_to_idx[dst]] = 1

    # Add phase-level sequential constraints
    phase_order = [
        ('approach_crater_A', 'excavate_regolith'),
        ('approach_crater_A', 'clear_terrain'),
        ('scan_crater_A', 'excavate_regolith'),
        ('transmit_data_A', 'navigate_to_site'),
        ('navigate_to_site', 'clear_terrain'),
        ('transport_to_lander', 'clear_terrain'),
    ]
    for src_name, dst_name in phase_order:
        if src_name in name_to_idx and dst_name in name_to_idx:
            precedence[name_to_idx[src_name]][name_to_idx[dst_name]] = 1

    # Decomposition sets (handoff points)
    decomp_map = {}
    for i, name in enumerate(task_names):
        if any(kw in name for kw in ['transmit', 'relay', 'transport', 'deliver']):
            decomp_map[i] = {f'q_{name}_pre', f'q_{name}_post'}

    # Robot positions (near base)
    robot_positions = [
        (48 + rng.uniform(-5, 5), 48 + rng.uniform(-5, 5))
        for _ in range(num_robots)
    ]

    # Charging stations
    charging_stations = [(15, 15), (85, 15)]

    return {
        'Nt': Nt,
        'Na': num_robots,
        'task_names': task_names,
        'task_positions': task_positions,
        'task_values': task_values,
        'task_agents': task_agents,
        'precedence': precedence,
        'decomp_map': decomp_map,
        'robot_positions': robot_positions,
        'charging_stations': charging_stations,
    }


def run_and_collect(config):
    """Run energy-aware DTTA on H-LTL scenario and collect execution data."""
    Na = config.scenario.num_robots

    scenario = build_hltl_scenario(num_robots=Na, seed=config.seed)
    Nt = scenario['Nt']

    # Build DTTA inputs
    V = scenario['task_values']
    task_pos = scenario['task_positions']
    robot_pos = scenario['robot_positions']
    Dist_mat = [[0.0] * Nt for _ in range(Nt)]
    for i in range(Nt):
        for j in range(Nt):
            dx = task_pos[i][0] - task_pos[j][0]
            dy = task_pos[i][1] - task_pos[j][1]
            Dist_mat[i][j] = np.sqrt(dx**2 + dy**2)

    M = [[0.0] * Nt for _ in range(Na)]
    for a in range(Na):
        for j in range(Nt):
            dx = robot_pos[a][0] - task_pos[j][0]
            dy = robot_pos[a][1] - task_pos[j][1]
            M[a][j] = np.exp(-np.sqrt(dx**2 + dy**2) / 10.0)

    am = AutomatonFilter(precedence=scenario['precedence'],
                         decomp_map=scenario['decomp_map'])
    em = EnergyManager(
        energy_budget=config.energy.energy_budget,
        energy_threshold=config.energy.energy_threshold,
        energy_per_dist=config.energy.energy_per_dist,
        charging_stations=scenario['charging_stations'],
        robot_positions=robot_pos,
    )
    ea = EnergyAwareDTTA(
        V=V, M=M, Dist_mat=Dist_mat,
        d_0=config.scenario.d_0,
        precedence=scenario['precedence'],
        energy_manager=em,
        automaton_filter=am,
        eps=config.dtta.eps,
    )
    ea.set_task_positions(task_pos)
    result = ea.run(list(range(Na)), list(range(Nt)))

    return {
        'result': result,
        'scenario': scenario,
        'config': config,
    }


# ── Frame Builder ─────────────────────────────────────────────────

def build_frames(collected):
    """Build animation frames with smooth interpolation."""
    scenario = collected['scenario']
    result = collected['result']
    Na = scenario['Na']
    budget = collected['config'].energy.energy_budget

    robot_positions = scenario['robot_positions']
    task_positions = scenario['task_positions']
    charging_stations = scenario['charging_stations']
    robot_paths = result['robot_paths']

    SPEED = 1.2  # units per frame

    # Build per-robot timeline
    timelines = []
    for a in range(Na):
        tl = [('start', -1, robot_positions[a], budget)]
        for step in robot_paths[a]:
            tl.append(step)
        timelines.append(tl)

    def dist(p1, p2):
        return np.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)

    # Frame-by-frame simulation
    all_frames = []
    completed_tasks = set()
    robot_frame_idx = [0] * Na
    robot_pos = [list(robot_positions[a]) for a in range(Na)]
    robot_energy = [budget] * Na
    robot_travel_progress = [0.0] * Na
    robot_next_wp = [1 if len(timelines[a]) > 1 else 0 for a in range(Na)]
    robot_done = [len(timelines[a]) <= 1 for a in range(Na)]

    frame_num = 0
    while frame_num < 2000:
        fd = {
            'robot_pos': [],
            'robot_energy': [],
            'completed': set(completed_tasks),
            'charging': [],
            'events': [],
        }

        any_moving = False
        for a in range(Na):
            if robot_done[a]:
                fd['robot_pos'].append(robot_pos[a])
                fd['robot_energy'].append(robot_energy[a])
                continue

            tl = timelines[a]
            cur_idx = robot_frame_idx[a]
            next_idx = robot_next_wp[a]

            if next_idx >= len(tl):
                robot_done[a] = True
                fd['robot_pos'].append(robot_pos[a])
                fd['robot_energy'].append(robot_energy[a])
                continue

            any_moving = True
            cur_pos = tl[cur_idx][2]
            next_step = tl[next_idx]
            next_pos = next_step[2]
            d = dist(cur_pos, next_pos)

            if d < 0.01:
                robot_pos[a] = list(next_pos)
                if next_step[0] == 'execute':
                    completed_tasks.add(next_step[1])
                    robot_energy[a] = next_step[3]
                    fd['events'].append(('execute', a, next_step[1]))
                elif next_step[0] == 'charge':
                    robot_energy[a] = next_step[3]
                    fd['events'].append(('charge', a, next_step[1]))
                    fd['charging'].append(a)
                robot_frame_idx[a] = next_idx
                robot_next_wp[a] = next_idx + 1
                if next_idx + 1 >= len(tl):
                    robot_done[a] = True
            else:
                t = min(1.0, robot_travel_progress[a] + SPEED / d)
                robot_travel_progress[a] = t
                new_x = cur_pos[0] + t * (next_pos[0] - cur_pos[0])
                new_y = cur_pos[1] + t * (next_pos[1] - cur_pos[1])
                robot_pos[a] = [new_x, new_y]

                if next_step[0] == 'charge':
                    robot_energy[a] = robot_energy[a]
                else:
                    e_start = tl[cur_idx][3] if cur_idx > 0 else budget
                    e_end = next_step[3]
                    robot_energy[a] = e_start + t * (e_end - e_start)

                if t >= 1.0:
                    robot_pos[a] = list(next_pos)
                    robot_travel_progress[a] = 0.0
                    if next_step[0] == 'execute':
                        completed_tasks.add(next_step[1])
                        robot_energy[a] = next_step[3]
                        fd['events'].append(('execute', a, next_step[1]))
                    elif next_step[0] == 'charge':
                        robot_energy[a] = next_step[3]
                        fd['events'].append(('charge', a, next_step[1]))
                        fd['charging'].append(a)
                    robot_frame_idx[a] = next_idx
                    robot_next_wp[a] = next_idx + 1
                    if next_idx + 1 >= len(tl):
                        robot_done[a] = True

            fd['robot_pos'].append(list(robot_pos[a]))
            fd['robot_energy'].append(robot_energy[a])

        fd['completed'] = set(completed_tasks)
        all_frames.append(fd)
        frame_num += 1

        if not any_moving and all(robot_done[a] for a in range(Na)):
            for _ in range(40):
                all_frames.append(fd)
            break

    return all_frames


# ── Nature-Style Animation ────────────────────────────────────────

def animate_execution(collected, output_dir='figures', fps=15):
    """Generate Nature-style animation."""
    os.makedirs(output_dir, exist_ok=True)

    scenario = collected['scenario']
    result = collected['result']
    Na = scenario['Na']
    Nt = scenario['Nt']
    budget = collected['config'].energy.energy_budget

    task_pos = scenario['task_positions']
    task_names = scenario['task_names']
    stations = scenario['charging_stations']
    robot_init = scenario['robot_positions']
    precedence = scenario['precedence']

    all_frames = build_frames(collected)
    n_frames = len(all_frames)
    print(f"Total frames: {n_frames}")

    # ── Figure: Nature single-column width (183mm ≈ 7.2in) ──
    fig = plt.figure(figsize=(7.2, 3.3))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.4, 1], wspace=0.32)

    ax_map = fig.add_subplot(gs[0])
    ax_energy = fig.add_subplot(gs[1])

    # ── Map panel ──
    ax_map.set_xlim(-3, 103)
    ax_map.set_ylim(-3, 103)
    ax_map.set_aspect('equal')
    ax_map.set_xlabel('X (km)', fontsize=7)
    ax_map.set_ylabel('Y (km)', fontsize=7)
    ax_map.set_title('(a) Multi-robot task execution', fontsize=8,
                     fontweight='bold', loc='left', pad=6)

    # Precedence edges (thin light arrows)
    for i in range(Nt):
        for j in range(Nt):
            if precedence[i][j] == 1:
                ax_map.annotate(
                    '', xy=task_pos[j], xytext=task_pos[i],
                    arrowprops=dict(arrowstyle='->', color='#D0D0D0',
                                    lw=0.4, connectionstyle='arc3,rad=0.08'))

    # Task markers (hollow circles, Nature style)
    task_markers = []
    task_labels = []
    for t in range(Nt):
        m, = ax_map.plot(task_pos[t][0], task_pos[t][1], 'o',
                         color='white', markersize=5, markeredgecolor=TASK_COLOR,
                         markeredgewidth=0.5, zorder=2)
        # Abbreviated label
        short_name = task_names[t][:12].replace('_', ' ')
        lbl = ax_map.text(task_pos[t][0] + 1.2, task_pos[t][1] + 1.2,
                          short_name, fontsize=4.5, color='#777777',
                          ha='left', va='bottom')
        task_markers.append(m)
        task_labels.append(lbl)

    # Charging stations (diamond markers)
    for sx, sy in stations:
        ax_map.plot(sx, sy, 'D', color=CHARGE_COLOR, markersize=5,
                    markeredgecolor='#8B4513', markeredgewidth=0.4, zorder=2)
        ax_map.text(sx + 1.2, sy + 1.2, 'CS', fontsize=5,
                    color='#8B4513', fontweight='bold')

    # Robot markers
    robot_dots = []
    robot_trails = []
    trail_x = [[] for _ in range(Na)]
    trail_y = [[] for _ in range(Na)]
    for a in range(Na):
        color = ROBOT_COLORS[a % len(ROBOT_COLORS)]
        trail, = ax_map.plot([], [], '-', color=color, lw=0.6, alpha=0.35)
        dot, = ax_map.plot(robot_init[a][0], robot_init[a][1], 's',
                           color=color, markersize=4.5,
                           markeredgecolor='white', markeredgewidth=0.3, zorder=3)
        robot_dots.append(dot)
        robot_trails.append(trail)
        trail_x[a].append(robot_init[a][0])
        trail_y[a].append(robot_init[a][1])

    # Robot labels
    robot_labels = []
    for a in range(Na):
        lbl = ax_map.text(robot_init[a][0] + 1.5, robot_init[a][1] - 2.5,
                          f'R{a}', fontsize=5, color=ROBOT_COLORS[a % len(ROBOT_COLORS)],
                          fontweight='bold')
        robot_labels.append(lbl)

    # Legend (compact)
    legend_elements = [
        Line2D([0], [0], marker='s', color='w', markerfacecolor=ROBOT_COLORS[0],
               markersize=4, label='Robot'),
        Line2D([0], [0], marker='o', color='w', markerfacecolor='white',
               markeredgecolor=TASK_COLOR, markersize=4, label='Task'),
        Line2D([0], [0], marker='o', color='w', markerfacecolor=TASK_DONE_COLOR,
               markersize=4, label='Completed'),
        Line2D([0], [0], marker='D', color='w', markerfacecolor=CHARGE_COLOR,
               markersize=4, label='Station'),
    ]
    ax_map.legend(handles=legend_elements, loc='upper right', fontsize=5,
                  framealpha=0.9, edgecolor='#CCCCCC', handlelength=1.2)

    # ── Energy panel ──
    ax_energy.set_ylim(0, budget * 1.12)
    ax_energy.set_xlabel('Robot', fontsize=7)
    ax_energy.set_ylabel('Remaining energy', fontsize=7)
    ax_energy.set_title('(b) Robot energy levels', fontsize=8,
                        fontweight='bold', loc='left', pad=6)
    ax_energy.set_xticks(range(Na))
    ax_energy.set_xticklabels([f'R{i}' for i in range(Na)])

    bar_x = np.arange(Na)
    bar_colors = [ROBOT_COLORS[a % len(ROBOT_COLORS)] for a in range(Na)]
    energy_bars = ax_energy.bar(bar_x, [budget] * Na, color=bar_colors,
                                edgecolor='white', linewidth=0.3, width=0.6)

    # Threshold line
    threshold = collected['config'].energy.energy_threshold
    ax_energy.axhline(y=threshold, color='#B2182B', ls='--', lw=0.5, alpha=0.7)
    ax_energy.text(Na - 0.5, threshold + 3, 'Threshold', fontsize=5,
                   color='#B2182B', ha='right')

    # Annotations
    frame_text = ax_map.text(0.02, 0.02, '', transform=ax_map.transAxes,
                             fontsize=5, color='#999999')
    event_text = ax_map.text(0.02, 0.98, '', transform=ax_map.transAxes,
                             fontsize=5, va='top', color='#555555',
                             bbox=dict(boxstyle='round,pad=0.2', facecolor='white',
                                       alpha=0.9, edgecolor='#DDDDDD', linewidth=0.3))

    fig.suptitle('H-LTLf + Energy-Aware DTTA — Execution Trace',
                 fontsize=9, fontweight='bold', y=0.99)

    # ── Animation update ──
    recent_events = []

    def update(frame_idx):
        fd = all_frames[frame_idx]

        for a in range(Na):
            pos = fd['robot_pos'][a]
            robot_dots[a].set_data([pos[0]], [pos[1]])
            trail_x[a].append(pos[0])
            trail_y[a].append(pos[1])
            robot_trails[a].set_data(trail_x[a], trail_y[a])
            robot_labels[a].set_position((pos[0] + 1.5, pos[1] - 2.5))

        # Completed tasks
        for t in fd['completed']:
            task_markers[t].set_color(TASK_DONE_COLOR)
            task_markers[t].set_markeredgecolor('#1A5276')

        # Energy bars
        for a in range(Na):
            energy_bars[a].set_height(fd['robot_energy'][a])

        # Event log
        for ev in fd['events']:
            etype, rid, tid = ev
            if etype == 'execute':
                short = task_names[tid][:10].replace('_', ' ')
                recent_events.append(f'R{rid} -> {short}')
            elif etype == 'charge':
                recent_events.append(f'R{rid} [CHG]')
        display = recent_events[-4:]
        event_text.set_text('\n'.join(display))

        frame_text.set_text(f'Frame {frame_idx + 1}/{n_frames}')

        return robot_dots + robot_trails + list(energy_bars) + [frame_text, event_text]

    ani = animation.FuncAnimation(fig, update, frames=n_frames,
                                  interval=100, blit=False, repeat=False)

    # Save outputs
    gif_path = os.path.join(output_dir, 'execution_trace.gif')
    png_path = os.path.join(output_dir, 'execution_snapshot.png')

    try:
        ani.save(gif_path, writer='pillow', fps=fps, dpi=150)
        print(f"Saved: {gif_path}")
    except Exception as e:
        print(f"GIF save failed: {e}")

    # Final frame as PNG
    update(n_frames - 1)
    fig.savefig(png_path, dpi=300, bbox_inches='tight')
    print(f"Saved: {png_path}")

    plt.close(fig)
    return n_frames


# ── Main ──────────────────────────────────────────────────────────

if __name__ == '__main__':
    config = ExperimentConfig(
        scenario=ScenarioConfig(num_robots=4, num_tasks=10,
                                workspace_size=100.0, d_0=10.0),
        energy=EnergyConfig(energy_budget=200.0, energy_threshold=40.0,
                            energy_per_dist=1.0, num_charging_stations=2),
        dtta=DTTAConfig(eps=0.1, monotonicity=1),
        seed=42,
    )

    print("Building H-LTL scenario...")
    collected = run_and_collect(config)

    print(f"Tasks: {len(collected['scenario']['task_names'])}")
    print(f"Robots: {collected['scenario']['Na']}")
    print(f"Total value: {collected['result']['total_value']:.4f}")
    print(f"Charging events: {collected['result']['num_charging_visits']}")

    print("\nGenerating animation...")
    n = animate_execution(collected, output_dir='figures', fps=15)
    print(f"Done. {n} frames generated.")
