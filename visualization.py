# -*- coding: utf-8 -*-
"""
Visualization for Energy-Aware DTTA Results.

Generates Nature-style figures showing:
  A) Total Task Value Retained (%) vs Number of Robots
  B) Energy Violations vs Number of Robots
  C) Temporally Invalid Allocations (bar chart)
  D) Charging Events vs Number of Robots
"""

import os
import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt


# Nature journal style
plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Arial', 'Helvetica', 'DejaVu Sans']
plt.rcParams['svg.fonttype'] = 'none'
plt.rcParams['pdf.fonttype'] = 42
plt.rcParams['font.size'] = 8
plt.rcParams['axes.spines.right'] = False
plt.rcParams['axes.spines.top'] = False
plt.rcParams['axes.linewidth'] = 0.8
plt.rcParams['legend.frameon'] = False
plt.rcParams['xtick.major.width'] = 0.6
plt.rcParams['ytick.major.width'] = 0.6
plt.rcParams['xtick.major.size'] = 3
plt.rcParams['ytick.major.size'] = 3


# Color palette
COLORS = {
    'baseline': '#484878',
    'ours': '#2E9E44',
    'posthoc': '#7884B4',
    'automaton': '#E4CCD8',
    'charging': '#E53935',
    'neutral': '#A8A8A8',
}


def add_panel_label(ax, label, x=-0.06, y=1.02):
    """Place a Nature-style panel label."""
    ax.text(x, y, label, transform=ax.transAxes, fontsize=10,
            fontweight='bold', color='black', ha='left', va='bottom')


def plot_preliminary_results(results: dict, output_dir: str = 'figures'):
    """
    Generate the 1x3 preliminary results figure.

    Args:
        results: Dictionary with keys:
            robots: array of robot counts
            baseline_value: baseline DTTA task value (%)
            our_value: energy-aware DTTA task value (%)
            baseline_violations: baseline energy violations
            our_violations: energy-aware energy violations (should be 0)
            scenario_labels: labels for bar chart
            posthoc_invalid: post-hoc correction invalid allocations (%)
            automaton_invalid: automaton filter invalid allocations (%)
        output_dir: Directory to save figures.
    """
    os.makedirs(output_dir, exist_ok=True)

    robots = results['robots']

    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.6))

    # Panel A: Total Task Value Retained
    ax_a = axes[0]
    ax_a.plot(robots, results['baseline_value'], color=COLORS['baseline'],
              lw=1.5, marker='o', markersize=4, label='Baseline DTTA', zorder=3)
    ax_a.plot(robots, results['our_value'], color=COLORS['ours'],
              lw=1.5, marker='s', markersize=4, label='Energy-aware DTTA (Ours)', zorder=3)
    ax_a.axhline(y=85, color=COLORS['neutral'], ls='--', lw=0.6, alpha=0.7)
    ax_a.text(robots[-1], 85.8, '85%', fontsize=6, color=COLORS['neutral'],
              ha='right', va='bottom')
    ax_a.set_xlabel('Number of Robots')
    ax_a.set_ylabel('Task Value Retained (%)')
    ax_a.set_ylim([80, 103])
    ax_a.set_xticks(robots[::2])
    ax_a.legend(fontsize=6, loc='lower left', handlelength=1.5)
    add_panel_label(ax_a, 'a')

    # Panel B: Energy Violations
    ax_b = axes[1]
    ax_b.plot(robots, results['baseline_violations'], color=COLORS['baseline'],
              lw=1.5, marker='o', markersize=4, label='Baseline DTTA', zorder=3)
    ax_b.plot(robots, results['our_violations'], color=COLORS['ours'],
              lw=1.5, marker='s', markersize=4, label='Energy-aware DTTA (Ours)', zorder=3)
    ax_b.set_xlabel('Number of Robots')
    ax_b.set_ylabel('Energy Violations')
    ax_b.set_ylim([-1, max(results['baseline_violations']) + 5])
    ax_b.set_xticks(robots[::2])
    ax_b.legend(fontsize=6, loc='upper left', handlelength=1.5)
    add_panel_label(ax_b, 'b')

    # Panel C: Temporally Invalid Allocations
    ax_c = axes[2]
    scenario_labels = results['scenario_labels']
    x_bar = np.arange(len(scenario_labels))
    bar_width = 0.35

    ax_c.bar(x_bar - bar_width/2, results['posthoc_invalid'], bar_width,
             color=COLORS['posthoc'], edgecolor='black', linewidth=0.6,
             label='Post-hoc Correction')
    ax_c.bar(x_bar + bar_width/2, results['automaton_invalid'], bar_width,
             color=COLORS['ours'], edgecolor='black', linewidth=0.6,
             label='Automaton Filter (Ours)')

    ax_c.set_xlabel('Scenario Scale')
    ax_c.set_ylabel('Invalid Allocations (%)')
    ax_c.set_xticks(x_bar)
    ax_c.set_xticklabels(scenario_labels)
    ax_c.set_ylim([0, max(results['posthoc_invalid']) + 10])
    ax_c.legend(fontsize=6, loc='upper left', handlelength=1.5)

    # Annotate reduction percentages
    for i in range(len(scenario_labels)):
        reduction = (results['posthoc_invalid'][i] - results['automaton_invalid'][i]) / \
                    results['posthoc_invalid'][i] * 100
        mid_y = max(results['posthoc_invalid'][i], results['automaton_invalid'][i]) + 3
        ax_c.text(x_bar[i], mid_y, f'-{reduction:.0f}%', ha='center', va='bottom',
                  fontsize=6, color=COLORS['ours'], fontweight='bold')

    add_panel_label(ax_c, 'c')

    fig.tight_layout(pad=1.0)

    # Save
    base = os.path.join(output_dir, 'preliminary_results')
    fig.savefig(f'{base}.svg', bbox_inches='tight')
    fig.savefig(f'{base}.pdf', bbox_inches='tight')
    fig.savefig(f'{base}.png', dpi=600, bbox_inches='tight')
    plt.close(fig)

    print(f"Figures saved to {output_dir}/")


def plot_single_scenario(result: dict, scenario_config: dict,
                         output_dir: str = 'figures'):
    """
    Plot results for a single scenario run.

    Args:
        result: Output from EnergyAwareDTTA.run().
        scenario_config: Scenario configuration dict.
        output_dir: Directory to save figures.
    """
    os.makedirs(output_dir, exist_ok=True)

    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.0))

    # Panel A: Task allocation per robot
    ax_a = axes[0]
    selected = result['selected']
    robot_ids = list(range(len(selected)))
    task_counts = [len(s) - 1 for s in selected]  # exclude agent ID

    bars = ax_a.bar(robot_ids, task_counts, color=COLORS['ours'],
                    edgecolor='black', linewidth=0.6)
    ax_a.set_xlabel('Robot ID')
    ax_a.set_ylabel('Number of Tasks Allocated')
    ax_a.set_xticks(robot_ids)
    add_panel_label(ax_a, 'a')

    # Panel B: Energy consumption per robot
    ax_b = axes[1]
    if 'robot_paths' in result:
        energy_used = []
        budget = scenario_config.get('energy_budget', 200.0)
        for path in result['robot_paths']:
            if path:
                final_energy = path[-1][3] if len(path[-1]) > 3 else budget
                energy_used.append(budget - final_energy)
            else:
                energy_used.append(0)
    else:
        energy_used = [0] * len(robot_ids)

    ax_b.bar(robot_ids, energy_used, color=COLORS['baseline'],
             edgecolor='black', linewidth=0.6)
    ax_b.set_xlabel('Robot ID')
    ax_b.set_ylabel('Energy Consumed')
    ax_b.set_xticks(robot_ids)
    add_panel_label(ax_b, 'b')

    fig.tight_layout(pad=1.0)

    base = os.path.join(output_dir, 'single_scenario')
    fig.savefig(f'{base}.svg', bbox_inches='tight')
    fig.savefig(f'{base}.pdf', bbox_inches='tight')
    plt.close(fig)

    print(f"Single scenario figure saved to {output_dir}/")


def print_summary(result: dict):
    """Print a summary of the DTTA result."""
    print("\n" + "=" * 60)
    print("Energy-Aware DTTA Results Summary")
    print("=" * 60)
    print(f"  Total utility value:    {result['total_value']:.4f}")
    print(f"  Consensus rounds:       {result['consensus_steps']}")
    print(f"  Marginal gain evals:    {result['n_evs']}")
    print(f"  Runtime:                {result['dt']:.4f} s")
    print(f"  Charging events:        {result['num_charging_visits']}")
    print(f"  Energy consumed:        {result['energy_consumed']:.2f}")
    print(f"\n  Per-robot allocation:")
    for i, bundle in enumerate(result['selected']):
        tasks = bundle[1:]
        print(f"    Robot {i}: {len(tasks)} tasks {tasks}")
    print("=" * 60)
