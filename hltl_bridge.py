# -*- coding: utf-8 -*-
"""
Bridge: Real H-LTL Library → DTTA Input.

Loads the Hierarchical-LTL-STAP library (Xusheng Luo, IEEE T-RO 2025),
runs construct_task_network(), and converts the output to DTTA-compatible format.

Handles Python version compatibility by loading H-LTL modules individually
to avoid the dijkstra_on_the_fly.py type annotation issue (float | tuple
requires Python 3.10+).
"""

import os
import sys
import types
import importlib.util
import argparse
import numpy as np
import networkx as nx
from typing import List, Tuple, Dict, Set, Optional


def _load_hltl_library(hltl_base_path: str):
    """
    Load H-LTL modules individually, bypassing __init__.py to avoid
    Python 3.10+ type annotation issues in dijkstra_on_the_fly.py.

    Args:
        hltl_base_path: Path to Hierarchical-LTL-STAP directory.
    """
    pkg_dir = os.path.join(hltl_base_path, 'hierarchical_ltl_stap')

    # Create stub package to prevent __init__.py from executing
    if 'hierarchical_ltl_stap' not in sys.modules:
        pkg = types.ModuleType('hierarchical_ltl_stap')
        pkg.__path__ = [pkg_dir]
        pkg.__package__ = 'hierarchical_ltl_stap'
        sys.modules['hierarchical_ltl_stap'] = pkg

        # Load modules in dependency order
        modules = [
            'data_structure', 'util', 'buchi',
            'specification', 'workspace_supermarket', 'task_network'
        ]
        for mod_name in modules:
            full = f'hierarchical_ltl_stap.{mod_name}'
            if full not in sys.modules:
                spec = importlib.util.spec_from_file_location(
                    full, os.path.join(pkg_dir, f'{mod_name}.py'))
                mod = importlib.util.module_from_spec(spec)
                sys.modules[full] = mod
                setattr(pkg, mod_name, mod)
                spec.loader.exec_module(mod)

    from hierarchical_ltl_stap.specification import Specification
    from hierarchical_ltl_stap.task_network import construct_task_network
    from hierarchical_ltl_stap.workspace_supermarket import Workspace

    return Specification, construct_task_network, Workspace


def run_hltl_decomposition(hltl_base_path: str,
                           task_type: str = 'man',
                           case: int = 12,
                           num_robots: int = 4,
                           domain_file: str = None) -> Dict:
    """
    Run the H-LTLf task decomposition pipeline.

    Args:
        hltl_base_path: Path to Hierarchical-LTL-STAP directory.
        task_type: 'man' for manipulation, 'nav' for navigation.
        case: Specification case number (12-31).
        num_robots: Number of robots.
        domain_file: Path to domain JSON file.

    Returns:
        Dictionary with H-LTL output ready for DTTA conversion.
    """
    Specification, construct_task_network, Workspace = _load_hltl_library(hltl_base_path)

    # Build specification
    specs = Specification()
    specs.get_task_specification(task=task_type, case=case)
    hierarchy_graph = specs.build_hierarchy_graph(vis=False)
    leaf_specs = [n for n in hierarchy_graph.nodes()
                  if hierarchy_graph.out_degree(n) == 0]

    # Build workspace
    if domain_file is None:
        domain_file = os.path.join(hltl_base_path, 'domain', 'domain_default.json')

    # Patch nx.nx_agraph.write_dot to avoid pygraphviz dependency
    original_write_dot = nx.nx_agraph.write_dot
    original_load = Workspace.load_action_model
    nx.nx_agraph.write_dot = lambda *a, **kw: None
    Workspace.load_action_model = lambda self: None
    try:
        workspace = Workspace(domain_file, num_robots)

        # Construct task network
        args = argparse.Namespace(
            task=task_type, case=case, print_task=False, print_step=False,
            heuristics=False, heuristics_order=False, vis=False, dot=False
        )
        task_hierarchy, leaf_spec_order, leaf_spec_network, first_spec_candidates = \
            construct_task_network(specs, leaf_specs, workspace, args)
    finally:
        Workspace.load_action_model = original_load
        nx.nx_agraph.write_dot = original_write_dot

    return {
        'task_hierarchy': task_hierarchy,
        'leaf_spec_order': leaf_spec_order,
        'leaf_spec_network': leaf_spec_network,
        'first_spec_candidates': first_spec_candidates,
        'leaf_specs': leaf_specs,
        'workspace': workspace,
        'hierarchy_graph': hierarchy_graph,
    }


def hltl_to_dtta_input(hltl_output: Dict,
                        workspace_size: float = 100.0,
                        energy_budget: float = 200.0,
                        num_charging_stations: int = 2) -> Dict:
    """
    Convert H-LTL output to DTTA-compatible input format.

    Maps:
        leaf_spec_network.nodes → task IDs
        leaf_spec_network.edges → precedence matrix
        task_hierarchy[spec].decomp_sets → decomp_map
        task_hierarchy[spec].buchi_graph edges → task complexities
        workspace.regions → task positions
        workspace.type_robot_location → robot positions

    Args:
        hltl_output: Output from run_hltl_decomposition().
        workspace_size: Scaling factor for workspace (km).
        energy_budget: Per-robot energy budget.
        num_charging_stations: Number of charging stations.

    Returns:
        Dictionary with DTTA-compatible inputs.
    """
    leaf_spec_network = hltl_output['leaf_spec_network']
    task_hierarchy = hltl_output['task_hierarchy']
    workspace = hltl_output['workspace']

    # Task IDs from leaf spec network nodes
    task_ids = list(leaf_spec_network.nodes())
    Nt = len(task_ids)
    task_to_id = {t: i for i, t in enumerate(task_ids)}

    # Precedence matrix from leaf spec network edges
    precedence = np.zeros((Nt, Nt), dtype=int)
    for src, dst in leaf_spec_network.edges():
        if src in task_to_id and dst in task_to_id:
            precedence[task_to_id[src]][task_to_id[dst]] = 1

    # Task complexities from Büchi automaton edge counts
    task_complexities = {}
    for spec_name in task_ids:
        if spec_name in task_hierarchy:
            buchi = task_hierarchy[spec_name].buchi_graph
            task_complexities[spec_name] = buchi.number_of_edges()
        else:
            task_complexities[spec_name] = 10.0

    # Task positions from workspace regions
    # Each leaf spec corresponds to a workspace region (e.g., 'p100' → region)
    # Use center of region cells as task position
    task_positions = {}
    for spec_name in task_ids:
        if spec_name in workspace.regions:
            cells = workspace.regions[spec_name]
            cx = np.mean([c[0] for c in cells])
            cy = np.mean([c[1] for c in cells])
            task_positions[spec_name] = (cx, cy)
        else:
            # Fallback: hash-based position
            h = hash(spec_name) % 1000
            task_positions[spec_name] = (h % 50 + 10, h // 50 + 10)

    # Scale positions to workspace_size
    all_x = [p[0] for p in task_positions.values()]
    all_y = [p[1] for p in task_positions.values()]
    x_range = max(all_x) - min(all_x) if max(all_x) > min(all_x) else 1
    y_range = max(all_y) - min(all_y) if max(all_y) > min(all_y) else 1
    scale = workspace_size / max(x_range, y_range)

    # Normalize to [5, workspace_size - 5]
    x_min, y_min = min(all_x), min(all_y)
    task_positions_scaled = {}
    for tid, (x, y) in task_positions.items():
        nx_ = 5 + (x - x_min) * scale * 0.9
        ny_ = 5 + (y - y_min) * scale * 0.9
        task_positions_scaled[tid] = (nx_, ny_)
    task_positions = task_positions_scaled

    # Robot positions from workspace
    Na = len(workspace.type_robot_location)
    robot_positions = []
    for (rtype, rid) in sorted(workspace.type_robot_location.keys()):
        loc = workspace.type_robot_location[(rtype, rid)]
        # Scale to workspace
        rx = 5 + (loc[0] - x_min) * scale * 0.9
        ry = 5 + (loc[1] - y_min) * scale * 0.9
        robot_positions.append((rx, ry))

    # Charging stations
    station_positions = [
        (workspace_size * 0.2, workspace_size * 0.2),
        (workspace_size * 0.8, workspace_size * 0.8),
    ][:num_charging_stations]

    # Task values V (normalized to [0.6, 1.0])
    V_raw = [task_complexities.get(tid, 10.0) for tid in task_ids]
    v_min, v_max = min(V_raw), max(V_raw)
    if v_max > v_min:
        V = [0.6 + 0.4 * (v - v_min) / (v_max - v_min) for v in V_raw]
    else:
        V = [0.8] * Nt

    # Distance matrix
    task_pos_list = [task_positions[tid] for tid in task_ids]
    Dist_mat = [[0.0] * Nt for _ in range(Nt)]
    for i in range(Nt):
        for j in range(Nt):
            dx = task_pos_list[i][0] - task_pos_list[j][0]
            dy = task_pos_list[i][1] - task_pos_list[j][1]
            Dist_mat[i][j] = np.sqrt(dx**2 + dy**2)

    # Agent-task fitness matrix M
    M = [[0.0] * Nt for _ in range(Na)]
    for a in range(Na):
        for j in range(Nt):
            dx = robot_positions[a][0] - task_pos_list[j][0]
            dy = robot_positions[a][1] - task_pos_list[j][1]
            dist = np.sqrt(dx**2 + dy**2)
            M[a][j] = np.exp(-dist / 10.0)

    # Decomposition map from Büchi decomp_sets
    decomp_map = {}
    for spec_name in task_ids:
        if spec_name in task_hierarchy:
            ds = task_hierarchy[spec_name].decomp_sets
            if ds:
                decomp_map[task_to_id[spec_name]] = ds

    return {
        'Nt': Nt,
        'Na': Na,
        'V': V,
        'M': M,
        'Dist_mat': Dist_mat,
        'precedence': precedence,
        'decomp_map': decomp_map,
        'task_positions': task_pos_list,
        'robot_positions': robot_positions,
        'charging_stations': station_positions,
        'task_to_id': task_to_id,
        'task_ids': task_ids,
    }


def generate_lunar_hltl_scenario(num_robots: int = 4,
                                  num_tasks: int = 10,
                                  workspace_size: float = 100.0,
                                  num_charging_stations: int = 2,
                                  seed: int = 42) -> Dict:
    """
    Generate a lunar exploration scenario with H-LTL-style task decomposition.

    Creates a realistic task network with:
    - Hierarchical task structure (mission → phases → subtasks)
    - Precedence constraints from task dependencies
    - Büchi-style decomposition sets for handoff points
    - Spatial positions in a lunar workspace

    This serves as a fallback when the real H-LTL library is not available,
    but maintains the same output format as run_hltl_decomposition().

    Args:
        num_robots: Number of robots.
        num_tasks: Number of primitive subtasks.
        workspace_size: Side length of workspace (km).
        num_charging_stations: Number of charging stations.
        seed: Random seed.

    Returns:
        Dictionary compatible with hltl_to_dtta_input().
    """
    rng = np.random.RandomState(seed)

    # Generate task IDs (leaf specs)
    task_ids = [f"task_{i}" for i in range(num_tasks)]

    # Random positions
    positions = rng.uniform(5, workspace_size - 5, size=(num_tasks, 2))
    task_positions = {tid: (positions[i, 0], positions[i, 1])
                      for i, tid in enumerate(task_ids)}

    # Precedence edges (DAG)
    precedence_edges = []
    for i in range(num_tasks - 1):
        if rng.random() < 0.3:
            pred = task_ids[rng.randint(0, i + 1)]
            if pred != task_ids[i + 1]:
                precedence_edges.append((pred, task_ids[i + 1]))

    # Ensure connectivity
    for i in range(1, num_tasks):
        has_pred = any(dst == task_ids[i] for _, dst in precedence_edges)
        has_succ = any(src == task_ids[i] for src, _ in precedence_edges)
        if not has_pred and not has_succ and i > 0:
            precedence_edges.append((task_ids[i - 1], task_ids[i]))

    # Build leaf_spec_network
    leaf_spec_network = nx.DiGraph()
    leaf_spec_network.add_nodes_from(task_ids)
    for src, dst in precedence_edges:
        leaf_spec_network.add_edge(src, dst)

    # Task complexities (Büchi edge counts)
    task_complexities = {tid: rng.uniform(5, 30) for tid in task_ids}

    # Decomposition sets
    decomp_sets = {}
    for tid in task_ids:
        if rng.random() < 0.4:
            decomp_sets[tid] = {f"q_{tid}_{k}" for k in range(rng.randint(1, 4))}

    # Build task_hierarchy mock
    task_hierarchy = {}
    for tid in task_ids:
        n_nodes = int(task_complexities[tid]) + 2
        n_edges = int(task_complexities[tid])
        mock_buchi = nx.DiGraph()
        mock_buchi.add_nodes_from(range(n_nodes))
        mock_buchi.add_edges_from([(i, (i + 1) % n_nodes) for i in range(n_edges)])

        from collections import namedtuple
        Hierarchy = namedtuple('Hierarchy', ['level', 'phi', 'buchi_graph',
                                              'decomp_sets', 'hass_graph', 'element2edge'])
        task_hierarchy[tid] = Hierarchy(
            level=2,
            phi=f"<> {tid}",
            buchi_graph=mock_buchi,
            decomp_sets=decomp_sets.get(tid, set()),
            hass_graph=None,
            element2edge=None
        )

    # First spec candidates
    first_spec_candidates = [tid for tid in task_ids
                             if leaf_spec_network.in_degree(tid) == 0]

    # Robot positions
    robot_positions = [
        (workspace_size / 2 + rng.uniform(-10, 10),
         workspace_size / 2 + rng.uniform(-10, 10))
        for _ in range(num_robots)
    ]

    # Create mock workspace
    class MockWorkspace:
        def __init__(self, regions, robot_locs):
            self.regions = regions
            self.type_robot_location = robot_locs

    regions = {}
    for i, tid in enumerate(task_ids):
        cx, cy = task_positions[tid]
        cells = [(int(cx) + dx, int(cy) + dy) for dx in range(2) for dy in range(2)]
        regions[tid] = cells

    robot_locs = {}
    for a in range(num_robots):
        robot_locs[(1, a)] = (int(robot_positions[a][0]), int(robot_positions[a][1]))

    workspace = MockWorkspace(regions, robot_locs)

    return {
        'task_hierarchy': task_hierarchy,
        'leaf_spec_order': {tid: set(task_ids) - {tid} for tid in task_ids},
        'leaf_spec_network': leaf_spec_network,
        'first_spec_candidates': first_spec_candidates,
        'leaf_specs': task_ids,
        'workspace': workspace,
        'hierarchy_graph': None,
    }
