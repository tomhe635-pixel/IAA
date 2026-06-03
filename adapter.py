# -*- coding: utf-8 -*-
"""
Adapter: H-LTL Output → DTTA Input.

Converts the task network (DAG with precedence constraints) produced by the
H-LTLf decomposition into the flat integer-list format consumed by DTTA.

Key conversions:
    - leaf_spec_network (nx.DiGraph) → precedence matrix (np.ndarray)
    - task_hierarchy (Büchi automata) → task values V
    - workspace regions → task positions and distance matrix
    - robot positions → agent-task fitness matrix M
    - charging station locations
"""

import numpy as np
from typing import List, Tuple, Dict, Set, Optional


class HLTLtoDTTAAdapter:
    """
    Converts H-LTLf task decomposition output to DTTA input format.
    """

    def __init__(self, num_robots: int, workspace_size: float = 100.0):
        """
        Args:
            num_robots: Number of robots (agents).
            workspace_size: Side length of square workspace (km).
        """
        self.num_robots = num_robots
        self.workspace_size = workspace_size

    def convert_from_specs(self, task_ids: List[str],
                           precedence_edges: List[Tuple[str, str]],
                           task_complexities: Dict[str, float],
                           task_positions: Dict[str, Tuple[float, float]],
                           robot_positions: List[Tuple[float, float]],
                           charging_stations: List[Tuple[float, float]],
                           decomp_sets: Optional[Dict[str, Set[str]]] = None
                           ) -> Dict:
        """
        Convert H-LTLf output to DTTA input format.

        Args:
            task_ids: Ordered list of task/spec IDs from leaf_spec_network.
            precedence_edges: List of (predecessor, successor) edges.
            task_complexities: Dict mapping task_id → complexity score (e.g., Büchi edge count).
            task_positions: Dict mapping task_id → (x, y) position.
            robot_positions: List of (x, y) positions for each robot.
            charging_stations: List of (x, y) positions of charging stations.
            decomp_sets: Optional dict mapping task_id → set of Büchi decomposition states.

        Returns:
            Dictionary with DTTA-compatible inputs:
                Nt, Na, V, M, Dist_mat, precedence, decomp_map,
                task_positions_list, robot_positions, charging_stations
        """
        Nt = len(task_ids)
        Na = self.num_robots
        task_to_id = {t: i for i, t in enumerate(task_ids)}

        # 1. Precedence matrix
        precedence = np.zeros((Nt, Nt), dtype=int)
        for src, dst in precedence_edges:
            if src in task_to_id and dst in task_to_id:
                i, j = task_to_id[src], task_to_id[dst]
                precedence[i][j] = 1

        # 2. Task values V (normalized to [0.6, 1.0])
        V_raw = [task_complexities.get(tid, 1.0) for tid in task_ids]
        v_min, v_max = min(V_raw), max(V_raw)
        if v_max > v_min:
            V = [0.6 + 0.4 * (v - v_min) / (v_max - v_min) for v in V_raw]
        else:
            V = [0.8] * Nt

        # 3. Task positions list
        task_positions_list = [task_positions[tid] for tid in task_ids]

        # 4. Distance matrix
        Dist_mat = [[0.0] * Nt for _ in range(Nt)]
        for i in range(Nt):
            for j in range(Nt):
                dx = task_positions_list[i][0] - task_positions_list[j][0]
                dy = task_positions_list[i][1] - task_positions_list[j][1]
                Dist_mat[i][j] = np.sqrt(dx**2 + dy**2)

        # 5. Agent-task fitness matrix M
        M = [[0.0] * Nt for _ in range(Na)]
        for a in range(Na):
            for j in range(Nt):
                dx = robot_positions[a][0] - task_positions_list[j][0]
                dy = robot_positions[a][1] - task_positions_list[j][1]
                dist = np.sqrt(dx**2 + dy**2)
                M[a][j] = np.exp(-dist / 10.0)

        # 6. Decomposition map (task ID → Büchi states)
        decomp_map = {}
        if decomp_sets:
            for tid in task_ids:
                if tid in decomp_sets:
                    idx = task_to_id[tid]
                    decomp_map[idx] = decomp_sets[tid]

        return {
            'Nt': Nt,
            'Na': Na,
            'V': V,
            'M': M,
            'Dist_mat': Dist_mat,
            'precedence': precedence,
            'decomp_map': decomp_map,
            'task_positions': task_positions_list,
            'robot_positions': robot_positions,
            'charging_stations': charging_stations,
            'task_to_id': task_to_id,
            'task_ids': task_ids,
        }

    @staticmethod
    def generate_random_scenario(num_robots: int = 4, num_tasks: int = 10,
                                  workspace_size: float = 100.0,
                                  num_charging_stations: int = 2,
                                  seed: int = 42) -> Dict:
        """
        Generate a random lunar exploration scenario for testing.

        Creates random task positions, robot positions, precedence constraints,
        and charging stations within a square workspace.

        Args:
            num_robots: Number of robots.
            num_tasks: Number of tasks.
            workspace_size: Side length of workspace (km).
            num_charging_stations: Number of charging stations.
            seed: Random seed for reproducibility.

        Returns:
            Dictionary with all inputs needed for convert_from_specs().
        """
        rng = np.random.RandomState(seed)

        # Task IDs
        task_ids = [f"task_{i}" for i in range(num_tasks)]

        # Random task positions
        positions = rng.uniform(5, workspace_size - 5, size=(num_tasks, 2))
        task_positions = {tid: (positions[i, 0], positions[i, 1])
                         for i, tid in enumerate(task_ids)}

        # Random precedence edges (DAG: only forward edges)
        precedence_edges = []
        for i in range(num_tasks - 1):
            # Each task has ~30% chance of depending on an earlier task
            if rng.random() < 0.3:
                pred = task_ids[rng.randint(0, i + 1)]
                if pred != task_ids[i + 1]:
                    precedence_edges.append((pred, task_ids[i + 1]))

        # Ensure all tasks are reachable (no isolated nodes)
        for i in range(1, num_tasks):
            has_pred = any(dst == task_ids[i] for _, dst in precedence_edges)
            has_succ = any(src == task_ids[i] for src, _ in precedence_edges)
            if not has_pred and not has_succ and i > 0:
                precedence_edges.append((task_ids[i - 1], task_ids[i]))

        # Task complexities (random, simulating Büchi automaton edge counts)
        task_complexities = {tid: rng.uniform(5, 30) for tid in task_ids}

        # Robot positions (near workspace center)
        robot_positions = [
            (workspace_size / 2 + rng.uniform(-10, 10),
             workspace_size / 2 + rng.uniform(-10, 10))
            for _ in range(num_robots)
        ]

        # Charging stations (fixed positions)
        station_positions = [
            (workspace_size * 0.2, workspace_size * 0.2),
            (workspace_size * 0.8, workspace_size * 0.8),
        ][:num_charging_stations]

        # Decomposition sets (random handoff states)
        decomp_sets = {}
        for tid in task_ids:
            if rng.random() < 0.4:
                decomp_sets[tid] = {f"q_{tid}_{k}" for k in range(rng.randint(1, 4))}

        return {
            'task_ids': task_ids,
            'precedence_edges': precedence_edges,
            'task_complexities': task_complexities,
            'task_positions': task_positions,
            'robot_positions': robot_positions,
            'charging_stations': station_positions,
            'decomp_sets': decomp_sets,
        }
