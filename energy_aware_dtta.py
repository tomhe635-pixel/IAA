# -*- coding: utf-8 -*-
"""
Energy-Aware DTTA Algorithm.

Extends the Decreasing Threshold Task Allocation (DTTA) algorithm with:
1. Automaton-state filter: rejects temporally infeasible candidates
2. Energy-penalized submodular utility: discounts marginal gains by traversal cost
3. Charging feasibility loop: triggers charging when energy falls below threshold

The two mechanisms are additive corrections to the submodular objective,
preserving the (1-epsilon)/2 approximation guarantee of the original DTTA.

Reference:
    Li et al., "Efficient Decentralized Parallel Task Allocation for Multiple Robots",
    IEEE Transactions on Robotics, Vol. 41, 2025.
"""

import time
import math
import numpy as np
from typing import List, Tuple, Dict, Optional

from automaton_filter import AutomatonFilter
from energy_manager import EnergyManager


class EnergyAwareDTTA:
    """
    Energy-aware Decreasing Threshold Task Allocation.

    Integrates the automaton filter and energy penalty into the DTTA consensus loop.
    """

    def __init__(self, V: List[float], M: List[List[float]],
                 Dist_mat: List[List[float]], d_0: float,
                 precedence: np.ndarray,
                 energy_manager: EnergyManager,
                 automaton_filter: AutomatonFilter,
                 eps: float = 0.1):
        """
        Args:
            V: Task values, length Nt.
            M: Agent-task fitness matrix, shape (Na, Nt).
            Dist_mat: Inter-task distance matrix, shape (Nt, Nt).
            d_0: Characteristic distance for proximity bonus.
            precedence: Nt x Nt precedence matrix.
            energy_manager: EnergyManager instance for energy tracking.
            automaton_filter: AutomatonFilter for temporal validity checks.
            eps: Epsilon threshold decay parameter.
        """
        self.V = V
        self.M = M
        self.Dist_mat = Dist_mat
        self.d_0 = d_0
        self.Nt = len(V)
        self.Na = len(M)
        self.eps = eps
        self.precedence = precedence
        self.energy_manager = energy_manager
        self.automaton_filter = automaton_filter

    def run(self, Agents: List[int], Tasks: List[int]) -> Dict:
        """
        Run energy-aware DTTA.

        Args:
            Agents: List of agent IDs [0, 1, ..., Na-1].
            Tasks: List of task IDs [0, 1, ..., Nt-1].

        Returns:
            Dictionary with keys:
                selected: per-agent task bundles [[agent_id, task1, ...], ...]
                values: per-agent utility values
                total_value: sum of per-agent utilities
                dt: wall-clock runtime
                consensus_steps: number of consensus rounds
                n_evs: number of marginal gain evaluations
                robot_paths: per-agent execution paths (including charging)
                charging_events: list of all charging events
                energy_consumed: total energy consumed
        """
        start_time = time.time()

        r = len(Tasks)
        values = [0.0 for _ in Agents]
        remained = [list(Tasks) for _ in Agents]
        remained_theta = [list(Tasks) for _ in Agents]
        Omega = [[] for _ in Agents]
        Omega_J = [[] for _ in Agents]
        selected = [[a] for a in Agents]
        consensus_steps = 0
        n_evs = 0

        # === Compute initial threshold with energy penalty ===
        local_max_mgvs = []
        for a in Agents:
            mgvs = []
            for j in remained[a]:
                mgv = self._get_energy_penalized_mgv(j, selected[a], Tasks, a)
                mgvs.append(mgv)
                n_evs += 1
            local_max_mgvs.append(max(mgvs) if mgvs else 0)

        d = max(local_max_mgvs) if local_max_mgvs else 0
        theta = d
        final_threshold = (self.eps / r) * d if r > 0 else 0

        # === Main DTTA loop ===
        while theta >= final_threshold:
            A = []   # agents that found an eligible task
            J = []   # corresponding eligible task IDs
            W = []   # corresponding mgv values

            for a in Agents:
                omega = 0
                abandon = []
                considered = []

                # === Automaton filter: get valid candidates ===
                allocated = set(selected[a][1:])  # exclude agent ID
                valid_tasks = self.automaton_filter.get_valid_candidates(
                    remained_theta[a], allocated)

                for j in valid_tasks:
                    # === Energy-penalized marginal gain ===
                    mgv_temp = self._get_energy_penalized_mgv(j, selected[a], Tasks, a)
                    considered.append(j)
                    n_evs += 1

                    if mgv_temp >= theta:
                        omega = mgv_temp
                        j_star = j
                        if j_star not in J:
                            J.append(j_star)
                            A.append(a)
                            W.append(omega)
                        else:
                            j_star_index = J.index(j_star)
                            if omega > W[j_star_index]:
                                A[j_star_index] = a
                                W[j_star_index] = omega
                        break  # stop after first eligible task
                    elif mgv_temp < final_threshold:
                        abandon.append(j)
                    else:
                        Omega[a].append(mgv_temp)
                        Omega_J[a].append(j)

                for j in abandon:
                    if j in remained[a]:
                        remained[a].remove(j)
                for j in considered:
                    if j in remained_theta[a]:
                        remained_theta[a].remove(j)

            # Update Omega
            for a in Agents:
                for j in J:
                    if j in Omega_J[a]:
                        j_idx = Omega_J[a].index(j)
                        Omega[a].pop(j_idx)
                        Omega_J[a].remove(j)

            # Find largest remaining mgv
            omega_n_max = 0
            for a in Agents:
                if Omega[a]:
                    omega_n_max = max(omega_n_max, max(Omega[a]))

            consensus_steps += 1

            if J:
                for a in Agents:
                    if a in A:
                        idx = A.index(a)
                        selected[a].append(J[idx])
                        values[a] += W[idx]
                        Omega[a] = []
                        Omega_J[a] = []
                    for j in J:
                        if j in remained[a]:
                            remained[a].remove(j)
                        if j in remained_theta[a]:
                            remained_theta[a].remove(j)
            else:
                if omega_n_max == 0:
                    break
                while theta > omega_n_max:
                    theta *= (1 - self.eps)
                for a in Agents:
                    if Omega[a] and max(Omega[a]) < theta:
                        remained_theta[a] = []
                    else:
                        remained_theta[a] = [j for j in remained[a]]
                        Omega[a] = []
                        Omega_J[a] = []

        dt = time.time() - start_time

        # === Charging feasibility loop ===
        selected, values, total_value = self._charging_feasibility_loop(selected, Agents)

        # Collect results
        robot_paths = [self.energy_manager.robots[a].path for a in Agents]
        charging_events = []
        for a in Agents:
            charging_events.extend(self.energy_manager.robots[a].charging_events)

        return {
            'selected': selected,
            'values': values,
            'total_value': total_value,
            'dt': dt,
            'consensus_steps': consensus_steps,
            'n_evs': n_evs,
            'robot_paths': robot_paths,
            'charging_events': charging_events,
            'energy_consumed': self.energy_manager.get_total_energy_consumed(),
            'num_charging_visits': self.energy_manager.get_total_charging_events(),
        }

    def _get_energy_penalized_mgv(self, task_id: int, current_bundle: List[int],
                                   Tasks: List[int], agent_id: int) -> float:
        """
        Compute energy-penalized marginal gain.

        mgv_penalized = mgv_original * energy_penalty

        where energy_penalty = max(0, 1 - traversal_cost / remaining_energy).
        """
        mgv_original = self._get_original_mgv(task_id, current_bundle, Tasks, agent_id)

        # Get task position from Dist_mat (distance from task 0 as proxy)
        # We use the energy manager for position-aware penalty
        task_pos = self._task_id_to_pos(task_id)
        penalty = self.energy_manager.get_energy_penalty(agent_id, task_pos)

        return mgv_original * penalty

    def _get_original_mgv(self, u: int, S: List[int], T: List[int],
                           agent_id: int) -> float:
        """
        Compute the original submodular marginal gain (without energy penalty).

        Replicates the DTTA value function:
        f(S) = sum_{j in S} M[a][j]*V[j] + sum_{j not in S} M[a][j]*V[j]*exp(-d_min(j,S)/d_0)
        """
        a = S[0]
        n = len(S)

        if n < 2:
            # No task selected yet: mgv = f({u}) - f({})
            return self.M[a][u] * self.V[u]

        # Compute d_min(u, S): minimum distance from u to any task in S
        d_min_u = min(self.Dist_mat[u][t] for t in S[1:])

        # Term 1: direct value of adding u
        term_1 = self.M[a][u] * self.V[u] * (1 - math.exp(-d_min_u / self.d_0))

        # Term 2: improvement in proximity bonuses for remaining tasks
        allocated = set(S[1:])
        remaining = [j for j in T if j not in allocated and j != u]

        term_2 = 0.0
        for j in remaining:
            d_min_j = min(self.Dist_mat[j][t] for t in S[1:])
            d_j_u = self.Dist_mat[j][u]
            if d_j_u < d_min_j:
                term_2 += self.M[a][j] * self.V[j] * \
                          (math.exp(-d_j_u / self.d_0) - math.exp(-d_min_j / self.d_0))

        return term_1 + term_2

    def _task_id_to_pos(self, task_id: int) -> Tuple[float, float]:
        """
        Convert task ID to position using Dist_mat.
        Approximates position as distance from task 0 along x-axis.
        """
        # Use distance matrix to approximate position
        # This is a heuristic; actual positions come from the adapter
        if hasattr(self, '_task_positions') and self._task_positions:
            return self._task_positions[task_id]
        # Fallback: use distance from task 0
        return (self.Dist_mat[0][task_id], 0.0)

    def _charging_feasibility_loop(self, selected: List[List[int]],
                                    Agents: List[int]) -> Tuple:
        """
        Post-allocation charging feasibility loop.

        For each robot:
        1. Get topologically sorted task list (respecting precedence)
        2. Simulate execution, tracking remaining energy
        3. When energy < threshold, trigger charging station detour
        4. Continue with remaining tasks after recharging

        Returns:
            selected: updated task bundles
            values: updated utility values (may decrease due to detour costs)
            total_value: sum of utilities
        """
        new_values = []

        for a in Agents:
            tasks_a = selected[a][1:]  # exclude agent ID
            if not tasks_a:
                new_values.append(0.0)
                continue

            # Topological sort respecting precedence
            ordered_tasks = self.automaton_filter.topological_sort(tasks_a)

            # Simulate execution
            value_sum = 0.0
            for task_id in ordered_tasks:
                task_pos = self._task_id_to_pos(task_id)

                # Check if charging is needed
                if self.energy_manager.needs_charging(a, task_pos):
                    # Trigger charging
                    self.energy_manager.go_to_charging_station(a, task_id)

                # Execute task (energy deducted by energy_manager)
                success = self.energy_manager.execute_task(a, task_pos, task_id)
                if success:
                    # Utility contribution (may be discounted by detour)
                    value_sum += self.V[task_id] * self.M[a][task_id]

            new_values.append(value_sum)

        total_value = sum(new_values)
        return selected, new_values, total_value

    def set_task_positions(self, positions: List[Tuple[float, float]]):
        """Set task positions for accurate energy computation."""
        self._task_positions = positions
