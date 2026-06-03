# -*- coding: utf-8 -*-
"""
Automaton-State Filter for Energy-Aware DTTA.

Rejects temporally infeasible task candidates during each DTTA consensus round
based on precedence constraints derived from H-LTLf Büchi automata.

The filter is an additive correction to the submodular objective, preserving
the (1-epsilon)/2 approximation guarantee of the original DTTA.
"""

import numpy as np
from typing import List, Set, Dict, Optional


class AutomatonFilter:
    """
    Filters task candidates based on temporal precedence constraints.

    Given a precedence matrix P where P[i][j] = 1 means task i must be completed
    before task j, this filter rejects any candidate task j whose predecessors
    have not all been allocated yet.
    """

    def __init__(self, precedence: np.ndarray, decomp_map: Optional[Dict[int, Set[str]]] = None):
        """
        Args:
            precedence: Nt x Nt binary matrix. precedence[i][j] = 1 means task i
                       must be completed before task j.
            decomp_map: Optional mapping from task ID to Büchi decomposition states
                       (handoff points). Used for inter-robot handoff filtering.
        """
        self.precedence = precedence
        self.Nt = precedence.shape[0]
        self.decomp_map = decomp_map or {}

        # Precompute predecessor sets for each task for O(1) lookup
        self.predecessors: Dict[int, Set[int]] = {}
        for j in range(self.Nt):
            preds = set()
            for i in range(self.Nt):
                if precedence[i][j] == 1:
                    preds.add(i)
            self.predecessors[j] = preds

        # Precompute successor sets
        self.successors: Dict[int, Set[int]] = {}
        for i in range(self.Nt):
            succs = set()
            for j in range(self.Nt):
                if precedence[i][j] == 1:
                    succs.add(j)
            self.successors[i] = succs

    def get_valid_candidates(self, candidate_tasks: List[int],
                             allocated_tasks: Set[int]) -> List[int]:
        """
        Filter candidate tasks, keeping only those whose predecessors are all allocated.

        Args:
            candidate_tasks: List of candidate task IDs to filter.
            allocated_tasks: Set of already-allocated task IDs (excluding agent ID).

        Returns:
            List of task IDs that satisfy all precedence constraints.
        """
        valid = []
        for j in candidate_tasks:
            if self.predecessors[j].issubset(allocated_tasks):
                valid.append(j)
        return valid

    def is_valid(self, task_id: int, allocated_tasks: Set[int]) -> bool:
        """
        Check if a single task is valid given current allocation.

        Args:
            task_id: Task ID to check.
            allocated_tasks: Set of already-allocated task IDs.

        Returns:
            True if all predecessors of task_id are in allocated_tasks.
        """
        return self.predecessors[task_id].issubset(allocated_tasks)

    def get_earliest_tasks(self) -> List[int]:
        """
        Get tasks with no predecessors (can be executed first).

        Returns:
            List of task IDs with in-degree 0 in the precedence DAG.
        """
        earliest = []
        for j in range(self.Nt):
            if len(self.predecessors[j]) == 0:
                earliest.append(j)
        return earliest

    def get_next_tasks(self, allocated_tasks: Set[int]) -> List[int]:
        """
        Get tasks that are ready to execute next (all predecessors done,
        but not yet allocated).

        Args:
            allocated_tasks: Set of already-allocated task IDs.

        Returns:
            List of task IDs ready for allocation.
        """
        ready = []
        for j in range(self.Nt):
            if j not in allocated_tasks and self.predecessors[j].issubset(allocated_tasks):
                ready.append(j)
        return ready

    def topological_sort(self, task_ids: List[int]) -> List[int]:
        """
        Topological sort of a subset of tasks based on precedence constraints.

        Args:
            task_ids: List of task IDs to sort.

        Returns:
            List of task IDs in topological order (respecting precedence).
        """
        task_set = set(task_ids)
        in_degree = {}
        for t in task_ids:
            in_degree[t] = 0
            for i in range(self.Nt):
                if self.precedence[i][t] == 1 and i in task_set:
                    in_degree[t] += 1

        queue = [t for t in task_ids if in_degree[t] == 0]
        result = []
        while queue:
            # Stable sort: pick smallest ID when tie
            queue.sort()
            t = queue.pop(0)
            result.append(t)
            for j in task_ids:
                if self.precedence[t][j] == 1:
                    in_degree[j] -= 1
                    if in_degree[j] == 0:
                        queue.append(j)
        return result

    def count_invalid_allocations(self, allocations: List[List[int]]) -> int:
        """
        Count how many allocations violate precedence constraints.

        Args:
            allocations: List of per-agent task bundles.
                        Each bundle is [agent_id, task1, task2, ...].

        Returns:
            Number of tasks allocated before their predecessors.
        """
        violations = 0
        for bundle in allocations:
            allocated_so_far = set()
            for task_id in bundle[1:]:  # skip agent ID
                if not self.predecessors[task_id].issubset(allocated_so_far):
                    violations += 1
                allocated_so_far.add(task_id)
        return violations
