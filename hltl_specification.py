# -*- coding: utf-8 -*-
"""
H-LTL (Hierarchical Linear Temporal Logic) Language Specification
for Multi-Agent Complex Task Decomposition.

Based on:
  - Luo et al., "Hierarchical Linear Temporal Logic for Multi-Robot Task Planning",
    IEEE T-RO, 2025.
  - Adapted for lunar exploration scenarios with energy-aware DTTA.

This module defines:
  1. H-LTL syntax (grammar + semantics)
  2. Task hierarchy construction
  3. Büchi automaton compilation hooks
  4. Decomposition set identification (multi-agent handoff points)
  5. Concrete lunar mission examples
"""

from typing import Dict, List, Set, Tuple, Optional
from dataclasses import dataclass, field
from enum import Enum, auto
import networkx as nx


# ════════════════════════════════════════════════════════════════════
#  Part 1: H-LTL Syntax Definition
# ════════════════════════════════════════════════════════════════════

class Operator(Enum):
    """Temporal and logical operators in H-LTL."""
    # Propositional
    AND = auto()        # φ ∧ ψ
    OR = auto()         # φ ∨ ψ
    NOT = auto()        # ¬φ
    IMPLIES = auto()    # φ → ψ

    # Temporal (finite-trace variant)
    NEXT = auto()       # X φ        — next step
    UNTIL = auto()      # φ U ψ      — φ holds until ψ
    EVENTUALLY = auto() # ◇ φ ≡ true U φ  — eventually φ
    GLOBALLY = auto()   # □ φ ≡ ¬◇¬φ     — always φ

    # Hierarchical (H-LTL extension)
    SEQ = auto()        # φ ; ψ      — sequential composition
    PAR = auto()        # φ ‖ ψ      — parallel composition
    CHOICE = auto()     # φ + ψ      — nondeterministic choice
    ITER = auto()       # φ*         — finite iteration
    DECOMPOSE = auto()  # Φ ▷ {φ₁,...,φₙ}  — hierarchical decomposition


@dataclass
class HFormula:
    """
    H-LTL formula AST node.

    Examples:
        # Atomic proposition
        HFormula.atom("sample_regolith")

        # Eventually visit region A
        HFormula.eventually(HFormula.atom("visit_A"))

        # Sequential: survey then sample, globally respecting safety
        HFormula.globally(
            HFormula.implies(
                HFormula.atom("survey_complete"),
                HFormula.eventually(HFormula.atom("sample_regolith"))
            )
        )

        # Hierarchical: decompose "explore_crater" into subtasks
        HFormula.decompose("explore_crater", [
            HFormula.atom("approach_crater"),
            HFormula.atom("deploy_sensor"),
            HFormula.atom("collect_data"),
            HFormula.atom("return_to_base"),
        ])
    """
    op: Optional[Operator]
    prop: Optional[str] = None       # leaf proposition name
    children: List['HFormula'] = field(default_factory=list)
    meta: Dict = field(default_factory=dict)  # metadata: agents, regions, etc.

    # ── Constructors ──────────────────────────────────────────────

    @classmethod
    def atom(cls, name: str, **meta) -> 'HFormula':
        """Atomic proposition: a primitive task or condition."""
        return cls(op=None, prop=name, meta=meta)

    @classmethod
    def and_(cls, *args: 'HFormula') -> 'HFormula':
        return cls(op=Operator.AND, children=list(args))

    @classmethod
    def or_(cls, *args: 'HFormula') -> 'HFormula':
        return cls(op=Operator.OR, children=list(args))

    @classmethod
    def not_(cls, phi: 'HFormula') -> 'HFormula':
        return cls(op=Operator.NOT, children=[phi])

    @classmethod
    def implies(cls, phi: 'HFormula', psi: 'HFormula') -> 'HFormula':
        return cls(op=Operator.IMPLIES, children=[phi, psi])

    @classmethod
    def next_(cls, phi: 'HFormula') -> 'HFormula':
        return cls(op=Operator.NEXT, children=[phi])

    @classmethod
    def until(cls, phi: 'HFormula', psi: 'HFormula') -> 'HFormula':
        return cls(op=Operator.UNTIL, children=[phi, psi])

    @classmethod
    def eventually(cls, phi: 'HFormula', **meta) -> 'HFormula':
        return cls(op=Operator.EVENTUALLY, children=[phi], meta=meta)

    @classmethod
    def globally(cls, phi: 'HFormula', **meta) -> 'HFormula':
        return cls(op=Operator.GLOBALLY, children=[phi], meta=meta)

    @classmethod
    def seq(cls, *args: 'HFormula') -> 'HFormula':
        """Sequential composition: φ₁ ; φ₂ ; ... ; φₙ."""
        if len(args) == 1:
            return args[0]
        return cls(op=Operator.SEQ, children=list(args))

    @classmethod
    def par(cls, *args: 'HFormula') -> 'HFormula':
        """Parallel composition: φ₁ ‖ φ₂ ‖ ... ‖ φₙ."""
        return cls(op=Operator.PAR, children=list(args))

    @classmethod
    def choice(cls, *args: 'HFormula') -> 'HFormula':
        """Nondeterministic choice: φ₁ + φ₂ + ... + φₙ."""
        return cls(op=Operator.CHOICE, children=list(args))

    @classmethod
    def iter(cls, phi: 'HFormula') -> 'HFormula':
        """Finite iteration: φ*."""
        return cls(op=Operator.ITER, children=[phi])

    @classmethod
    def decompose(cls, name: str, subtasks: List['HFormula'],
                  agents: List[int] = None) -> 'HFormula':
        """
        Hierarchical decomposition: Φ ▷ {φ₁, ..., φₙ}.
        Breaks a high-level task into ordered/parallel subtasks.
        """
        meta = {'decomp_name': name}
        if agents:
            meta['assigned_agents'] = agents
        return cls(op=Operator.DECOMPOSE, children=subtasks, meta=meta)

    # ── Pretty Print ──────────────────────────────────────────────

    def __str__(self) -> str:
        if self.prop:
            return self.prop
        op = self.op
        c = self.children
        if op == Operator.AND:
            return '(' + ' AND '.join(str(x) for x in c) + ')'
        if op == Operator.OR:
            return '(' + ' OR '.join(str(x) for x in c) + ')'
        if op == Operator.NOT:
            return f'NOT({c[0]})'
        if op == Operator.IMPLIES:
            return f'({c[0]} -> {c[1]})'
        if op == Operator.NEXT:
            return f'X({c[0]})'
        if op == Operator.UNTIL:
            return f'({c[0]} U {c[1]})'
        if op == Operator.EVENTUALLY:
            return f'<>({c[0]})'
        if op == Operator.GLOBALLY:
            return f'[]({c[0]})'
        if op == Operator.SEQ:
            return '(' + ' ; '.join(str(x) for x in c) + ')'
        if op == Operator.PAR:
            return '(' + ' || '.join(str(x) for x in c) + ')'
        if op == Operator.CHOICE:
            return '(' + ' + '.join(str(x) for x in c) + ')'
        if op == Operator.ITER:
            return f'({c[0]})*'
        if op == Operator.DECOMPOSE:
            name = self.meta.get('decomp_name', '?')
            return f'{name} >> [{", ".join(str(x) for x in c)}]'
        return '?'


# ════════════════════════════════════════════════════════════════════
#  Part 2: Hierarchy Graph
# ════════════════════════════════════════════════════════════════════

@dataclass
class TaskNode:
    """A node in the H-LTL task hierarchy."""
    name: str
    level: int                     # 0 = root mission, 1 = phase, 2 = subtask
    formula: HFormula              # H-LTL formula for this node
    agent_types: List[str] = field(default_factory=list)  # required robot types
    region: str = ""               # workspace region constraint
    duration_est: float = 0.0      # estimated execution time (seconds)
    energy_cost: float = 0.0       # estimated energy cost (units)


class HierarchyGraph:
    """
    Directed acyclic graph representing the H-LTL task hierarchy.

    Edges: (parent, child, relation)
        relation ∈ {'decompose', 'seq_before', 'par_with', 'choice_alt'}
    """

    def __init__(self):
        self.graph = nx.DiGraph()
        self.root: Optional[str] = None

    def add_task(self, task: TaskNode, parent: str = None,
                 relation: str = 'decompose'):
        self.graph.add_node(task.name, task=task)
        if parent:
            self.graph.add_edge(parent, task.name, relation=relation)
        if parent is None:
            self.root = task.name

    def get_leaf_tasks(self) -> List[TaskNode]:
        """Get all leaf tasks (primitive actions, no children)."""
        return [self.graph.nodes[n]['task'] for n in self.graph.nodes()
                if self.graph.out_degree(n) == 0]

    def get_children(self, name: str) -> List[str]:
        return list(self.graph.successors(name))

    def get_leaf_names(self) -> List[str]:
        return [n for n in self.graph.nodes()
                if self.graph.out_degree(n) == 0]

    def to_dag(self) -> nx.DiGraph:
        """
        Extract precedence DAG among leaf tasks only.
        Propagates parent-level sequential constraints down to leaves.
        """
        leaves = self.get_leaf_names()
        dag = nx.DiGraph()
        dag.add_nodes_from(leaves)

        # For each sequential pair at any level, connect their leaf descendants
        for node in nx.topological_sort(self.graph):
            children = self.get_children(node)
            if not children:
                continue
            # Find sequential edges among children
            for i, c1 in enumerate(children):
                for c2 in children[i+1:]:
                    edge_data = self.graph.get_edge_data(node, c2)
                    if edge_data and edge_data.get('relation') == 'seq_before':
                        # Connect all leaves of c1 before all leaves of c2
                        leaves_c1 = self._get_all_leaves(c1)
                        leaves_c2 = self._get_all_leaves(c2)
                        for l1 in leaves_c1:
                            for l2 in leaves_c2:
                                dag.add_edge(l1, l2)

        return dag

    def _get_all_leaves(self, node: str) -> List[str]:
        if self.graph.out_degree(node) == 0:
            return [node]
        result = []
        for child in self.graph.successors(node):
            result.extend(self._get_all_leaves(child))
        return result


# ════════════════════════════════════════════════════════════════════
#  Part 3: Multi-Agent Decomposition Rules
# ════════════════════════════════════════════════════════════════════

@dataclass
class DecompositionRule:
    """
    Rule for decomposing a compound task into multi-agent subtasks.

    Attributes:
        compound_name: Name of the compound task to decompose.
        subtasks: List of (subtask_name, required_agent_type) pairs.
        constraints: Temporal constraints among subtasks.
        handoff_points: States where one agent hands off to another.
    """
    compound_name: str
    subtasks: List[Tuple[str, str]]  # (name, agent_type)
    constraints: List[Tuple[str, str, str]]  # (from, to, type: seq/par)
    handoff_points: Set[str] = field(default_factory=set)


def build_decomposition_rules() -> List[DecompositionRule]:
    """
    Define decomposition rules for lunar exploration mission tasks.
    Each rule maps a compound H-LTL task to a set of primitive subtasks
    with multi-agent assignment and temporal constraints.
    """
    rules = []

    # ── Rule 1: Crater Survey ─────────────────────────────────
    rules.append(DecompositionRule(
        compound_name="survey_crater",
        subtasks=[
            ("approach_crater", "rover"),           # navigate to rim
            ("deploy_orbiter_overhead", "orbiter"), # position observation satellite
            ("scan_surface", "rover"),              # in-situ scanning
            ("transmit_data", "rover"),             # relay to orbiter
            ("process_imagery", "orbiter"),         # off-board processing
        ],
        constraints=[
            ("approach_crater", "scan_surface", "seq"),
            ("deploy_orbiter_overhead", "scan_surface", "par"),
            ("scan_surface", "transmit_data", "seq"),
            ("transmit_data", "process_imagery", "seq"),
        ],
        handoff_points={"transmit_data"},  # rover → orbiter handoff
    ))

    # ── Rule 2: Sample Collection ─────────────────────────────
    rules.append(DecompositionRule(
        compound_name="collect_samples",
        subtasks=[
            ("navigate_to_site", "rover"),
            ("identify_sample", "rover"),
            ("excavate_regolith", "rover"),
            ("seal_container", "rover"),
            ("transport_to_lander", "rover"),
            ("analyze_in_lab", "lander"),
        ],
        constraints=[
            ("navigate_to_site", "identify_sample", "seq"),
            ("identify_sample", "excavate_regolith", "seq"),
            ("excavate_regolith", "seal_container", "seq"),
            ("seal_container", "transport_to_lander", "seq"),
            ("transport_to_lander", "analyze_in_lab", "seq"),
        ],
        handoff_points={"transport_to_lander"},  # rover → lander handoff
    ))

    # ── Rule 3: Base Construction ─────────────────────────────
    rules.append(DecompositionRule(
        compound_name="construct_shelter",
        subtasks=[
            ("clear_terrain", "rover_A"),
            ("level_ground", "rover_A"),
            ("deliver_modules", "rover_B"),
            ("assemble_frame", "rover_A"),
            ("assemble_frame", "rover_B"),
            ("install_solar_panel", "rover_A"),
            ("test_pressurization", "rover_B"),
        ],
        constraints=[
            ("clear_terrain", "level_ground", "seq"),
            ("level_ground", "deliver_modules", "seq"),
            ("deliver_modules", "assemble_frame", "seq"),
            ("install_solar_panel", "test_pressurization", "seq"),
            # assemble_frame and install_solar_panel are parallel
        ],
        handoff_points={"deliver_modules", "assemble_frame"},
    ))

    # ── Rule 4: Environmental Monitoring ──────────────────────
    rules.append(DecompositionRule(
        compound_name="monitor_environment",
        subtasks=[
            ("deploy_sensor_array", "rover"),
            ("calibrate_instruments", "rover"),
            ("collect_readings", "rover"),
            ("relay_to_orbiter", "rover"),
            ("aggregate_data", "orbiter"),
            ("detect_anomalies", "orbiter"),
            ("alert_earth", "orbiter"),
        ],
        constraints=[
            ("deploy_sensor_array", "calibrate_instruments", "seq"),
            ("calibrate_instruments", "collect_readings", "seq"),
            ("collect_readings", "relay_to_orbiter", "seq"),
            ("relay_to_orbiter", "aggregate_data", "seq"),
            ("aggregate_data", "detect_anomalies", "seq"),
            ("detect_anomalies", "alert_earth", "seq"),
        ],
        handoff_points={"relay_to_orbiter"},
    ))

    # ── Rule 5: Multi-Robot Traversal ─────────────────────────
    rules.append(DecompositionRule(
        compound_name="traverse_rough_terrain",
        subtasks=[
            ("scout_path", "scout_rover"),
            ("mark_waypoints", "scout_rover"),
            ("follow_path_carrying_payload", "cargo_rover"),
            ("verify_passage", "scout_rover"),
        ],
        constraints=[
            ("scout_path", "mark_waypoints", "seq"),
            ("mark_waypoints", "follow_path_carrying_payload", "seq"),
            ("follow_path_carrying_payload", "verify_passage", "seq"),
        ],
        handoff_points={"mark_waypoints"},  # scout → cargo handoff
    ))

    return rules


# ════════════════════════════════════════════════════════════════════
#  Part 4: Lunar Mission H-LTL Specifications
# ════════════════════════════════════════════════════════════════════

class LunarMissionSpec:
    """
    Complete H-LTL specification for a lunar exploration mission.

    Defines:
        - Mission goal (top-level H-LTL formula)
        - Safety constraints (invariants)
        - Task hierarchy with decomposition rules
        - Agent capabilities and constraints
    """

    def __init__(self):
        self.mission_formula: Optional[HFormula] = None
        self.safety_constraints: List[HFormula] = []
        self.task_hierarchy: Optional[HierarchyGraph] = None
        self.decomposition_rules: List[DecompositionRule] = []
        self.agent_types: Dict[str, List[str]] = {}  # type → capabilities

    def define_mission(self):
        """Define the complete lunar mission specification."""

        # ── Agent Types ────────────────────────────────────────
        self.agent_types = {
            "rover": ["navigate", "sample", "scan", "excavate", "deploy_sensor"],
            "orbiter": ["observe", "relay", "process_imagery", "detect_anomaly"],
            "lander": ["analyze_sample", "generate_power", "store_data"],
            "scout_rover": ["navigate", "scout", "mark_waypoint"],
            "cargo_rover": ["navigate", "carry_payload"],
        }

        # ── Safety Constraints (Global Invariants) ─────────────
        self.safety_constraints = [
            # S1: Robots must never collide
            HFormula.globally(HFormula.not_(HFormula.atom("collision"))),
            # S2: Energy must never fully deplete
            HFormula.globally(HFormula.implies(
                HFormula.atom("energy_low"),
                HFormula.eventually(HFormula.atom("recharge"))
            )),
            # S3: Communication link must be maintained
            HFormula.globally(HFormula.eventually(HFormula.atom("comm_heartbeat"))),
        ]

        # ── Mission Goal (Top-Level H-LTL Formula) ─────────────
        self.mission_formula = HFormula.and_(
            # Goal 1: Survey at least 3 craters
            HFormula.seq(
                HFormula.decompose("survey_crater_1", [
                    HFormula.atom("approach_crater_A", region="crater_A"),
                    HFormula.atom("scan_surface", region="crater_A"),
                    HFormula.atom("transmit_data", agent="rover", to="orbiter"),
                ], agents=[0, 1]),
                HFormula.decompose("survey_crater_2", [
                    HFormula.atom("approach_crater_B", region="crater_B"),
                    HFormula.atom("scan_surface", region="crater_B"),
                    HFormula.atom("transmit_data", agent="rover", to="orbiter"),
                ], agents=[0, 1]),
                HFormula.decompose("survey_crater_3", [
                    HFormula.atom("approach_crater_C", region="crater_C"),
                    HFormula.atom("scan_surface", region="crater_C"),
                    HFormula.atom("transmit_data", agent="rover", to="orbiter"),
                ], agents=[0, 1]),
            ),
            # Goal 2: Collect and analyze samples
            HFormula.eventually(HFormula.decompose("collect_samples", [
                HFormula.atom("excavate_regolith", region="site_alpha"),
                HFormula.atom("seal_container"),
                HFormula.atom("transport_to_lander"),
                HFormula.atom("analyze_in_lab", agent="lander"),
            ], agents=[0, 2])),
            # Goal 3: Build shelter (parallel with sample collection)
            HFormula.eventually(HFormula.decompose("construct_shelter", [
                HFormula.atom("clear_terrain", region="base_site"),
                HFormula.atom("level_ground", region="base_site"),
                HFormula.atom("deliver_modules"),
                HFormula.atom("assemble_frame"),
                HFormula.atom("install_solar_panel"),
                HFormula.atom("test_pressurization"),
            ], agents=[0, 1])),
        )

        # ── Task Hierarchy ─────────────────────────────────────
        self._build_hierarchy()
        self.decomposition_rules = build_decomposition_rules()

    def _build_hierarchy(self):
        """Construct the task hierarchy graph."""
        g = HierarchyGraph()

        # Level 0: Root mission
        g.add_task(TaskNode(
            name="lunar_mission", level=0,
            formula=self.mission_formula,
            duration_est=86400.0 * 30,  # 30 days
        ))

        # Level 1: Mission phases
        phases = [
            ("survey_phase", "rover,orbiter", "crater_regions", 86400.0 * 10),
            ("sample_phase", "rover,lander", "sample_sites", 86400.0 * 10),
            ("construction_phase", "rover_A,rover_B", "base_site", 86400.0 * 15),
            ("monitoring_phase", "rover,orbiter", "global", 86400.0 * 30),
        ]
        for name, agents, region, dur in phases:
            g.add_task(TaskNode(
                name=name, level=1,
                formula=HFormula.eventually(HFormula.atom(f"complete_{name}")),
                agent_types=agents.split(','),
                region=region,
                duration_est=dur,
            ), parent="lunar_mission")

        # Level 2: Primitive subtasks
        survey_tasks = [
            ("approach_crater_A", "rover", "crater_A", 3600.0),
            ("deploy_orbiter", "orbiter", "orbit", 1800.0),
            ("scan_crater_A", "rover", "crater_A", 7200.0),
            ("transmit_data_A", "rover", "crater_A", 600.0),
            ("approach_crater_B", "rover", "crater_B", 5400.0),
            ("scan_crater_B", "rover", "crater_B", 7200.0),
            ("transmit_data_B", "rover", "crater_B", 600.0),
        ]
        for name, agent, region, dur in survey_tasks:
            g.add_task(TaskNode(
                name=name, level=2,
                formula=HFormula.atom(name),
                agent_types=[agent],
                region=region,
                duration_est=dur,
            ), parent="survey_phase")

        sample_tasks = [
            ("navigate_to_site", "rover", "site_alpha", 3600.0),
            ("excavate_regolith", "rover", "site_alpha", 5400.0),
            ("seal_container", "rover", "site_alpha", 1800.0),
            ("transport_to_lander", "rover", "lander_zone", 7200.0),
            ("analyze_in_lab", "lander", "lander_zone", 10800.0),
        ]
        for name, agent, region, dur in sample_tasks:
            g.add_task(TaskNode(
                name=name, level=2,
                formula=HFormula.atom(name),
                agent_types=[agent],
                region=region,
                duration_est=dur,
            ), parent="sample_phase")

        construction_tasks = [
            ("clear_terrain", "rover_A", "base_site", 7200.0),
            ("level_ground", "rover_A", "base_site", 5400.0),
            ("deliver_modules", "rover_B", "base_site", 10800.0),
            ("assemble_frame", "rover_A", "base_site", 14400.0),
            ("install_solar_panel", "rover_A", "base_site", 7200.0),
            ("test_pressurization", "rover_B", "base_site", 3600.0),
        ]
        for name, agent, region, dur in construction_tasks:
            g.add_task(TaskNode(
                name=name, level=2,
                formula=HFormula.atom(name),
                agent_types=[agent],
                region=region,
                duration_est=dur,
            ), parent="construction_phase")

        # Add sequential edges
        seq_edges = [
            ("survey_phase", "sample_phase"),
            ("sample_phase", "construction_phase"),
        ]
        for src, dst in seq_edges:
            g.graph.add_edge(src, dst, relation="seq_before")

        self.task_hierarchy = g

    def get_leaf_formulas(self) -> List[HFormula]:
        """Extract all leaf-level H-LTL formulas."""
        leaves = self.task_hierarchy.get_leaf_tasks()
        return [t.formula for t in leaves]

    def get_leaf_spec_network(self) -> nx.DiGraph:
        """Get the DAG of precedence constraints among leaf tasks."""
        return self.task_hierarchy.to_dag()

    def get_decomposition_sets(self) -> Dict[str, Set[str]]:
        """
        Identify decomposition sets (multi-agent handoff points).

        A decomposition set at a Büchi automaton state q contains
        the set of task propositions that can be completed at q,
        enabling inter-robot handoff.
        """
        decomp_sets = {}
        for rule in self.decomposition_rules:
            for hp in rule.handoff_points:
                decomp_sets[hp] = {f"q_{hp}_after", f"q_{hp}_before"}
        return decomp_sets


# ════════════════════════════════════════════════════════════════════
#  Part 5: Concrete Examples
# ════════════════════════════════════════════════════════════════════

def example_1_simple_survey():
    """
    Example 1: Simple two-robot crater survey.

    H-LTL formula:
        ◇(approach ∧ ◇(scan ∧ ◇transmit))

    Decomposition:
        Rover → approach, scan, transmit
        Orbiter → deploy (parallel), process (after transmit)
    """
    formula = HFormula.eventually(HFormula.seq(
        HFormula.atom("approach_crater"),
        HFormula.atom("scan_surface"),
        HFormula.atom("transmit_data"),
    ))

    decomp = HFormula.decompose("survey_crater", [
        HFormula.par(
            HFormula.seq(
                HFormula.atom("approach_crater", agent="rover"),
                HFormula.atom("scan_surface", agent="rover"),
                HFormula.atom("transmit_data", agent="rover"),
            ),
            HFormula.atom("deploy_orbiter", agent="orbiter"),
        ),
        HFormula.atom("process_imagery", agent="orbiter"),
    ], agents=[0, 1])

    return formula, decomp


def example_2_multi_phase_mission():
    """
    Example 2: Multi-phase mission with 4 robots.

    H-LTL formula:
        □(¬collision) ∧
        ◇(survey_A ∧ ◇(survey_B ∧ ◇(collect ∧ ◇construct)))

    Robots: rover_A, rover_B, orbiter, lander
    """
    safety = HFormula.globally(HFormula.not_(HFormula.atom("collision")))

    mission = HFormula.eventually(HFormula.seq(
        HFormula.atom("survey_crater_A"),
        HFormula.atom("survey_crater_B"),
        HFormula.atom("collect_samples"),
        HFormula.atom("construct_shelter"),
    ))

    full = HFormula.and_(safety, mission)

    # Detailed decomposition
    decomp = HFormula.decompose("full_mission", [
        # Phase 1: Parallel surveys
        HFormula.par(
            HFormula.decompose("survey_A", [
                HFormula.atom("approach_A", agent="rover_A"),
                HFormula.atom("scan_A", agent="rover_A"),
                HFormula.atom("relay_A", agent="rover_A", to="orbiter"),
            ], agents=[0, 2]),
            HFormula.decompose("survey_B", [
                HFormula.atom("approach_B", agent="rover_B"),
                HFormula.atom("scan_B", agent="rover_B"),
                HFormula.atom("relay_B", agent="rover_B", to="orbiter"),
            ], agents=[1, 2]),
        ),
        # Phase 2: Sample collection (sequential)
        HFormula.decompose("collect", [
            HFormula.atom("excavate", agent="rover_A"),
            HFormula.atom("transport", agent="rover_A"),
            HFormula.atom("analyze", agent="lander"),
        ], agents=[0, 3]),
        # Phase 3: Construction (collaborative)
        HFormula.decompose("construct", [
            HFormula.par(
                HFormula.atom("clear_site", agent="rover_A"),
                HFormula.atom("deliver_material", agent="rover_B"),
            ),
            HFormula.atom("assemble", agent="rover_A"),
            HFormula.atom("verify", agent="rover_B"),
        ], agents=[0, 1]),
    ], agents=[0, 1, 2, 3])

    return full, decomp


def example_3_iterative_monitoring():
    """
    Example 3: Iterative monitoring with periodic data relay.

    H-LTL formula:
        □(◇(collect_data U relay) ∧ ◇(process U alert))

    The * operator captures the repetitive nature of monitoring.
    """
    formula = HFormula.and_(
        HFormula.globally(HFormula.eventually(
            HFormula.until(
                HFormula.atom("collect_data"),
                HFormula.atom("relay_to_orbiter")
            )
        )),
        HFormula.globally(HFormula.eventually(
            HFormula.until(
                HFormula.atom("process_data"),
                HFormula.atom("alert_earth")
            )
        )),
    )

    decomp = HFormula.decompose("monitoring_cycle", [
        HFormula.iter(HFormula.seq(
            HFormula.atom("collect_data", agent="rover"),
            HFormula.atom("relay_to_orbiter", agent="rover"),
            HFormula.atom("process_data", agent="orbiter"),
            HFormula.atom("alert_earth", agent="orbiter"),
        ))
    ], agents=[0, 1])

    return formula, decomp


# ════════════════════════════════════════════════════════════════════
#  Part 6: Formula-to-DTTA Conversion Interface
# ════════════════════════════════════════════════════════════════════

def hltl_to_task_list(formula: HFormula) -> List[str]:
    """
    Flatten an H-LTL formula tree into a list of atomic task names.
    Only collects leaf-level atoms (no temporal operators).
    """
    if formula.prop:
        return [formula.prop]
    tasks = []
    for child in formula.children:
        tasks.extend(hltl_to_task_list(child))
    return tasks


def hltl_to_precedence_edges(formula: HFormula) -> List[Tuple[str, str]]:
    """
    Extract sequential precedence edges from H-LTL formula.

    For sequential composition (φ₁ ; φ₂), all atoms in φ₁ precede all atoms in φ₂.
    """
    edges = []
    if formula.op == Operator.SEQ:
        for i in range(len(formula.children) - 1):
            left_atoms = hltl_to_task_list(formula.children[i])
            right_atoms = hltl_to_task_list(formula.children[i + 1])
            for l in left_atoms:
                for r in right_atoms:
                    edges.append((l, r))
    for child in formula.children:
        edges.extend(hltl_to_precedence_edges(child))
    return edges


def hltl_to_decomp_sets(formula: HFormula) -> Dict[str, Set[str]]:
    """
    Identify decomposition sets from H-LTL formula.

    Decomposition sets occur at DECOMPOSE nodes where multiple agents
    are involved, marking handoff points.
    """
    decomp_sets = {}
    if formula.op == Operator.DECOMPOSE:
        name = formula.meta.get('decomp_name', 'unknown')
        agents = formula.meta.get('assigned_agents', [])
        if len(agents) > 1:
            # Multi-agent decomposition: all subtasks are potential handoff points
            for child in formula.children:
                if child.prop:
                    decomp_sets[child.prop] = {
                        f"q_{child.prop}_pre", f"q_{child.prop}_post"
                    }
    for child in formula.children:
        decomp_sets.update(hltl_to_decomp_sets(child))
    return decomp_sets


# ════════════════════════════════════════════════════════════════════
#  Part 7: Pretty Printing & Visualization
# ════════════════════════════════════════════════════════════════════

def print_formula_tree(formula: HFormula, indent: int = 0):
    """Print H-LTL formula as an indented tree."""
    prefix = "  " * indent
    if formula.prop:
        meta_str = ""
        if formula.meta:
            meta_str = f"  [{', '.join(f'{k}={v}' for k,v in formula.meta.items())}]"
        print(f"{prefix}ATOM: {formula.prop}{meta_str}")
    else:
        print(f"{prefix}{formula.op.name}:")
        for child in formula.children:
            print_formula_tree(child, indent + 1)


def print_hierarchy(hierarchy: HierarchyGraph):
    """Print the task hierarchy as an indented tree."""
    def _print_node(node, indent=0):
        task = hierarchy.graph.nodes[node]['task']
        prefix = "  " * indent
        print(f"{prefix}[L{task.level}] {task.name}  "
              f"agents={task.agent_types}  region={task.region}  "
              f"dur={task.duration_est}s")
        for child in hierarchy.get_children(node):
            _print_node(child, indent + 1)

    if hierarchy.root:
        _print_node(hierarchy.root)


# ════════════════════════════════════════════════════════════════════
#  Main: Demonstrate all examples
# ════════════════════════════════════════════════════════════════════

if __name__ == '__main__':
    print("=" * 70)
    print("H-LTL Language Specification for Multi-Agent Lunar Exploration")
    print("=" * 70)

    # Example 1
    print("\n── Example 1: Simple Two-Robot Survey ──")
    f1, d1 = example_1_simple_survey()
    print(f"\nTop-level formula:\n  {f1}")
    print(f"\nDecomposition:\n  {d1}")
    print(f"\nAtomic tasks: {hltl_to_task_list(f1)}")
    print(f"Precedence edges: {hltl_to_precedence_edges(f1)}")

    # Example 2
    print("\n── Example 2: Multi-Phase 4-Robot Mission ──")
    f2, d2 = example_2_multi_phase_mission()
    print(f"\nTop-level formula:\n  {f2}")
    print(f"\nDecomposition:\n  {d2}")
    print(f"\nAtomic tasks: {hltl_to_task_list(f2)}")
    print(f"Precedence edges: {hltl_to_precedence_edges(f2)}")

    # Example 3
    print("\n── Example 3: Iterative Monitoring ──")
    f3, d3 = example_3_iterative_monitoring()
    print(f"\nTop-level formula:\n  {f3}")
    print(f"\nDecomposition:\n  {d3}")

    # Full mission spec
    print("\n── Full Lunar Mission Specification ──")
    spec = LunarMissionSpec()
    spec.define_mission()
    print(f"\nMission formula:\n  {spec.mission_formula}")
    print(f"\nSafety constraints:")
    for sc in spec.safety_constraints:
        print(f"  {sc}")
    print(f"\nTask hierarchy:")
    print_hierarchy(spec.task_hierarchy)
    print(f"\nDecomposition sets: {spec.get_decomposition_sets()}")
    print(f"\nLeaf tasks: {[t.name for t in spec.task_hierarchy.get_leaf_tasks()]}")
    print(f"Leaf DAG edges: {list(spec.get_leaf_spec_network().edges())}")
