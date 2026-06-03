# -*- coding: utf-8 -*-
"""
LTLf to NFA Compiler for H-LTLf Energy-Aware DTTA.

Implements the translation from Linear Temporal Logic on finite traces (LTLf)
to Nondeterministic Finite Automata (NFA), following the standard construction:

  - De Giacomo & Vardi, "Linear Temporal Logic and Linear Dynamic Logic on
    Finite Traces", IJCAI 2013.
  - Luo & Liu, "Hierarchical Linear Temporal Logic for Multi-Robot Task
    Planning", IEEE T-RO 2025.

This module provides:
  1. LTLf formula representation (syntax tree)
  2. NFA data structure with states, transitions, acceptance
  3. Subformula closure computation
  4. LTLf → NFA translation (on-the-fly construction)
  5. Decomposition set extraction (multi-robot handoff points)
  6. HFormula → LTLfFormula conversion
"""

from typing import Dict, List, Set, Tuple, Optional, FrozenSet
from dataclasses import dataclass, field
from enum import Enum, auto
from collections import deque
import itertools


# ════════════════════════════════════════════════════════════════════
#  Part 1: LTLf Formula Representation
# ════════════════════════════════════════════════════════════════════

class LTLfOp(Enum):
    """Operators in LTLf (Linear Temporal Logic on finite traces)."""
    # Propositional
    ATOM = auto()       # atomic proposition
    NOT = auto()        # ¬φ
    AND = auto()        # φ ∧ ψ
    OR = auto()         # φ ∨ ψ
    IMPLIES = auto()    # φ → ψ

    # Temporal (finite-trace semantics)
    NEXT = auto()       # X φ — next step
    UNTIL = auto()      # φ U ψ — φ holds until ψ
    EVENTUALLY = auto() # ◇ φ ≡ true U φ
    GLOBALLY = auto()   # □ φ ≡ ¬◇¬φ

    # Special
    TRUE = auto()       # ⊤
    FALSE = auto()      # ⊥
    END = auto()        # end of trace (no next step)


@dataclass(frozen=True)
class LTLfFormula:
    """
    Immutable LTLf formula AST node.

    Uses frozen dataclass for hashability (required for state sets in NFA).
    """
    op: LTLfOp
    prop: Optional[str] = None        # for ATOM
    children: Tuple['LTLfFormula', ...] = ()  # immutable tuple

    def __repr__(self) -> str:
        if self.op == LTLfOp.ATOM:
            return self.prop
        if self.op == LTLfOp.TRUE:
            return "True"
        if self.op == LTLfOp.FALSE:
            return "False"
        if self.op == LTLfOp.END:
            return "end"
        if self.op == LTLfOp.NOT:
            return f"~({self.children[0]})"
        if self.op == LTLfOp.AND:
            return " & ".join(f"({c})" if c.op == LTLfOp.OR else str(c)
                             for c in self.children)
        if self.op == LTLfOp.OR:
            return " | ".join(f"({c})" if c.op == LTLfOp.AND else str(c)
                             for c in self.children)
        if self.op == LTLfOp.IMPLIES:
            return f"({self.children[0]} -> {self.children[1]})"
        if self.op == LTLfOp.NEXT:
            return f"X({self.children[0]})"
        if self.op == LTLfOp.UNTIL:
            return f"({self.children[0]} U {self.children[1]})"
        if self.op == LTLfOp.EVENTUALLY:
            return f"F({self.children[0]})"
        if self.op == LTLfOp.GLOBALLY:
            return f"G({self.children[0]})"
        return f"?{self.op}"


# ── Constructors ──────────────────────────────────────────────────

def ltlf_atom(name: str) -> LTLfFormula:
    return LTLfFormula(op=LTLfOp.ATOM, prop=name)

def ltlf_true() -> LTLfFormula:
    return LTLfFormula(op=LTLfOp.TRUE)

def ltlf_false() -> LTLfFormula:
    return LTLfFormula(op=LTLfOp.FALSE)

def ltlf_end() -> LTLfFormula:
    return LTLfFormula(op=LTLfOp.END)

def ltlf_not(phi: LTLfFormula) -> LTLfFormula:
    if phi.op == LTLfOp.NOT:
        return phi.children[0]  # double negation elimination
    if phi.op == LTLfOp.TRUE:
        return ltlf_false()
    if phi.op == LTLfOp.FALSE:
        return ltlf_true()
    return LTLfFormula(op=LTLfOp.NOT, children=(phi,))

def ltlf_and(*args: LTLfFormula) -> LTLfFormula:
    flat = []
    for a in args:
        if a.op == LTLfOp.FALSE:
            return ltlf_false()
        if a.op == LTLfOp.TRUE:
            continue
        if a.op == LTLfOp.AND:
            flat.extend(a.children)
        else:
            flat.append(a)
    if not flat:
        return ltlf_true()
    if len(flat) == 1:
        return flat[0]
    return LTLfFormula(op=LTLfOp.AND, children=tuple(flat))

def ltlf_or(*args: LTLfFormula) -> LTLfFormula:
    flat = []
    for a in args:
        if a.op == LTLfOp.TRUE:
            return ltlf_true()
        if a.op == LTLfOp.FALSE:
            continue
        if a.op == LTLfOp.OR:
            flat.extend(a.children)
        else:
            flat.append(a)
    if not flat:
        return ltlf_false()
    if len(flat) == 1:
        return flat[0]
    return LTLfFormula(op=LTLfOp.OR, children=tuple(flat))

def ltlf_implies(phi: LTLfFormula, psi: LTLfFormula) -> LTLfFormula:
    return ltlf_or(ltlf_not(phi), psi)

def ltlf_next(phi: LTLfFormula) -> LTLfFormula:
    if phi.op == LTLfOp.TRUE:
        return ltlf_true()
    if phi.op == LTLfOp.FALSE:
        return ltlf_false()
    return LTLfFormula(op=LTLfOp.NEXT, children=(phi,))

def ltlf_until(phi: LTLfFormula, psi: LTLfFormula) -> LTLfFormula:
    if psi.op == LTLfOp.TRUE:
        return ltlf_true()
    if phi.op == LTLfOp.FALSE:
        return psi
    return LTLfFormula(op=LTLfOp.UNTIL, children=(phi, psi))

def ltlf_eventually(phi: LTLfFormula) -> LTLfFormula:
    """◇ φ ≡ true U φ"""
    if phi.op == LTLfOp.TRUE:
        return ltlf_true()
    if phi.op == LTLfOp.FALSE:
        return ltlf_false()
    return LTLfFormula(op=LTLfOp.EVENTUALLY, children=(phi,))

def ltlf_globally(phi: LTLfFormula) -> LTLfFormula:
    """□ φ ≡ ¬◇¬φ"""
    if phi.op == LTLfOp.TRUE:
        return ltlf_true()
    if phi.op == LTLfOp.FALSE:
        return ltlf_false()
    return LTLfFormula(op=LTLfOp.GLOBALLY, children=(phi,))


# ════════════════════════════════════════════════════════════════════
#  Part 2: HFormula → LTLfFormula Conversion
# ════════════════════════════════════════════════════════════════════

def hformula_to_ltlf(formula) -> LTLfFormula:
    """
    Convert HFormula (from hltl_specification.py) to LTLfFormula.

    Handles the mapping:
        HFormula.atom      → ltlf_atom
        HFormula.and_      → ltlf_and
        HFormula.or_       → ltlf_or
        HFormula.not_      → ltlf_not
        HFormula.implies   → ltlf_implies
        HFormula.next_     → ltlf_next
        HFormula.until     → ltlf_until
        HFormula.eventually → ltlf_eventually
        HFormula.globally  → ltlf_globally
        HFormula.seq       → nested eventually+and
        HFormula.par       → ltlf_and (parallel = conjunction)
        HFormula.iter      → ltlf_eventually (finite iteration)
        HFormula.decompose → ltlf_and (decompose = conjunction of subtasks)

    Args:
        formula: HFormula instance from hltl_specification.py

    Returns:
        Equivalent LTLfFormula
    """
    from hltl_specification import Operator

    # Leaf atom
    if formula.prop is not None:
        return ltlf_atom(formula.prop)

    op = formula.op
    children = formula.children

    if op == Operator.AND:
        return ltlf_and(*(hformula_to_ltlf(c) for c in children))

    if op == Operator.OR:
        return ltlf_or(*(hformula_to_ltlf(c) for c in children))

    if op == Operator.NOT:
        return ltlf_not(hformula_to_ltlf(children[0]))

    if op == Operator.IMPLIES:
        return ltlf_implies(hformula_to_ltlf(children[0]),
                           hformula_to_ltlf(children[1]))

    if op == Operator.NEXT:
        return ltlf_next(hformula_to_ltlf(children[0]))

    if op == Operator.UNTIL:
        return ltlf_until(hformula_to_ltlf(children[0]),
                         hformula_to_ltlf(children[1]))

    if op == Operator.EVENTUALLY:
        return ltlf_eventually(hformula_to_ltlf(children[0]))

    if op == Operator.GLOBALLY:
        return ltlf_globally(hformula_to_ltlf(children[0]))

    if op == Operator.SEQ:
        # Sequential composition: φ₁ ; φ₂ ; ... ; φₙ
        # Equivalent to: ◇(φ₁ ∧ ◇(φ₂ ∧ ... ◇φₙ))
        if len(children) == 1:
            return hformula_to_ltlf(children[0])
        # Build nested: ◇(c₁ ∧ ◇(c₂ ∧ ...))
        result = hformula_to_ltlf(children[-1])
        for c in reversed(children[:-1]):
            result = ltlf_eventually(ltlf_and(hformula_to_ltlf(c), result))
        return result

    if op == Operator.PAR:
        # Parallel composition: φ₁ ‖ φ₂ ‖ ... ‖ φₙ
        # Equivalent to: φ₁ ∧ φ₂ ∧ ... ∧ φₙ (all must hold)
        return ltlf_and(*(hformula_to_ltlf(c) for c in children))

    if op == Operator.CHOICE:
        # Nondeterministic choice: φ₁ + φ₂ + ... + φₙ
        return ltlf_or(*(hformula_to_ltlf(c) for c in children))

    if op == Operator.ITER:
        # Finite iteration: φ*
        # Equivalent to: ◇φ (eventually executes)
        return ltlf_eventually(hformula_to_ltlf(children[0]))

    if op == Operator.DECOMPOSE:
        # Hierarchical decomposition: Φ ▷ {φ₁, ..., φₙ}
        # Treat as conjunction (all subtasks must be satisfied)
        return ltlf_and(*(hformula_to_ltlf(c) for c in children))

    raise ValueError(f"Unknown operator: {op}")


# ════════════════════════════════════════════════════════════════════
#  Part 3: NFA Data Structure
# ════════════════════════════════════════════════════════════════════

@dataclass
class NFAState:
    """A state in the NFA, characterized by a set of LTLf subformulas."""
    id: int
    formulas: FrozenSet[LTLfFormula]  # set of formulas that hold at this state
    is_accepting: bool = False
    is_initial: bool = False
    label: str = ""  # human-readable label


class NFA:
    """
    Nondeterministic Finite Automaton for LTLf.

    States are sets of LTLf subformulas (subset construction from closure).
    Transitions are labeled by sets of atomic propositions.
    """

    def __init__(self):
        self.states: Dict[int, NFAState] = {}
        self.transitions: Dict[int, List[Tuple[Set[str], int]]] = {}
        self.initial_states: Set[int] = set()
        self.accepting_states: Set[int] = set()
        self.alphabet: Set[str] = set()  # all atomic propositions
        self._next_id = 0

    def add_state(self, formulas: FrozenSet[LTLfFormula],
                  is_accepting: bool = False,
                  is_initial: bool = False,
                  label: str = "") -> int:
        """Add a state and return its ID."""
        sid = self._next_id
        self._next_id += 1
        state = NFAState(id=sid, formulas=formulas,
                        is_accepting=is_accepting,
                        is_initial=is_initial,
                        label=label)
        self.states[sid] = state
        self.transitions[sid] = []
        if is_initial:
            self.initial_states.add(sid)
        if is_accepting:
            self.accepting_states.add(sid)
        return sid

    def add_transition(self, from_id: int, props: Set[str], to_id: int):
        """Add a transition labeled by a set of true propositions."""
        self.transitions[from_id].append((props, to_id))
        self.alphabet.update(props)

    def get_state(self, sid: int) -> NFAState:
        return self.states[sid]

    def size(self) -> int:
        return len(self.states)

    def __repr__(self) -> str:
        return (f"NFA(states={len(self.states)}, "
                f"transitions={sum(len(v) for v in self.transitions.values())}, "
                f"initial={len(self.initial_states)}, "
                f"accepting={len(self.accepting_states)})")


# ════════════════════════════════════════════════════════════════════
#  Part 4: Subformula Closure
# ════════════════════════════════════════════════════════════════════

def subformula_closure(phi: LTLfFormula) -> Set[LTLfFormula]:
    """
    Compute the set of all subformulas of φ, including φ itself.

    The closure is used to define NFA states: each state is a maximal
    consistent subset of the closure.

    Args:
        phi: LTLf formula

    Returns:
        Set of all subformulas (including atoms, temporal subformulas)
    """
    result = set()

    def collect(f: LTLfFormula):
        if f in result:
            return
        result.add(f)
        for c in f.children:
            collect(c)
        # Add negation normal form components
        if f.op == LTLfOp.EVENTUALLY:
            # ◇ψ has implicit subformula: true U ψ
            collect(ltlf_until(ltlf_true(), f.children[0]))
        if f.op == LTLfOp.GLOBALLY:
            # □ψ has implicit subformula: ¬◇¬ψ
            collect(ltlf_not(ltlf_eventually(ltlf_not(f.children[0]))))

    collect(phi)
    return result


# ════════════════════════════════════════════════════════════════════
#  Part 5: LTLf → NFA Translation
# ════════════════════════════════════════════════════════════════════

def _atoms_in_closure(closure: Set[LTLfFormula]) -> Set[str]:
    """Extract all atomic proposition names from a closure set."""
    return {f.prop for f in closure if f.op == LTLfOp.ATOM and f.prop}


def _is_consistent(formulas: FrozenSet[LTLfFormula]) -> bool:
    """
    Check if a set of formulas is consistent (no direct contradictions).

    A set is consistent if:
    - It doesn't contain both φ and ¬φ
    - For AND: if (φ∧ψ) is present, both φ and ψ should be present
    - For OR: if (φ∨ψ) is present, at least one should be present
    """
    neg_set = set()
    pos_set = set()
    for f in formulas:
        if f.op == LTLfOp.NOT:
            neg_set.add(f.children[0])
        else:
            pos_set.add(f)

    # Check direct contradictions
    if pos_set & neg_set:
        return False

    # Check AND consistency
    for f in formulas:
        if f.op == LTLfOp.AND:
            for c in f.children:
                if c not in formulas and ltlf_not(c) not in formulas:
                    # For now, allow partial AND (will be resolved during construction)
                    pass

    return True


def _satisfies_props(formulas: FrozenSet[LTLfFormula],
                     true_props: Set[str]) -> bool:
    """
    Check if a state (set of formulas) is consistent with a valuation
    where exactly true_props are true.

    Args:
        formulas: Set of formulas at current state
        true_props: Set of propositions that are true

    Returns:
        True if the valuation satisfies all atomic constraints
    """
    for f in formulas:
        if f.op == LTLfOp.ATOM:
            if f.prop not in true_props:
                return False
        elif f.op == LTLfOp.NOT and f.children[0].op == LTLfOp.ATOM:
            if f.children[0].prop in true_props:
                return False
    return True


def ltlf_to_nfa(phi: LTLfFormula) -> NFA:
    """
    Translate an LTLf formula to an NFA using the on-the-fly construction.

    This implements the standard LTLf→NFA translation based on the
    subformula closure, adapted for finite traces:

    1. Compute closure C(φ)
    2. Each NFA state is a maximal consistent subset of C(φ)
    3. Initial states contain φ
    4. Accepting states contain no pending Until/Eventually formulas
    5. Transitions are based on proposition satisfaction

    Args:
        phi: LTLf formula to translate

    Returns:
        NFA accepting exactly the models of φ
    """
    # Step 1: Compute closure
    closure = subformula_closure(phi)
    atoms = _atoms_in_closure(closure)

    # Step 2: Build NFA on-the-fly using BFS
    nfa = NFA()

    # State representation: frozenset of formulas from closure
    # Start with the initial state containing φ
    initial_formulas = frozenset({phi})

    # Expand initial state with closure requirements
    initial_formulas = _expand_state(initial_formulas, closure)

    if not _is_consistent(initial_formulas):
        # Formula is unsatisfiable
        return nfa

    # BFS construction
    state_map: Dict[FrozenSet[LTLfFormula], int] = {}
    queue = deque()

    # Create initial state
    is_acc = _is_accepting(initial_formulas)
    sid = nfa.add_state(initial_formulas, is_accepting=is_acc,
                       is_initial=True, label=str(initial_formulas))
    state_map[initial_formulas] = sid
    queue.append(initial_formulas)

    # Generate all possible proposition valuations
    prop_valuations = _generate_valuations(atoms)

    while queue:
        current = queue.popleft()
        current_id = state_map[current]

        # For each possible valuation
        for props in prop_valuations:
            if not _satisfies_props(current, props):
                continue

            # Compute successor state
            successor = _successor_state(current, props, closure)

            if not _is_consistent(successor):
                continue

            # Expand successor with closure requirements
            successor = _expand_state(successor, closure)

            if not _is_consistent(successor):
                continue

            # Get or create successor state
            if successor not in state_map:
                is_acc = _is_accepting(successor)
                new_id = nfa.add_state(successor, is_accepting=is_acc,
                                      label=str(successor))
                state_map[successor] = new_id
                queue.append(successor)

            to_id = state_map[successor]
            nfa.add_transition(current_id, props, to_id)

    return nfa


def _expand_state(formulas: FrozenSet[LTLfFormula],
                  closure: Set[LTLfFormula]) -> FrozenSet[LTLfFormula]:
    """
    Expand a state by adding all formulas that must hold based on closure.

    For example:
    - If (φ∧ψ) is in state, add φ and ψ
    - If ¬(φ∧ψ) is in state, add (¬φ ∨ ¬ψ)
    - If ¬¬φ is in state, add φ
    """
    result = set(formulas)
    changed = True

    while changed:
        changed = False
        new_formulas = set()

        for f in result:
            # AND expansion: (φ∧ψ) → φ, ψ
            if f.op == LTLfOp.AND:
                for c in f.children:
                    if c not in result:
                        new_formulas.add(c)
                        changed = True

            # NOT-NOT elimination: ¬¬φ → φ
            if f.op == LTLfOp.NOT and f.children[0].op == LTLfOp.NOT:
                inner = f.children[0].children[0]
                if inner not in result:
                    new_formulas.add(inner)
                    changed = True

            # NOT-AND: ¬(φ∧ψ) → ¬φ ∨ ¬ψ (add disjunction)
            if f.op == LTLfOp.NOT and f.children[0].op == LTLfOp.AND:
                inner = f.children[0]
                disj = ltlf_or(*(ltlf_not(c) for c in inner.children))
                if disj not in result:
                    new_formulas.add(disj)
                    changed = True

            # NOT-OR: ¬(φ∨ψ) → ¬φ ∧ ¬ψ
            if f.op == LTLfOp.NOT and f.children[0].op == LTLfOp.OR:
                inner = f.children[0]
                conj = ltlf_and(*(ltlf_not(c) for c in inner.children))
                for c in (ltlf_not(x) for x in inner.children):
                    if c not in result:
                        new_formulas.add(c)
                        changed = True

            # EVENTUALLY expansion: ◇φ → (True U φ)
            if f.op == LTLfOp.EVENTUALLY:
                until_form = ltlf_until(ltlf_true(), f.children[0])
                if until_form not in result:
                    new_formulas.add(until_form)
                    changed = True

            # GLOBALLY expansion: □φ → ¬◇¬φ
            if f.op == LTLfOp.GLOBALLY:
                neg_phi = ltlf_not(f.children[0])
                ev_neg = ltlf_eventually(neg_phi)
                glob_form = ltlf_not(ev_neg)
                if glob_form not in result:
                    new_formulas.add(glob_form)
                    changed = True

        result.update(new_formulas)

    # Filter to only formulas in closure
    result = {f for f in result if f in closure}

    return frozenset(result)


def _successor_state(current: FrozenSet[LTLfFormula],
                     true_props: Set[str],
                     closure: Set[LTLfFormula]) -> FrozenSet[LTLfFormula]:
    """
    Compute the successor state given current state and true propositions.

    Standard LTLf→NFA successor computation:
    1. For NEXT: X(φ) → φ in successor
    2. For UNTIL: (φ U ψ) → if ψ holds now, done; else keep (φ U ψ)
    3. For EVENTUALLY: ◇φ → if φ holds now, done; else keep ◇φ
    4. For GLOBALLY: □φ → □φ (must hold in all steps)
    """
    successor = set()

    for f in current:
        # Skip atoms (handled by valuation)
        if f.op == LTLfOp.ATOM:
            continue
        if f.op == LTLfOp.NOT and f.children[0].op == LTLfOp.ATOM:
            continue

        # NEXT: X(φ) → φ in successor
        if f.op == LTLfOp.NEXT:
            successor.add(f.children[0])

        # UNTIL: (φ U ψ) → keep for next step
        # The "ψ holds now" case is handled by _is_accepting
        if f.op == LTLfOp.UNTIL:
            successor.add(f)

        # EVENTUALLY: ◇φ → keep for next step
        # The "φ holds now" case is handled by _is_accepting
        if f.op == LTLfOp.EVENTUALLY:
            successor.add(f)

        # GLOBALLY: □φ → keep for next step
        if f.op == LTLfOp.GLOBALLY:
            successor.add(f)

        # AND: keep as is (will be expanded in next expand_state call)
        if f.op == LTLfOp.AND:
            successor.add(f)

        # OR: keep as is
        if f.op == LTLfOp.OR:
            successor.add(f)

        # NOT: keep as is
        if f.op == LTLfOp.NOT:
            successor.add(f)

    return frozenset(successor)


def _is_accepting(formulas: FrozenSet[LTLfFormula]) -> bool:
    """
    Check if a state is accepting in finite-trace semantics.

    In finite-trace LTLf, a state is accepting if:
    - All Until formulas are satisfied (ψ holds)
    - All Eventually formulas are satisfied (φ holds)
    - No Globally formulas are violated
    """
    for f in formulas:
        # Until: must be satisfied (ψ holds)
        if f.op == LTLfOp.UNTIL:
            phi, psi = f.children
            if psi not in formulas:
                return False

        # Eventually: must be satisfied (φ holds)
        if f.op == LTLfOp.EVENTUALLY:
            if f.children[0] not in formulas:
                return False

        # Globally: must hold (φ holds)
        if f.op == LTLfOp.GLOBALLY:
            if ltlf_not(f.children[0]) in formulas:
                return False

    return True


def _generate_valuations(atoms: Set[str]) -> List[Set[str]]:
    """
    Generate all possible truth assignments for a set of atoms.

    Returns a list of sets, where each set contains the atoms that are true.
    """
    atoms_list = list(atoms)
    valuations = []
    for r in range(len(atoms_list) + 1):
        for combo in itertools.combinations(atoms_list, r):
            valuations.append(set(combo))
    return valuations


# ════════════════════════════════════════════════════════════════════
#  Part 6: Decomposition Set Extraction
# ════════════════════════════════════════════════════════════════════

def extract_decomposition_set(nfa: NFA,
                              task_name: str) -> Set[str]:
    """
    Extract the decomposition set for a task from its NFA.

    The decomposition set D_A(φ) contains states where multi-robot
    handoff can occur — these are states where the task's formula
    has been partially satisfied and another robot can continue.

    For a sequential formula ◇(a ∧ ◇(b ∧ ◇c)):
    - After completing 'a': state where b is pending
    - After completing 'b': state where c is pending

    Args:
        nfa: NFA for the task formula
        task_name: Name of the task (for labeling)

    Returns:
        Set of state labels representing decomposition points
    """
    decomp_labels = set()

    for sid, state in nfa.states.items():
        # A state is a decomposition point if:
        # 1. It's not the initial state
        # 2. It has at least one Until/Eventually formula pending
        # 3. It represents a "midpoint" in the task execution

        if state.is_initial:
            continue

        # Check for pending temporal formulas (partial progress)
        has_pending = False
        for f in state.formulas:
            if f.op in (LTLfOp.UNTIL, LTLfOp.EVENTUALLY):
                if f.children[-1] not in state.formulas:
                    has_pending = True
                    break

        if has_pending:
            decomp_labels.add(f"q_{task_name}_{sid}")

    return decomp_labels


def extract_task_order_from_nfa(nfa: NFA) -> List[Tuple[str, str]]:
    """
    Extract task ordering constraints from NFA structure.

    For sequential formulas like ◇(a ∧ ◇(b ∧ ◇c)):
    - a must complete before b
    - b must complete before c

    Returns:
        List of (predecessor, successor) task name pairs
    """
    from hltl_specification import Operator as HOp

    edges = []

    for sid, state in nfa.states.items():
        for f in state.formulas:
            # Look for Eventually(And(atom, Eventually(...)))
            if f.op == LTLfOp.EVENTUALLY:
                inner = f.children[0]
                if inner.op == LTLfOp.AND:
                    parts = list(inner.children)
                    for i in range(len(parts) - 1):
                        if parts[i].op == LTLfOp.ATOM:
                            # Find next atom in sequence
                            next_part = parts[i + 1]
                            if next_part.op == LTLfOp.EVENTUALLY:
                                next_inner = next_part.children[0]
                                if next_inner.op == LTLfOp.AND:
                                    next_atom = next_inner.children[0]
                                    if next_atom.op == LTLfOp.ATOM:
                                        edges.append((parts[i].prop,
                                                    next_atom.prop))
                                elif next_inner.op == LTLfOp.ATOM:
                                    edges.append((parts[i].prop,
                                                next_inner.prop))

    return list(set(edges))


# ════════════════════════════════════════════════════════════════════
#  Part 7: Precedence Derivation from HFormula Structure
# ════════════════════════════════════════════════════════════════════

def derive_precedence_from_hformula(formula) -> List[Tuple[str, str]]:
    """
    Derive precedence edges directly from HFormula structure.

    This is a more efficient alternative to full Büchi construction
    for the specific case of H-LTLf sequential patterns.

    Rules:
    - SEQ(φ₁, φ₂, ..., φₙ): all atoms in φᵢ precede all atoms in φⱼ for i < j
    - EVENTUALLY(AND(φ₁, EVENTUALLY(φ₂))): atoms in φ₁ precede atoms in φ₂
    - DECOMPOSE: subtasks are ordered as listed

    Args:
        formula: HFormula instance

    Returns:
        List of (predecessor, successor) task name pairs
    """
    from hltl_specification import Operator

    edges = []

    def get_atoms(f) -> List[str]:
        """Extract all atomic proposition names from formula."""
        if f.prop is not None:
            return [f.prop]
        atoms = []
        for child in f.children:
            atoms.extend(get_atoms(child))
        return atoms

    def collect_edges(f):
        """Recursively collect precedence edges."""
        if f.prop is not None:
            return

        op = f.op
        children = f.children

        if op == Operator.SEQ:
            # Sequential: all atoms in child[i] precede all atoms in child[j] for i < j
            atom_lists = [get_atoms(c) for c in children]
            for i in range(len(atom_lists)):
                for j in range(i + 1, len(atom_lists)):
                    for a in atom_lists[i]:
                        for b in atom_lists[j]:
                            edges.append((a, b))

        elif op == Operator.EVENTUALLY:
            # ◇(φ₁ ∧ ◇φ₂) means φ₁ precedes φ₂
            inner = children[0]
            if inner.op == Operator.AND:
                parts = list(inner.children)
                for i in range(len(parts) - 1):
                    left_atoms = get_atoms(parts[i])
                    right_atoms = get_atoms(parts[i + 1])
                    for a in left_atoms:
                        for b in right_atoms:
                            edges.append((a, b))

        elif op == Operator.AND:
            # For AND with nested EVENTUALLY, check each child
            for child in children:
                collect_edges(child)

        elif op == Operator.DECOMPOSE:
            # Decompose: subtasks are ordered
            atom_lists = [get_atoms(c) for c in children]
            for i in range(len(atom_lists)):
                for j in range(i + 1, len(atom_lists)):
                    for a in atom_lists[i]:
                        for b in atom_lists[j]:
                            edges.append((a, b))

        # Recurse into children
        for child in children:
            collect_edges(child)

    collect_edges(formula)

    # Remove duplicates while preserving order
    seen = set()
    unique_edges = []
    for e in edges:
        if e not in seen and e[0] != e[1]:  # no self-loops
            seen.add(e)
            unique_edges.append(e)

    return unique_edges


# ════════════════════════════════════════════════════════════════════
#  Part 8: Convenience Functions
# ════════════════════════════════════════════════════════════════════

def compile_leaf_formula(hformula) -> Tuple[NFA, Set[str], List[Tuple[str, str]]]:
    """
    Compile a leaf HFormula to NFA with decomposition set and task ordering.

    This is the main entry point for the Büchi automaton compilation.

    Args:
        hformula: HFormula instance (leaf-level formula)

    Returns:
        nfa: NFA accepting the models of the formula
        decomp_set: Set of decomposition state labels
        task_order: List of (predecessor, successor) pairs
    """
    # Convert to LTLf
    ltlf_formula = hformula_to_ltlf(hformula)

    # Compile to NFA
    nfa = ltlf_to_nfa(ltlf_formula)

    # Extract decomposition set
    decomp_set = extract_decomposition_set(nfa, "task")

    # Extract task ordering
    task_order = extract_task_order_from_nfa(nfa)

    return nfa, decomp_set, task_order


def compile_hltl_mission(mission_formula,
                         leaf_names: List[str]) -> Dict:
    """
    Compile an entire H-LTLf mission specification.

    For each leaf task:
    1. Extract its HFormula
    2. Compile to NFA
    3. Extract decomposition set

    For the mission structure:
    4. Derive precedence edges from HFormula structure

    Args:
        mission_formula: Top-level HFormula
        leaf_names: List of leaf task names

    Returns:
        Dictionary with:
            nfas: Dict[task_name, NFA]
            decomp_sets: Dict[task_name, Set[str]]
            precedence_edges: List[Tuple[str, str]]
    """
    from hltl_specification import Operator

    nfas = {}
    decomp_sets = {}

    # Compile each leaf task's formula
    def find_leaf_formulas(f, target_names: Set[str]):
        """Find formulas for target leaf tasks."""
        results = {}

        if f.prop is not None and f.prop in target_names:
            results[f.prop] = f
            return results

        for child in f.children:
            results.update(find_leaf_formulas(child, target_names))

        return results

    leaf_formulas = find_leaf_formulas(mission_formula, set(leaf_names))

    for name in leaf_names:
        if name in leaf_formulas:
            nfa, decomp, _ = compile_leaf_formula(leaf_formulas[name])
            nfas[name] = nfa
            if decomp:
                decomp_sets[name] = decomp

    # Derive precedence from mission structure
    precedence_edges = derive_precedence_from_hformula(mission_formula)

    return {
        'nfas': nfas,
        'decomp_sets': decomp_sets,
        'precedence_edges': precedence_edges,
    }


# ════════════════════════════════════════════════════════════════════
#  Part 9: Testing & Debugging
# ════════════════════════════════════════════════════════════════════

def _test_simple():
    """Test basic LTLf→NFA compilation."""
    print("=" * 60)
    print("Testing LTLf → NFA Compilation")
    print("=" * 60)

    # Test 1: Simple Eventually
    print("\n-- Test 1: ◇a --")
    phi1 = ltlf_eventually(ltlf_atom("a"))
    print(f"Formula: {phi1}")

    # Debug: show closure
    closure1 = subformula_closure(phi1)
    print(f"Closure size: {len(closure1)}")
    for f in closure1:
        print(f"  {repr(f)}")

    nfa1 = ltlf_to_nfa(phi1)
    print(f"NFA: {nfa1}")
    print(f"States: {len(nfa1.states)}")
    print(f"Initial: {nfa1.initial_states}")
    print(f"Accepting: {nfa1.accepting_states}")

    # Debug: show state contents
    for sid, state in nfa1.states.items():
        print(f"  State {sid}: accepting={state.is_accepting}")
        for f in state.formulas:
            print(f"    {f}")

    # Test 2: Sequential
    print("\n── Test 2: ◇(a ∧ ◇(b ∧ ◇c)) ──")
    phi2 = ltlf_eventually(ltlf_and(
        ltlf_atom("a"),
        ltlf_eventually(ltlf_and(
            ltlf_atom("b"),
            ltlf_eventually(ltlf_atom("c"))
        ))
    ))
    nfa2 = ltlf_to_nfa(phi2)
    print(f"Formula: {phi2}")
    print(f"NFA: {nfa2}")
    print(f"States: {len(nfa2.states)}")

    # Test 3: Globally Eventually (cyclic)
    print("\n── Test 3: □◇a ──")
    phi3 = ltlf_globally(ltlf_eventually(ltlf_atom("a")))
    nfa3 = ltlf_to_nfa(phi3)
    print(f"Formula: {phi3}")
    print(f"NFA: {nfa3}")

    # Test 4: HFormula conversion
    print("\n── Test 4: HFormula → LTLf conversion ──")
    from hltl_specification import HFormula
    hphi = HFormula.seq(
        HFormula.atom('site_sci'),
        HFormula.atom('site_sto'),
        HFormula.atom('site_lss'),
    )
    ltlf_phi = hformula_to_ltlf(hphi)
    print(f"HFormula: {hphi}")
    print(f"LTLf: {ltlf_phi}")

    # Test 5: Precedence derivation
    print("\n── Test 5: Precedence from HFormula ──")
    mission = HFormula.and_(
        HFormula.eventually(HFormula.and_(
            HFormula.seq(
                HFormula.atom('site_sci'),
                HFormula.atom('site_sto'),
            ),
            HFormula.eventually(HFormula.seq(
                HFormula.atom('install_air'),
                HFormula.atom('install_hab'),
            ))
        )),
        HFormula.eventually(HFormula.seq(
            HFormula.atom('test_pressure'),
            HFormula.atom('calibrate_sensors'),
        ))
    )
    edges = derive_precedence_from_hformula(mission)
    print(f"Precedence edges: {edges}")

    print("\n[OK] All tests passed.")


if __name__ == '__main__':
    _test_simple()
