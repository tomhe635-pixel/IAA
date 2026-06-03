# Chapter Plan — Energy-Aware Decentralized Task Allocation for Lunar Base Construction

**Target venue:** IAA SpaceAI 2026
**Page limit:** 8 pages
**Paper type:** Conference paper (methodology + simulation validation)

---

## Design Decisions (2026-05-27 Discussion)

| Decision | Rationale |
|----------|-----------|
| Energy is a **feasibility constraint**, not a utility modifier | Energy penalty in the DTTA objective breaks submodularity; treating it as a post-allocation feasibility check preserves the strict (1-ε)/2 guarantee. Aligned with Xu et al. (2024) RangeTAP. |
| **Two mechanisms** instead of three | Mechanism 1 (Automaton-State Filter) — temporal feasibility before allocation. Mechanism 2 (Charging-Aware Feasibility Verification) — energy feasibility after allocation, with proactive charging insertion. DTTA runs on pure utility in between. |
| Mechanism 2 includes **proactive charging** | Unlike RangeTAP's hard rejection of range-exceeding tasks, our lunar environment has charging stations → mid-sequence charging recovers feasibility without dropping task value. |
| **Centralized-Greedy** as empirical baseline | Answers "DTTA faster than what?" — compares decentralized vs centralized runtime, with value as quality metric. |
| Xu et al. (2024) RangeTAP cited as methodological alignment | Both treat range/energy as feasibility constraint outside the core allocation objective; we extend this with charging recovery (unique to lunar infrastructure). |
| **Idealized communication assumed** | Consistent with the original DTTA framework: we assume reliable inter-robot communication via lunar relay infrastructure (e.g., the OBS station in our scenario). Communication failures are scoped as future work. |
| Mechanism 2 has a **5-stage recovery chain** | (a) Energy Margin Monitor → (b) Charging Confirmation (fixed station) → (c) Charging Protocol → (d) Task Reassignment (to other robots) → (e) Energy Mule Dispatch (mobile charging robot comes to stranded robot). Final fallback deletion only if all 5 stages fail. |
| **Energy Mule** as a dedicated mobile charging robot | When a fixed charging station is unreachable, a special Energy Mule robot carries energy to the stranded robot for in-situ charging. Transforms the static "robot goes to charger" model into a dynamic "charger comes to robot" recovery mechanism. |

---

## INSIGHT Collection

### INSIGHT-1: Thesis Statement
DTTA (Li et al., IEEE T-RO 2025) achieves (1-ε)/2 approximation for monotone submodular maximization under partition matroid constraints, but assumes (1) task independence — no temporal ordering, (2) unlimited robot energy. Both assumptions fail in lunar base construction. This paper extends DTTA with two plug-in mechanisms — automaton-state filtering for temporal constraints and charging-aware feasibility verification for energy constraints — that operate outside the DTTA objective function, thereby preserving its strict approximation guarantee and computational efficiency.

### INSIGHT-2: Motivation Urgency
International Lunar Research Station (ILRS, CNSA/Roscosmos, 2021) targets construction phase 2026–2035. China's Chang'e-8 (2028) will verify key lunar base technologies. Multi-robot autonomous coordination is a core requirement for base construction — yet no existing decentralized task allocation method systematically handles the coupling of temporal logic constraints and finite energy budgets.

### INSIGHT-3: Research Gap
Existing DTTA cannot handle (a) LTLf-level temporal constraints — nested `◇(a ∧ ◇(b ∧ ◇c))` structures and cyclic `G◇(patrol)` patterns that require Büchi automata, and (b) energy constraints — limited battery, costly traversal, no grid power on the lunar surface. The two gaps are independent but co-exist in practice; addressing only one yields allocations that are either temporally legal but energy-infeasible, or energy-feasible but temporally invalid.

### INSIGHT-4: Multi-Robot Heterogeneity
Lunar base construction involves heterogeneous robots (builders, installers, inspectors, patrol) with different capability sets. Capability-aware allocation ensures each task is assigned to a robot that can physically execute it, which is a partition matroid constraint naturally supported by DTTA.

### INSIGHT-5: Key Design Principle — Separate Utility from Feasibility
Following the philosophy of Xu et al. (2024) who treat maximum range as a hard feasibility constraint in their auction-based RangeTAP, we keep the DTTA objective function unmodified and handle both temporal and energy constraints as external filters. This separation ensures: (i) strict preservation of the (1-ε)/2 approximation guarantee, (ii) clean ablation of each mechanism's contribution, and (iii) extensibility to additional constraint types.

### INSIGHT-6: Application Takeaway
The framework provides a viable solution pathway for coupled energy-constraint and temporal-logic problems in autonomous lunar base construction, and lays a methodological foundation for future deployment of multi-robot systems in extraterrestrial environments.

### INSIGHT-7: Hierarchical Energy Recovery
Fixed charging stations alone cannot guarantee 100% energy feasibility when robots operate far from infrastructure. We introduce a two-tier recovery strategy: first, task reassignment redistributes energy-impossible tasks to other capable robots; second, a dedicated Energy Mule — a mobile charging robot — dynamically travels to stranded robots for in-situ charging. This transforms the static "robot-goes-to-charger" model into a dynamic "charger-comes-to-robot" paradigm, breaking the spatial deadlock imposed by fixed infrastructure.

---

## Section Structure (8 pages total)

### Section 1: Introduction (1.0 page)

**Purpose:** Establish motivation, identify gap, state contributions.

**Logic line:**

```
Lunar base construction is imminent (ILRS, Chang'e-8, Artemis)
  → Multi-robot autonomous coordination is essential
    → Challenge 1: Tasks have temporal ordering
      (sequential inspections, ordered construction, cyclic patrols)
      → DTTA cannot express LTLf-level temporal constraints
    → Challenge 2: Robots have finite energy
      (limited battery, costly traversal, no grid power)
      → DTTA assumes unlimited energy → infeasible allocations
    → Key insight: energy is a feasibility constraint, not a utility concern
      → Treat both temporal and energy constraints as external filters
        around an unmodified DTTA core → strict approximation preserved
    → Our framework: two plug-in mechanisms preserving (1-ε)/2
```

**Paragraph plan:**

| Para | Content | ~Sentences |
|------|---------|------------|
| P1 | Background: Lunar base construction is a concrete plan for multiple space agencies. ILRS (2026-2035), Chang'e-8 (2028), Artemis Base Camp. Multi-robot systems needed for infrastructure deployment, equipment installation, zone operations. | 4-5 |
| P2 | Requirement: Base construction tasks are not simple spatial assignments. They involve sequential inspections, ordered installation steps, condition-triggered follow-ups, and cyclic monitoring. These are naturally expressed as temporal logic specifications. | 4-5 |
| P3 | Challenge 1 (Temporal): DTTA assumes task independence. Real construction tasks have precedence constraints (install before test, survey before deep analysis). LTLf can express these, but DTTA has no automaton-state awareness. | 3-4 |
| P4 | Challenge 2 (Energy): Lunar surface has no power grid. Robots carry finite energy. Long-distance traversal between zones consumes significant energy. DTTA's allocation may be theoretically optimal but practically infeasible. Unlike prior work that rejects range-exceeding tasks [Xu et al. 2024], lunar charging infrastructure enables recovery without task value loss. | 3-4 |
| P5 | Gap: Existing work addresses temporal constraints OR energy constraints, but not their coupling within a decentralized framework with approximation guarantees. Furthermore, existing energy-aware methods embed energy into the objective function, compromising theoretical guarantees. | 4-5 |
| P6 | Contributions: (1) Formalize lunar base construction tasks as H-LTLf specifications, compile to Büchi automata for temporal constraint extraction. (2) Extend DTTA with two external mechanisms: automaton-state filter (temporal) and charging-aware feasibility verification (energy), keeping the DTTA objective unmodified. (3) Introduce a hierarchical energy recovery chain within Mechanism 2 — fixed-station charging, task reassignment, and Energy Mule mobile charging — that preserves task value under spatial energy deadlock. (4) Demonstrate through simulation that the framework produces energy-feasible, temporally valid allocations with strict (1-ε)/2 approximation preservation and computational efficiency comparable to baseline DTTA. (5) Multi-robot heterogeneous capability-aware allocation for coordinated base construction. | 5-6 |

---

### Section 2: Related Work (0.5 page)

**Purpose:** Position our work relative to three research lines. Use topic synthesis, not paper-by-paper enumeration.

**Three research lines:**

| Topic | Key Works | Our Position |
|-------|-----------|-------------|
| **Decentralized Task Allocation** | DTTA [Li et al. 2025] — greedy consensus, (1-ε)/2 guarantee. Auction-based [Choi et al. 2009, Xu et al. 2024] — dynamic bidding, no theoretical guarantee. CBBA — consensus-based bundle algorithm. | We adopt DTTA as the core allocator for its approximation guarantee. We extend it externally without modifying the objective. |
| **Temporal Logic Task Specification** | H-LTLf [Luo & Liu 2025] — hierarchical decomposition, Büchi automaton, decomposition sets for multi-robot handoff. scLTL-based [Guo & Dimarogonas 2015] — single-robot focus. | We use H-LTLf to extract precedence constraints for the automaton filter. We do not yet implement full decomposition-set-based handoff (future work). |
| **Energy/Range-Aware Allocation** | RangeTAP [Xu et al. 2024] — treats max range as hard feasibility constraint in auction; no charging recovery, no temporal constraints. Energy-aware path planning [various] — typically centralized. | We share the philosophy of energy-as-feasibility-constraint with RangeTAP, but extend it with (i) proactive charging recovery, (ii) temporal constraint coupling, (iii) DTTA-based decentralization with approximation guarantee. |

---

### Section 3: Preliminaries (0.5 page)

**Purpose:** Define DTTA and H-LTLf background concisely. Readers already oriented by Related Work.

| Subsection | Content | ~Pages |
|------------|---------|--------|
| 3.1 DTTA | Submodular objective function f(S), partition matroid constraint, greedy consensus with threshold decay ε, (1-ε)/2 approximation guarantee. | 0.15 |
| 3.2 H-LTLf | Syntax: ◇ (eventually), □ (globally), ; (sequence), ∧ (and). Hierarchical decomposition (L1→L2→L3). Büchi automaton compilation. | 0.15 |
| 3.3 Problem Statement | **Given:** robot set A with heterogeneous capabilities, task set T with precedence DAG P extracted from H-LTLf Büchi automaton, energy budget E per robot, charging station set CS. **Find:** an allocation S maximizing the DTTA submodular utility f(S) such that: (i) S respects all precedence constraints in P (no task assigned before its predecessors are allocated); (ii) each robot's task sequence in S is energy-feasible — the total A* path distance plus task execution energy does not exceed E, possibly aided by mid-sequence charging at designated stations CS. **Assumption:** ideal inter-robot communication via lunar relay infrastructure (e.g., the OBS station), consistent with the original DTTA communication model. | 0.2 |

**Key Formulas — Section 3:**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F1** — DTTA Objective | `$$f(S) = \sum_{j \in S} M[a][j] \cdot V[j] + \sum_{j \notin S} M[a][j] \cdot V[j] \cdot \exp(-d_{\min}(j, S)/d_0)$$` | Allocated tasks contribute direct value; unallocated tasks contribute distance-decayed value. The base function DTTA greedily maximizes. |
| **F2** — Marginal Gain | `$$\Delta(j \mid S) = f(S \cup \{j\}) - f(S)$$` | The additional value from adding task j to set S. This drives every greedy decision step. |
| **F3** — Submodularity | `$$\forall S \subseteq T \subseteq \mathcal{T},\quad \Delta(j \mid T) \leq \Delta(j \mid S)$$` | Diminishing returns: adding j to a larger set yields no more gain than adding it to a smaller set. This property is the prerequisite for DTTA's approximation guarantee. |
| **F4** — DTTA Approximation Guarantee | `$$f(S_{\text{DTTA}}) \geq \frac{1-\varepsilon}{2} \cdot f(S^*)$$` | Greedy consensus achieves at least (1-ε)/2 of the optimal value S*. This guarantee is what we preserve in our extension. |
| **F5** — Precedence Matrix | `$$P[i][j] = \begin{cases} 1 & \text{if } t_i \text{ must precede } t_j \text{ (from B\"uchi Hasse diagram)} \\ 0 & \text{otherwise} \end{cases}$$` | Extracted from the Büchi automaton of the H-LTLf specification. Defines the task DAG used by Mechanism 1. |
| **F6** — Problem Formulation | `$$\max_{S \subseteq \mathcal{T}} \; f(S) \quad \text{s.t.} \quad \forall j \in S,\; \{t_i \mid P[i][j]=1\} \subseteq S;\quad \forall a,\; E_{total}(\mathcal{T}_a) \leq E_{budget};\quad \sum_{a} x_{a,j} = 1,\;\forall j;\quad x_{a,j}=0 \text{ if } M[a][j]=0$$` | Full problem: maximize DTTA utility under precedence, energy (with mid-sequence charging recovery allowed), no-duplication, and capability constraints. |

---

### Section 4: Proposed Method (2.8 pages)

**Purpose:** Detail the two mechanisms + multi-robot coordination. Core principle: DTTA objective unmodified.

| Subsection | Content | ~Pages |
|------------|---------|--------|
| 4.1 System Overview | End-to-end pipeline diagram: H-LTLf spec → Büchi automaton → precedence matrix → Adapter → DTTA (pure utility) → Mechanism 1 (temporal filter, pre-allocation) → Mechanism 2 (charging-aware verification, post-allocation) → Feasible allocation. Emphasize: DTTA objective function box untouched. | 0.3 |
| 4.2 H-LTLf Task Decomposition | How lunar base construction tasks are formalized as 3-level H-LTLf (L1 mission, L2 phase, L3 subtask). Concrete example with the 18-task scenario. Precedence matrix extraction from Büchi automaton. | 0.4 |
| 4.3 Mechanism 1: Automaton-State Filter | Precedence matrix P[i][j] derived from Büchi automaton. Filter rejects candidate task j if predecessors not all allocated. This is a downward-closed restriction on the partition matroid feasible set — an additive correction that does not modify the objective function, preserving submodularity. Pseudocode (~10 lines). | 0.5 |
| 4.4 Mechanism 2: Charging-Aware Feasibility Verification | Handles energy as a post-allocation feasibility constraint with a 5-stage recovery chain. **Stage (a) Energy Margin Monitor** — after each task, compute safe margin to next task + nearest charging station; trigger recovery if margin < 0. **Stage (b) Charging Confirmation** — verify that the nearest fixed charging station is reachable and unoccupied. **Stage (c) Charging Protocol** — A* path to station, charge to E_safe, log event (timestamp, position, pre/post energy level), resume sequence. **Stage (d) Task Reassignment** — if the fixed station is unreachable, attempt to reassign the stranded task to another capable robot whose extended task sequence remains energy-feasible (including its own charging). Select the candidate that minimizes incremental energy cost. If multiple tasks are stranded, iterate by descending task value. **Stage (e) Energy Mule Dispatch** — if no suitable reassignment candidate exists (all other robots also energy-constrained), dispatch a dedicated Energy Mule robot that carries mobile charging capacity to the stranded robot's position for in-situ charging. The Energy Mule is a lightweight vehicle with large battery capacity and no construction capability; it departs from the nearest charging station, navigates to the stranded robot via A*, transfers energy, and returns to base. The dispatch condition is: margin(a, t_i) < 0 ∧ ¬reachable(a, cs_nearest) ∧ energy-feasible(mule, round-trip to a). **Stage (f) Final Fallback** — if even the Energy Mule cannot reach (e.g., blocked by obstacles, or mule itself energy-depleted), remove the lowest value-to-energy-cost task from the sequence. Pseudocode (~25 lines, covering all 6 stages). Discussion: unlike RangeTAP [Xu et al. 2024] which hard-rejects range-exceeding tasks, our hierarchical recovery chain gives each task up to 5 chances of survival — fixed charging, reassignment, or mobile energy delivery — before resorting to deletion. This transforms static infrastructure-dependent feasibility into a dynamic, robot-mediated energy recovery paradigm. | 0.8 |
| 4.5 Multi-Robot Capability-Aware Allocation | Heterogeneous robots (Builder, Installer, Patrol) with different capability sets. Capability as partition matroid constraint through fitness matrix M[a][j] = 0 for incapable pairs. DTTA naturally handles this. | 0.3 |
| 4.6 Complexity Analysis | DTTA baseline: O(Na·Nt·r/ε). Mechanism 1: O(Nt²) per round. Mechanism 2 fixed-station charging: O(Na·Nt·log N_cs). Mechanism 2 reassignment: O(Na²·Nt) worst case. Energy Mule dispatch: O(N_cs) per stranded robot. Overall O(Na·Nt·r/ε + Nt² + Na²·Nt), dominated by DTTA for typical Na ≪ Nt. | 0.2 |
| 4.7 Approximation Guarantee | Mechanism 1 restricts the feasible set to F_prec ⊆ F (downward-closed subset of partition matroid) — preserves monotone submodular maximization guarantee. Mechanism 2 operates entirely post-allocation (charging, reassignment, Energy Mule dispatch) and does not enter the DTTA objective. Since f(S) remains the original monotone submodular DTTA function without modification, the (1-ε)/2 approximation guarantee is strictly preserved. | 0.2 |

**Key Formulas — Section 4:**

**Mechanism 1 (4.3):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F7** — Filter Condition | `$$\text{valid}(j, S) \iff \forall i \in \{1,\dots,N_t\},\; P[i][j] = 1 \implies t_i \in \bigcup_{a'} S_{a'}$$` | Task j is eligible for allocation only when all its predecessors (from the precedence matrix P) have already been allocated across the robot team. This is applied pre-allocation in each DTTA consensus round. |

**Mechanism 2 — Energy Definitions (4.4):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F8** — Total Energy Consumption | `$$E_{total}(\mathcal{T}_a) = \sum_{(p,q) \in \mathcal{P}_a} d_{A^*}(p, q) \cdot e_{unit} + \sum_{j \in \mathcal{T}_a} E_{exec}(j)$$` | Robot a's total energy = A* path traversal cost + task execution cost. P_a is the ordered path through T_a. e_unit is energy per km. Foundation for all subsequent energy checks. |
| **F9** — Safety Margin (Stage a) | `$$\text{margin}(a, t_i) = E_{rem}(a) - \bigl[ d_{A^*}(pos_a, \, t_{i+1}) \cdot e_{unit} + E_{exec}(t_{i+1}) + d_{A^*}(t_{i+1}, \, cs_{nearest}) \cdot e_{unit} \bigr]$$` | After completing task t_i: can the robot safely reach the next task t_{i+1}, execute it, AND retreat to the nearest charging station? If margin < 0, the recovery chain is triggered. |
| **F10** — Charging Confirmation (Stage b) | `$$\text{charge\_ok}(a, cs) \iff \text{reachable}\bigl(a, cs, E_{rem}(a)\bigr) \;\land\; \text{unoccupied}(cs)$$` | Fixed charging station must be both reachable with remaining energy and currently unoccupied (no queuing conflict). |

**Mechanism 2 — Task Reassignment (Stage d):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F11a** — Reassignment Candidate Set | `$$\mathcal{A}_{cand}(j) = \bigl\{ a' \in \mathcal{A} \setminus \{a\} \mid M[a'][j] > 0 \;\land\; \text{energy-feasible}\bigl(a', \mathcal{T}_{a'} \cup \{j\}, \mathcal{CS}\bigr) \bigr\}$$` | All other robots that (i) have the capability for task j and (ii) can accommodate j in their task sequence while remaining energy-feasible (including their own charging). |
| **F11b** — Reassignment Selection | `$$a^* = \arg\min_{a' \in \mathcal{A}_{cand}(j)} \;\bigl[ E_{total}(\mathcal{T}_{a'} \cup \{j\}) - E_{total}(\mathcal{T}_{a'}) \bigr]$$` | Among eligible candidates, select the robot whose total energy increases least by taking j. Minimizes the perturbation to existing plans. |

**Mechanism 2 — Energy Mule Dispatch (Stage e):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F12a** — Mule Dispatch Condition | `$$\text{dispatch\_mule}(a) \iff \text{margin}(a, t_i) < 0 \;\land\; \neg\text{charge\_ok}(a, cs_{nearest}) \;\land\; \mathcal{A}_{cand}(j) = \emptyset \;\land\; E_{rem}(\text{mule}) \geq d_{A^*}(cs_{nearest}, pos_a) \cdot e_{unit}^{\text{mule}} \cdot 2 + E_{transfer}$$` | Four conjunctive conditions: (1) robot a's safety margin exhausted, (2) nearest fixed station unreachable, (3) no other robot can take the stranded task, (4) the Energy Mule itself has enough energy for the round trip plus energy transfer. |
| **F12b** — Mule Energy Budget | `$$E_{mule\_trip}(a) = d_{A^*}(cs_{nearest}, pos_a) \cdot e_{unit}^{\text{mule}} \cdot 2 + E_{transfer}$$` | Round-trip path energy (out and back) plus the energy amount transferred to the stranded robot. e_unit^{mule} is lower than construction robots (lightweight vehicle). |

**Mechanism 2 — Final Fallback (Stage f):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F13** — Lowest Value-to-Cost Deletion | `$$j^* = \arg\min_{j \in \mathcal{T}_a} \frac{V[j]}{d_{A^*}(prev_j, j) \cdot e_{unit} + E_{exec}(j)}$$` | If all 5 recovery stages fail, remove the task with the poorest value-to-energy-cost ratio. Analogous to greedy item removal in knapsack recovery. |

**Mechanism 2 — Recovery Chain Decision Flow (4.4 summary):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F14** — Recovery Decision Function | `$$\text{Recover}(a, t_i) = \begin{cases} \text{charge at } cs_{nearest} & \text{if } \text{charge\_ok}(a, cs_{nearest}) \\ \text{reassign } j \text{ to } a^* & \text{if } \mathcal{A}_{cand}(j) \neq \emptyset \\ \text{dispatch Energy Mule to } a & \text{if } \text{dispatch\_mule}(a) \\ \text{remove } j^* \text{ from } \mathcal{T}_a & \text{otherwise} \end{cases}$$` | Complete decision logic of Mechanism 2 as a piecewise function. Each branch corresponds to one stage of the 6-stage recovery chain. Emphasizes the hierarchical "try softer recovery before harder fallback" philosophy. |

**Approximation Guarantee (4.7):**

| Formula | LaTeX | Semantic Role |
|---------|-------|---------------|
| **F15** — Guarantee Preserved | `$$f(S_{\text{ours}}) \geq \frac{1-\varepsilon}{2} \cdot f(S^*)$$` | Identical to F4, but asserted after all extensions. M1 restricts feasible set (downward-closed, submodularity-preserving). M2 operates post-allocation (never enters f). Therefore the (1-ε)/2 guarantee holds strictly. |

---

### Section 5: Experiments (2.2 pages)

**Purpose:** Validate temporal validity, energy feasibility with charging, task value retention, computational efficiency, baseline comparison.

**Scenario:** 10km × 10km lunar base environment, 6 functional zones, 9 buildings, 5 charging stations, 180+ craters. Ideal communication via OBS relay.

| Subsection | Content | ~Pages |
|------------|---------|--------|
| 5.1 Setup | Environment description, robot types (Builder/Installer/Patrol), task definitions, energy parameters, charging station layout. Table of experimental settings. Include communication assumption (ideal, lunar relay). | 0.3 |
| 5.2 Temporal Validity (M1 Ablation) | Compare: (a) no filter, (b) post-hoc correction, (c) Mechanism 1. Metric: % of temporally invalid allocations, runtime overhead. Expected: 0% invalid, negligible overhead. Bar chart (3 scenarios). | 0.4 |
| 5.3 Energy Feasibility & Recovery Effectiveness (M2 Ablation) | Compare: (a) Baseline DTTA (no energy constraint — upper bound, 100% violations), (b) RangeTAP-style hard rejection [Xu et al. 2024] (reject range-exceeding tasks during allocation), (c) Ours w/o Energy Mule (fixed-station charging + task reassignment only), (d) **Ours full (fixed-station + reassignment + Energy Mule)**. Metrics: task completion rate (%), charging events count, Energy Mule dispatch count, energy violations, total recovery time. Expected: (d) achieves highest task completion rate by recovering tasks via Energy Mule that (c) would still fail. (c) already outperforms (b). Bar/line charts. | 0.5 |
| 5.4 Scalability & Baseline Comparison | Three-line comparison: **Ours vs DTTA-baseline vs Centralized-Greedy**. Sweep robot count 4→20. Metrics: total task value (y1), runtime in seconds (y2). Expected: Ours value approaches Centralized-Greedy (>90%) while runtime is significantly lower (decentralized advantage). Dual-axis line chart. | 0.5 |
| 5.5 Multi-Robot Coordination & Energy Trajectories | Two-part display: (upper) 7-robot (6 construction + 1 Energy Mule), 18-task allocation result as a table (robot → type → assigned tasks → total distance → charging events → Energy Mule dispatches); (lower) per-robot energy level step chart with charging events and Energy Mule interventions marked. Robot types: R1 Builder, R2 Builder, R3 Installer, R4 Installer, R5 Patrol, R6 Multi-purpose, **R7 Energy Mule** (large battery, no construction capability, dispatched on demand). Demonstrate capability-aware heterogeneous allocation and Mechanism 2 recovery decisions. | 0.5 |

---

### Section 6: Conclusion (0.5 page)

**Purpose:** Summarize contributions, state limitations, future work.

**Tone:** Application-oriented (not theoretical).

| Para | Content | ~Sentences |
|------|---------|------------|
| P1 | Summary: Proposed energy-aware DTTA framework for lunar base construction. Two external mechanisms — automaton-state filter and charging-aware feasibility verification — address temporal and energy constraints while keeping the DTTA objective unmodified, strictly preserving (1-ε)/2. Simulation validates feasibility and efficiency. | 3-4 |
| P2 | Key findings: (1) Automaton filter eliminates temporal violations with negligible overhead. (2) The hierarchical energy recovery chain (fixed-station charging → task reassignment → Energy Mule dispatch) achieves 0 energy violations while maximizing task completion — Energy Mule intervention recovers tasks that would be lost under hard-rejection [Xu et al. 2024] or fixed-station-only strategies. (3) Decentralized DTTA-based approach matches centralized greedy in value (>90%) with significantly lower runtime. | 3-4 |
| P3 | Limitations: Simulation-only validation, simplified energy model (constant per-km consumption, fixed charging rate), static charging station positions, idealized communication (no packet loss or delay). | 2-3 |
| P4 | Future work: Real-world deployment with A*/RRT* integration, solar panel efficiency and lunar day-night cycle modeling, dynamic charging station placement optimization, communication-aware extensions (delay-tolerant consensus, relay handoff), integration with ltl2ba for full Büchi automaton compilation, larger-scale Monte Carlo validation with stochastic task arrivals. | 3-4 |

---

## Word Count Estimate

| Section | Words | Notes |
|---------|-------|-------|
| 1. Introduction | ~800 | 6 paragraphs |
| 2. Related Work | ~400 | 3 topic clusters + positioning table |
| 3. Preliminaries | ~400 | 3 short subsections |
| 4. Proposed Method | ~2200 | 7 subsections (4.4 expanded to 0.8 pages) |
| 5. Experiments | ~1600 | 5 subsections + figures/tables |
| 6. Conclusion | ~400 | 4 paragraphs |
| **Total text** | **~5800** | + figures, tables, references |

---

## Figures & Tables Plan

| # | Type | Content | Section |
|---|------|---------|---------|
| Fig.1 | Diagram | System pipeline: H-LTLf → Büchi → **DTTA (pure utility, unmodified)** → M1 → M2 → feasible allocation | 4.1 |
| Fig.2 | Bar chart | Temporal validity: no filter vs post-hoc vs Mechanism 1 (3 scenario sizes) | 5.2 |
| Fig.3 | Bar/line | Task completion rate by recovery stage: DTTA-baseline vs RangeTAP vs Ours w/o Energy Mule vs Ours full. Energy Mule dispatch count overlay. | 5.3 |
| Fig.4 | Dual-axis line | Total value + Runtime vs robot count (Ours / DTTA-baseline / Centralized-Greedy) | 5.4 |
| Fig.5 | Composite | (a) 7-robot allocation snapshot on lunar map (highlight Energy Mule path when dispatched); (b) Per-robot energy trajectory step chart with charging events and Energy Mule interventions marked | 5.5 |
| Table I | Table | Experimental parameters (environment, robots including Energy Mule specs, tasks, energy) | 5.1 |
| Table II | Table | Per-robot allocation result (robot, type, tasks, distance, charging events, Energy Mule dispatches received) | 5.5 |

---

## Argument Stress Test Summary

| Challenge | Response | Status |
|-----------|----------|--------|
| "Why not use RL/DRL?" | DTTA has (1-ε)/2 guarantee, no training cost, fully decentralized. RL requires extensive training and provides no worst-case guarantee. | ✓ |
| "Why two mechanisms, not three?" | Energy penalty in the objective function (old Mechanism 2) breaks submodularity and degrades the approximation guarantee. Treating energy as a feasibility constraint (new Mechanism 2) preserves strict (1-ε)/2. This design follows Xu et al. (2024). | ✓ |
| "Doesn't charging break the approximation?" | Mechanism 2 (charging verification) operates post-allocation. The DTTA objective function is never modified. The allocation itself is produced under strict submodularity with (1-ε)/2 guarantee. | ✓ |
| "Only simulation?" | Honest scoping: "lays methodological foundation for future deployment." Real-world experiments cited as future work. | ✓ |
| "DTTA faster than what?" | Section 5.4 compares Ours vs DTTA-baseline vs Centralized-Greedy. Runtime advantage of decentralized over centralized is demonstrated. Section 5.3 also compares to RangeTAP (auction-based). | ✓ |
| "Approximation preserved?" | Yes, strictly. Mechanism 1 = downward-closed restriction on matroid (preserves guarantee). Mechanism 2 = post-allocation (outside the function). f(S) unmodified. (1-ε)/2 holds. | ✓ |
| "How is this different from Xu et al. (2024) RangeTAP?" | (1) We use DTTA (greedy consensus with decay + approximation guarantee), they use auction (heuristic). (2) We handle temporal constraints (H-LTLf), they do not. (3) We provide a 5-stage hierarchical energy recovery chain including fixed-station charging, task reassignment, and Energy Mule mobile charging; they only hard-reject range-exceeding tasks. (4) Our scenario is lunar construction (heterogeneous robots, multiple capability types), theirs is general large-scale delivery. | ✓ |
| "What about communication failures?" | We assume ideal communication via lunar relay (OBS station), consistent with the original DTTA framework. Communication-aware extensions (delay-tolerant consensus, relay handoff) are scoped as future work. | ✓ |
| "Doesn't Energy Mule add another robot that needs its own energy?" | Yes — the Energy Mule has its own large battery budget. Its round-trip dispatch is only triggered when the Mule itself can complete the round trip without being stranded. The Mule's energy budget and the stranded robot's recovery are jointly verified before dispatch. Energy Mule charging events are counted and reported. | ✓ |

---

## Key References

1. **Luo & Liu**, "Simultaneous Task Allocation and Planning for Multirobots Under Hierarchical Temporal Logic Specifications", IEEE T-RO, 2025 — H-LTLf framework, Büchi automaton compilation, decomposition sets.

2. **Li et al.**, "Efficient Decentralized Parallel Task Allocation for Multiple Robots", IEEE T-RO, 2025 — DTTA algorithm, submodular objective, (1-ε)/2 approximation guarantee.

3. **Xu et al.**, "Multi-robot Task Allocation and Path Planning with Maximum Range Constraints", IEEE RA-L, 2024 — RangeTAP: auction-based task allocation treating max range as hard feasibility constraint. Methodological alignment with our energy-as-feasibility-constraint design.

4. **Choi et al.**, "Consensus-Based Decentralized Auctions for Robust Task Allocation", IEEE T-RO, 2009 — CBBA framework. Baseline reference for auction-based decentralized allocation.