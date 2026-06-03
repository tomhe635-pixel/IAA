# H-LTLf + Energy-Aware DTTA: Core Context

## Paper Target
- **Venue**: IAA SpaceAI 2026
- **Topic**: Multi-robot task allocation for autonomous lunar base construction
- **Core coupling**: Hierarchical Linear Temporal Logic on finite traces (H-LTLf) + Energy-aware Decentralized Threshold Task Allocation (DTTA)

## Today's Work Summary (2026-05-25)

### 1. Nature-Style Lunar Base Map (grid_environment.py)
- **Design**: White background, high-contrast grey craters, clean minimalist layout
- **Buildings**: AIR (airlock), HAB (habitat), LAB (laboratory), WH (warehouse), CC (command), SOL (solar array), GAR (garage), WTP (water treatment), **RD (robot depot)**
- **Functional Zones** (6 zones, distinct colors + hatching):
  - A = SCI (Science Lab) — blue, `///`
  - B = STO (Storage & Analysis) — purple, `\\\`
  - C = LSS (Life Support) — orange, `...`
  - D = MRS (Maintenance & Resupply) — red, `ooo`
  - E = REG (Regolith Processing) — teal, `---`
  - F = OBS (Observatory & Relay) — brown, `xxx`
- **Labels**: Only letters A/B/C/D/E/F for zones, abbreviations AIR/HAB/LAB/CC/SOL/GAR/WTP/RD for buildings (inside rectangles)
- **Charging Stations**: CS1–CS5 (yellow circles with "CS" label)
- **Output**: `figures/lunar_surface_map.png`

### 2. Full Pipeline: 6 Robots, 19 Tasks (full_pipeline_10.py)
- **4 Phases**:
  - Phase 1: Site Survey (6 tasks) — site_sci → site_sto → site_lss, site_mrs → site_reg → site_obs
  - Phase 2: Installation (6 tasks) — install_air → install_hab → install_lab, setup_comm → install_sol → build_wtp
  - Phase 3: Acceptance Testing (5 tasks) — test_pressure → calibrate_sensors, seal_module → verify_integrity → commission_system
  - Phase 4: Cyclic Patrol (2 tasks) — patrol_north (SCI↔STO), patrol_south (LSS↔MRS)
- **H-LTLf Formula** (standard notation, Luo & Liu, IEEE T-RO 2025):

  **L1 (Mission):**
  ```
  φ^1_1 = ♦(φ^1_2 ∧ ♦φ^2_2) ∧ ♦φ^3_2 ∧ □◇φ^4_2
  ```

  **L2 (Phase):**
  ```
  φ^1_2 = ♦(φ^1_3 ∧ ♦φ^2_3)                         — Site survey
  φ^2_2 = ♦(φ^3_3 ∧ ♦φ^4_3)                         — Installation
  φ^3_2 = ♦(φ^5_3 ∧ ♦φ^6_3)                         — Acceptance
  φ^4_2 = □◇(patrol_north) ∧ □◇(patrol_south)        — Cyclic patrol
  ```

  **L3 (Task):**
  ```
  φ^1_3 = ♦(site_sci ∧ ♦(site_sto ∧ ♦site_lss))     — North survey
  φ^2_3 = ♦(site_mrs ∧ ♦(site_reg ∧ ♦site_obs))      — South survey
  φ^3_3 = ♦(install_air ∧ ♦(install_hab ∧ ♦install_lab))  — Structural install
  φ^4_3 = ♦(setup_comm ∧ ♦(install_sol ∧ ♦build_wtp))     — Facility install
  φ^5_3 = ♦(test_pressure ∧ ♦calibrate_sensors)       — Acceptance A
  φ^6_3 = ♦(seal_module ∧ ♦(verify_integrity ∧ ♦commission_system))  — Acceptance B
  ```

  **Cyclic routes:**
  ```
  patrol_north : SCI <-> STO   (north zone monitoring)
  patrol_south : LSS <-> MRS   (south zone monitoring)
  ```

- **Robot Allocation** (capability-aware):
  - R1 (Builder): site_sci → site_sto → site_lss → test_pressure → calibrate_sensors (5 tasks)
  - R2 (Builder): site_mrs → site_reg → site_obs → seal_module → verify_integrity → commission_system (6 tasks)
  - R3 (Installer): install_air → install_hab → install_lab (3 tasks)
  - R4 (Installer): setup_comm → install_sol → build_wtp (3 tasks)
  - R5 (Patrol): patrol_north → patrol_south (2 tasks)
  - R6 (Multi-purpose): backup (0 tasks)
- **All robots start from depot RD (3.3, 7.0)**
- **Environment**: Uses same data as grid_environment.py
- **Output**: `figures/full_pipeline_10.gif` (400 frames), `figures/full_pipeline_10_snapshot.png`

### 3. Energy Charging System
- **Energy budget**: 80 units per robot
- **Cost per km**: 1.0 units (actual A* path distance, not Euclidean)
- **Charging strategy**: Only charge DURING task execution:
  - First task: go directly (full energy, no check)
  - After completing task i: check energy for task i+1 + safety margin
  - Patrol: check energy between each waypoint in the loop
  - Emergency: if energy < cost to nearest CS, charge immediately
- **Charging**: Full recharge at nearest charging station
- **Charging stations**: 5 stations at (44,57), (48,46), (35,36), (66,52), (52,76)
- **Animation**: Gold star flash at charging location, energy bar reset
- **Total charging events**: 19 (R1:5, R2:2, R3:2, R4:2, R5:4, R6:4)

### 4. Task Scientific Background

#### Phase 1: Site Survey
| Task | Zone | Construction Purpose |
|------|------|---------------------|
| site_sci | A (SCI) | Science lab site geological survey, terrain analysis |
| site_sto | B (STO) | Storage facility site selection, ground stability check |
| site_lss | C (LSS) | Life support system placement survey, atmosphere analysis |
| site_mrs | D (MRS) | Maintenance station site assessment, access route planning |
| site_reg | E (REG) | Regolith processing area soil composition analysis |
| site_obs | F (OBS) | Observatory relay station line-of-sight verification |

#### Phase 2: Installation
| Task | Building | Operation |
|------|----------|-----------|
| install_air | AIR (Airlock) | Airlock module installation, pressure seal assembly |
| install_hab | HAB (Habitat) | Habitat module deployment, life support connection |
| install_lab | LAB (Laboratory) | Laboratory equipment installation, instrument calibration |
| setup_comm | CC (Command) | Communication system deployment, antenna alignment |
| install_sol | SOL (Solar Array) | Solar panel array installation, power grid connection |
| build_wtp | WTP (Water Treatment) | Water treatment plant construction, pipe system setup |

#### Phase 3: Acceptance Testing
| Task | Location | Verification Purpose |
|------|----------|---------------------|
| test_pressure | SCI zone | Habitat pressure integrity test, leak detection |
| calibrate_sensors | STO zone | Environmental sensor calibration, data validation |
| seal_module | LSS zone | Module sealing verification, atmosphere retention test |
| verify_integrity | MRS zone | Structural integrity check, load-bearing verification |
| commission_system | REG zone | System integration test, full operational commissioning |

#### Phase 4: Cyclic Patrol (Continuous Monitoring)
| Task | Route | Monitoring Purpose |
|------|-------|-------------------|
| patrol_north | SCI ↔ STO | North zone facility status, equipment health check |
| patrol_south | LSS ↔ MRS | South zone structural monitoring, safety inspection |

### 5. Key Design Decisions

#### Visual Style (Nature Journal)
- White background for free space (high contrast)
- Grey craters (#9E9E9E fill, #424242 edge)
- Zone labels: Only letters A/B/C/D/E/F (no descriptive text)
- Building labels: Only abbreviations inside rectangles
- Legend: Below figure, no frame, 3 columns
- Compass + Scale bar included

#### Energy Charging Design
- All robots start with same energy (100 units)
- When energy < threshold (30), robot detours to nearest charging station
- Full recharge at charging station before continuing
- Animation shows charging flash and energy bar reset
- Title bar displays cumulative charging event count

#### Task Allocation Strategy
- Round-robin DTTA for balanced distribution
- Max 4 tasks per robot
- Precedence constraints enforced via topological sort
- All robots participate (no standby)

#### Cyclic Patrol Design
- 2 patrol routes between zone PAIRS (not all zones individually):
  - patrol_north: SCI <-> STO (north zone facility monitoring)
  - patrol_south: LSS <-> MRS (south zone structural monitoring)
- H-LTL uses □◇ (globally-eventually) for cyclic monitoring
- Standard notation: □ (globally), ◇ (eventually), ∧ (and)

## Algorithm Overview

### Hierarchical LTLf (H-LTLf) Specification [Luo & Liu, IEEE T-RO 2025]
**3-Level Specification** (following paper's standard notation φ^i_k):

#### L1 (Mission Level)
```
φ^1_1 = ♦(φ^1_2 ∧ ♦φ^2_2) ∧ ♦φ^3_2 ∧ □◇φ^4_2
```

#### L2 (Phase Level)
```
φ^1_2 = ♦(φ^1_3 ∧ ♦φ^2_3)                         — Site Survey
φ^2_2 = ♦(φ^3_3 ∧ ♦φ^4_3)                         — Installation
φ^3_2 = ♦(φ^5_3 ∧ ♦φ^6_3)                         — Acceptance Testing
φ^4_2 = □◇(patrol_north) ∧ □◇(patrol_south)        — Cyclic Patrol
```

#### L3 (Task Level)
```
φ^1_3 = ♦(site_sci ∧ ♦(site_sto ∧ ♦site_lss))     — North Survey
φ^2_3 = ♦(site_mrs ∧ ♦(site_reg ∧ ♦site_obs))      — South Survey
φ^3_3 = ♦(install_air ∧ ♦(install_hab ∧ ♦install_lab))  — Structural Install
φ^4_3 = ♦(setup_comm ∧ ♦(install_sol ∧ ♦build_wtp))     — Facility Install
φ^5_3 = ♦(test_pressure ∧ ♦calibrate_sensors)       — Acceptance A
φ^6_3 = ♦(seal_module ∧ ♦(verify_integrity ∧ ♦commission_system))  — Acceptance B
```

#### Cyclic Patrol Routes
```
patrol_north : SCI ↔ STO   (north zone monitoring)
patrol_south : LSS ↔ MRS   (south zone monitoring)
```

- Uses `♦(task ∧ ♦next_task)` nested structure per paper's Example 1
- Composite propositions reference child specs by name (Definition 4.1)
- Reference: `Hierarchical-LTL-STAP` (Xusheng Luo, IEEE T-RO 2025)

### Heterogeneous Robot Capabilities
| Robot | Type | Capable Tasks |
|-------|------|---------------|
| R1 | Builder | site_sci, site_sto, site_lss, test_pressure, calibrate_sensors |
| R2 | Builder | site_mrs, site_reg, site_obs, seal_module, verify_integrity, commission_system |
| R3 | Installer | install_air, install_hab, install_lab |
| R4 | Installer | setup_comm, install_sol, build_wtp |
| R5 | Patrol | patrol_north, patrol_south |
| R6 | Multi-purpose | Any task (backup) |

### Parallel Execution Design
- **Phase 1+2**: Site Survey and Installation execute in parallel
- **Phase 3**: Acceptance Testing starts after installations complete
- **Phase 4**: Cyclic Patrol runs continuously
- **Task Allocation**: Capability-aware pre-assignment (not round-robin)

### Energy-Aware DTTA Extension
Base DTTA (Li et al., IEEE T-RO 2025) achieves (1−ε)/2 approximation. Extended with:
1. **Automaton-state filter**: Rejects temporally infeasible candidates
2. **Energy-penalized submodular utility**: Discounts marginal gains by traversal costs
3. **Proactive charging**: Estimate energy to next task + safety margin; charge at nearest CS before depletion

## Project Structure

```
H-LTLf-Energy-DTTA/
├── main_framework.py        # Entry point: --mode {random, hltl, comparison}
├── config.py                # ExperimentConfig, ScenarioConfig
├── hltl_bridge.py           # H-LTL library loader
├── hltl_specification.py    # H-LTL language spec
├── adapter.py               # HLTLtoDTTAAdapter
├── automaton_filter.py      # Temporal validity filter
├── energy_manager.py        # EnergyManager
├── energy_aware_dtta.py     # EnergyAwareDTTA
├── animate_execution.py     # Nature-style animation
├── visualization.py         # Nature-style figures
├── lunar_environment.py     # Dense lunar environment (356 craters)
├── path_planner.py          # A*, Visibility Graph, RRT*
├── grid_environment.py      # ★ Nature-style lunar surface map
├── full_pipeline_10.py      # ★ 6-robot 21-task full pipeline
├── integrated_animation.py  # 6-robot cyclic monitoring
├── requirements.txt
└── figures/
```

## Run Commands

```bash
PYTHON="D:/ProgramData/Anaconda3/python.exe"
cd "d:/桑榆/Documents/学习/文献/文献代码/1/H-LTLf-Energy-DTTA"

# Static lunar surface map (Nature style)
$PYTHON grid_environment.py

# ★ 6-robot 21-task full pipeline with energy charging
$PYTHON full_pipeline_10.py

# 6-robot cyclic monitoring pipeline
$PYTHON integrated_animation.py

# Dense lunar environment figure
$PYTHON lunar_environment.py

# Path planning comparison
$PYTHON path_planner.py

# Original framework modes
$PYTHON main_framework.py --mode hltl --robots 4 --tasks 10 --seed 42
```

## Tested Results (2026-05-25, refactored 2026-05-26)

### full_pipeline_10.py (6 robots, 19 tasks, 3-Level H-LTLf)
Uses project modules: `config.py`, `hltl_specification.py`, `adapter.py`, `energy_aware_dtta.py`, `energy_manager.py`, `automaton_filter.py`

| Metric | Value |
|--------|-------|
| Total tasks | 19 (6 survey + 6 install + 5 acceptance + 2 patrol) |
| H-LTLf levels | 3 (Mission → Phase → Task) |
| Robot types | 2 Builder + 2 Installer + 1 Patrol + 1 Multi-purpose |
| Execution mode | Parallel (Phase 1+2 parallel, Phase 3 after survey) |
| Environment | Same as grid_environment.py (10km grid) |
| Energy budget | 100 units per robot (via ExperimentConfig) |
| Energy cost | 3.0 units/km |
| Charge threshold | 30 units |
| DTTA eps | 0.1 |

**Task Allocation (EnergyAwareDTTA + capability reassignment):**
| Robot | Type | Tasks | Waypoints | Charging |
|-------|------|-------|-----------|----------|
| R1 | Builder | site_sci → site_sto → site_lss → calibrate_sensors (4) | 650 | 1 |
| R2 | Builder | site_mrs → site_reg → site_obs → seal_module → commission_system (5) | 681 | 1 |
| R3 | Installer | install_air → install_lab (2) | 58 | 0 |
| R4 | Installer | setup_comm → install_sol (2) | 87 | 0 |
| R5 | Patrol | patrol_north → patrol_south (2) | 1130 | 2 |
| R6 | Multi-purpose | install_hab, build_wtp, test_pressure, verify_integrity (4) | 413 | 0 |

| Charging events | 4 total (R1:1, R2:1, R5:2) |
| Total time (excl. animation) | 26.519s |
| Output | `figures/full_pipeline_10.gif` (350 frames) |

### grid_environment.py (Nature style map — lunar base)
| Element | Count |
|---------|-------|
| Craters | 19 |
| Buildings | 9 (incl. depot) |
| Functional zones | 6 (incl. OBS) |
| Charging stations | 5 |
| Output | `figures/lunar_surface_map.png` |

## Pipeline Integrity Analysis (2026-05-26)

### 流水线总览

```
H-LTLf 公式树 (HFormula)           ← 只是数据结构，未编译为 Büchi 自动机
       │
       ▼
HierarchyGraph (层次图)
       │
       ├── get_leaf_names() → 19 个叶子任务名
       ├── 手动定义 precedence_edges (19 条)    ← 非自动推导
       │
       ▼
HLTLtoDTTAAdapter.convert_from_specs()
       │
       ├── precedence 矩阵 (19×19)
       ├── V 向量 (任务价值, 归一化到 [0.6, 1.0])
       ├── M 矩阵 (机器人-任务适应度, exp(-dist/10))
       │     └── 能力编码: M[a][j]=0 (不可执行的任务)
       ├── Dist_mat (欧氏距离矩阵)              ← 非 A* 路径距离
       │
       ▼
EnergyAwareDTTA.run()
       │
       ├── AutomatonFilter: 时序过滤 (只检查前序，非自动机状态)
       ├── 能量惩罚边际增益: mgv × exp(-cost/budget)  ← 启发式
       ├── DTTA 共识循环 (阈值衰减)
       ├── 充电可行性循环 (欧氏距离)            ← 与路径规划不一致
       │
       ▼
后处理: 未分配任务 → 贪心重分配 (13/19 任务靠重分配)
       │
       ▼
plan_paths_with_energy_manager()
       │
       ├── A* 路径规划 (避障)                   ← 完整
       ├── EnergyManager 能量追踪               ← 完整
       ├── 充电判断: needs_charging() → go_to_cs()  ← 完整
       ├── cost_override: A* 实际代价 → EnergyManager  ← 完整
       │
       ▼
输出: GIF + snapshot
```

### 已识别问题

#### 问题 1: HFormula 没有编译为 Büchi 自动机 [P0 严重]

**现状**: `HFormula` 只是 Python 数据结构，没有调用 ltl2ba 编译为 Büchi 自动机。

**完整做法** (Luo & Liu, IEEE T-RO 2025, Algorithm 1):
- 每个叶子公式 φ^i_K 编译为 NFA A(φ^i_K)
- 提取状态集 Q_A、转移关系 →_A、分解集 D_A(φ)
- 非叶子公式提取 Hasse 图 (偏序关系)
- 构建 product team model (Definition 5.4) 和 hierarchical team model (Definition 5.7)

**影响**: 没有 Büchi 自动机 → 没有分解集 → 没有 inspec switch transitions (多机器人协作交接)。

**修复**: 接入 ltl2ba 或其他 LTLf→NFA 工具（需要非中文路径）。

#### 问题 2: 前序约束手动定义，非自动推导 [P1]

**现状**: `precedence_edges` 手动硬编码 19 条边。

**完整做法**: 从非叶子规范的 Büchi 自动机的 Hasse 图推导：
1. 对每个非叶子公式构建 Büchi 自动机
2. 提取子任务间的偏序关系 (Hasse diagram)
3. 合并为全局偏序 → 任务网络 DAG
4. 传递归约得到最终任务网络

**影响**: 手动边可能遗漏或错误。DTTA 只分配了 6/19 个任务，13 个靠后处理重分配。

#### 问题 3: Dist_mat 使用欧氏距离，非 A* 路径距离 [P1]

**现状** (adapter.py): `Dist_mat[i][j] = np.sqrt(dx**2 + dy**2)`

**影响**: DTTA 分配时能量估算是乐观的（低估实际消耗），某些任务在分配时看起来能量可行，实际路径规划时可能需要充电。

**修复**: 预计算所有任务对之间的 A* 路径距离缓存。

#### 问题 4: AutomatonFilter 只检查前序，不跟踪自动机状态 [P0 严重]

**现状** (automaton_filter.py): `if self.predecessors[j].issubset(allocated_tasks)` — 只检查前驱是否已分配。

**完整做法**: 跟踪每个叶子规范的 Büchi 自动机状态 q(φ)，判断：
1. 当前状态 q 是否在分解集 D_A(φ) 中
2. 当前状态 q 是否为接受状态
3. 父规范的自动机状态是否已接受

**影响**: 无法实现文献中的 interspec type I/II switch transitions，无法保证 H-LTLf 语义正确性。

#### 问题 5: 能量惩罚是启发式的 [P2]

**现状**: `penalty = exp(-cost / energy_budget)` — 指数衰减启发式。

**完整做法**: 能量惩罚应基于剩余能量和路径代价的形式化关系，保证子模性和 (1-ε)/2 近似比。

#### 问题 6: DTTA 充电可行性循环用欧氏距离 [P1]

**现状**: `needs_charging()` 用欧氏距离计算代价，但实际路径规划用 A* 距离。两个阶段不一致。

**修复**: 统一使用 A* 路径距离。

#### 问题 7: 后处理重分配在 DTTA 框架之外 [P2]

**现状**: DTTA 只分配了 6/19 个任务，13 个靠贪心重分配。这是 ad-hoc 修复，不保证子模性或近似比。

### 完整性清单

| 组件 | 状态 | 说明 |
|------|------|------|
| H-LTLf 层次结构 | ✅ | 3 层公式树，19 个叶子任务，层次关系正确 |
| DTTA 算法 | ✅ | 阈值衰减、共识循环、子模边际增益计算正确 |
| 能量管理 | ✅ | 预算/阈值/充电站/充满/能量轨迹追踪完整 |
| A* 路径规划 | ✅ | 避障、cost_override 传入 EnergyManager 正确 |
| 充电动画 | ✅ | 金色星 flash、能量条重置、充电事件计数 |
| 机器人能力约束 | ✅ | M[a][j]=0 编码 + 后处理重分配 |
| 前序约束遵守 | ✅ | 拓扑排序 + 自动机过滤（虽然简化） |
| 输出格式 | ✅ | GIF + snapshot PNG，4 阶段动画 |

### 修复优先级

| 优先级 | 问题 | 工作量 | 依赖 |
|--------|------|--------|------|
| P0 | 问题 1: Büchi 自动机编译 | 大 | 需要 ltl2ba 或替代工具 |
| P0 | 问题 4: 自动机状态跟踪 | 大 | 依赖问题 1 |
| P1 | 问题 2: 前序约束自动推导 | 中 | 依赖问题 1 |
| P1 | 问题 3: A* 距离矩阵 | 中 | 需要预计算 A* 缓存 |
| P1 | 问题 6: 统一距离计算 | 小 | 依赖问题 3 |
| P2 | 问题 5: 能量惩罚形式化 | 中 | 理论分析 |
| P2 | 问题 7: 重分配策略 | 小 | 改善 DTTA 效果 |

详细分析见: `pipeline_issues.md`

## Pending Work
1. **[P0]** Connect to real H-LTL codebase — 编译 Büchi 自动机 (requires non-Chinese path for ltl2ba)
2. **[P0]** Implement automaton state tracking in DTTA — 替代简单前序检查
3. **[P1]** Auto-derive precedence from Büchi automata — 替代手动边
4. **[P1]** Use A* path distance in Dist_mat — 替代欧氏距离
5. **[P1]** Unify distance calculation across DTTA and path planning
6. **[P2]** Formalize energy penalty function — 保证子模性
7. Scale comparison experiments (4–20 robots, more seeds)
8. Monte Carlo validation across larger-scale scenarios
9. Install ffmpeg for MP4 video output (currently GIF only)
10. Add more realistic energy model (solar panel efficiency, temperature effects)
11. ✅ DONE: Refactor full_pipeline_10.py to use project modules
12. ✅ DONE: Change scenario from lunar exploration to lunar base construction

## Today's Work Summary (2026-05-27)

### 1. P0 问题分析: HFormula → Büchi 自动机编译

**目标**: 解决第一个 P0 问题 — 将 HFormula 编译为 Büchi 自动机

**问题现状**:
- `HFormula` 只是 Python 数据结构，没有编译为 Büchi 自动机
- `AutomatonFilter` 只检查前序约束，不跟踪自动机状态
- 前序约束手动硬编码 (19 条边)
- 没有分解集 (decomposition sets)

### 2. 尝试实现: 纯 Python LTLf→NFA 编译器

**创建文件**: `ltlf_nfa.py`

**实现内容**:
- `LTLfFormula` 数据结构 (frozen dataclass, 可哈希)
- `NFA` 类 (状态、转移、接受状态)
- `hformula_to_ltlf()` — HFormula → LTLfFormula 转换
- `ltlf_to_nfa()` — LTLf 公式 → NFA 编译
- `derive_precedence_from_hformula()` — 从 HFormula 结构自动推导前序约束
- `subformula_closure()` — 子公式闭包计算
- `_expand_state()` — 状态展开
- `_successor_state()` — 后继状态计算
- `_is_accepting()` — 接受状态判断

**测试结果**:
- `derive_precedence_from_hformula()` 工作正常，能自动推导前序边
- `hformula_to_ltlf()` 转换正确
- **问题**: NFA 状态数不对 — 对于 ◇a，只生成 1 个状态，预期应有 2 个状态
- 原因: LTLf→NFA 转换算法实现有缺陷，状态展开和后继状态计算不完整

### 3. 关键发现: 参考代码分析

**参考项目**: `D:\claude_code\IAA\H-LTL\Hierarchical-LTL-STAP`

**H-LTL → Büchi 自动机的正确流程**:
```
Python subprocess 调用 ltl2ba -f "<formula>"
        ↓
ltl2ba 输出 Promela never claim 格式文本
        ↓
Python 正则解析 → NetworkX DiGraph (Büchi 自动机)
```

**核心代码** (`buchi.py`):
```python
output = subprocess.check_output(
    dirname + "/./../ltl2ba -f \"" + formula + "\"", shell=True
).decode("utf-8")
```

**关键依赖**:
- 外部工具: `ltl2ba` 1.3 (C 语言编译)
- Python 库: `sympy` (布尔逻辑 DNF 转换), `networkx` (图结构)

**关键问题**: 项目自带的 `ltl2ba` 可执行文件是 **Linux ELF 格式**，在 Windows 上无法直接运行

### 4. ltl2ba 工具分析

**ltl2ba 1.3**:
- 作者: Denis Oddoux, Paul Gastin (LIAFA/LSV, France)
- 算法: CAV 2001 "Fast LTL to Buchi Automata Translation"
- 编译: 纯 C, `make` (需要 gcc)
- 输出格式: Spin/Promela never claim (包含 `init`, `accept_S*` 状态, `if...::(cond)->goto...fi` 转移)

**ltl2ba C 源码组成**:
| 文件 | 功能 |
|------|------|
| main.c | 命令行入口 |
| parse.c / lex.c | LTL 词法/语法分析 |
| alternating.c | 构建交替自动机 |
| generalized.c | 广义 Büchi 自动机 |
| buchi.c | 标准 Büchi 自动机 |

### 5. 待解决: 环境问题

**选项**:
1. **在 Windows 上用 gcc 编译 ltl2ba** (推荐) — 用 MinGW/MSYS2 或 WSL 编译源码
2. **切换到 Ubuntu/WSL 运行** — 直接使用预编译的 ltl2ba
3. **继续纯 Python 实现** — 不依赖外部工具，但需要修复 LTLf→NFA 算法

### 6. 下一步行动

1. 解决 ltl2ba 的 Windows 兼容性问题
2. 或者修复纯 Python LTLf→NFA 编译器的状态展开算法
3. 集成 Büchi 自动机到主流水线
4. 实现自动机状态跟踪

### 7. 创建的新文件

- `ltlf_nfa.py` — LTLf→NFA 编译器 (待完善)
