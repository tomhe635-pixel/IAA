# H-LTLf → DTTA → Energy → Path Planning 流水线问题清单

> 生成日期: 2026-05-26
> 对应文件: `full_pipeline_10.py`, `adapter.py`, `energy_aware_dtta.py`, `energy_manager.py`, `automaton_filter.py`

---

## 流水线总览

```
H-LTLf 公式树 (HFormula)
       │
       ▼
HierarchyGraph (层次图)
       │
       ├── get_leaf_names() → 19 个叶子任务名
       ├── 手动定义 precedence_edges (19 条)
       │
       ▼
HLTLtoDTTAAdapter.convert_from_specs()
       │
       ├── precedence 矩阵 (19×19)
       ├── V 向量 (任务价值, 归一化到 [0.6, 1.0])
       ├── M 矩阵 (机器人-任务适应度, exp(-dist/10))
       │     └── 能力编码: M[a][j]=0 (不可执行的任务)
       ├── Dist_mat (欧氏距离矩阵)
       │
       ▼
EnergyAwareDTTA.run()
       │
       ├── AutomatonFilter: 时序过滤 (基于 precedence 矩阵)
       ├── 能量惩罚边际增益: mgv × exp(-cost/budget)
       ├── DTTA 共识循环 (阈值衰减)
       ├── 充电可行性循环 (拓扑排序后模拟)
       │
       ▼
后处理: 未分配任务 → 贪心重分配
       │
       ▼
plan_paths_with_energy_manager()
       │
       ├── A* 路径规划 (避障)
       ├── EnergyManager 能量追踪
       ├── 充电判断: needs_charging() → go_to_cs()
       ├── cost_override: A* 实际代价 → EnergyManager
       │
       ▼
输出: GIF + snapshot
```

---

## 问题 1: HFormula 没有编译为 Büchi 自动机 [严重]

### 现状
`HFormula` 只是 Python 数据结构，用来组织任务名和层次关系。代码中：
```python
phi_13 = HFormula.seq(HFormula.atom('site_sci'), ...)
```
只创建树形对象，**没有调用 ltl2ba 编译为 Büchi 自动机**。

### 完整做法 (Luo & Liu, IEEE T-RO 2025, Algorithm 1)
每个叶子公式 φ^i_K 应编译为 NFA A(φ^i_K)，然后：
- 提取状态集 Q_A
- 提取转移关系 →_A
- 提取分解集 D_A(φ) — 用于多机器人交接 (Definition 5.3, 5.5)
- 非叶子公式提取 Hasse 图 (偏序关系)

### 影响
- 没有 Büchi 自动机 → 没有分解集 → 没有 inspec switch transitions (多机器人协作交接)
- 文献中的 product team model (Definition 5.4) 和 hierarchical team model (Definition 5.7) 无法构建
- 搜索算法 (Algorithm 2) 无法执行

### 修复方案
- 接入 ltl2ba 编译器（需要非中文路径）
- 或使用其他 LTLf → NFA 工具（如 SPOT、lydia）
- 从 NFA 提取分解集：状态 q ∈ D_A 当且仅当 q 前后的子任务可交换 (Example 2)

### 参考
- `hierarchical_ltl_stap/buchi.py`: `BuchiConstructor.construct_buchi_graph()` 调用 ltl2ba
- `hierarchical_ltl_stap/task_network.py`: `build_buchi_graph_and_poset()` 提取 Hasse 图

---

## 问题 2: 前序约束手动定义，非自动推导 [中等]

### 现状
`precedence_edges` 手动硬编码 19 条边：
```python
precedence_edges = [
    ('site_sci', 'site_sto'), ('site_sto', 'site_lss'),
    ('site_mrs', 'site_reg'), ...
    ('site_sci', 'install_air'),  # 跨阶段依赖，手动添加
    ...
]
```

### 完整做法 (文献 Section V-B)
前序约束应从非叶子规范的 Büchi 自动机的 Hasse 图推导：
1. 对每个非叶子公式 φ^i_k，构建其 Büchi 自动机
2. 调用 `get_ordered_subtasks()` 提取子任务间的偏序关系 (Hasse diagram)
3. 区分 primitive subtask 和 composite subtask (Definition: PrimitiveSubtask, CompositeSubtask)
4. 合并所有偏序为全局偏序 → 任务网络 DAG (task_network.py: `produce_global_poset()`)
5. 传递归约得到最终任务网络 (`generate_global_poset_graph()`)

### 影响
- 手动边可能遗漏：例如 `site_obs` 没有任何前置约束，它可以最先执行，但文献中 φ^2_3 = ♦(site_mrs ∧ ♦(site_reg ∧ ♦site_obs)) 明确要求 site_mrs 先于 site_reg 先于 site_obs
- 跨阶段依赖 (如 site_sci → install_air) 从 L1 公式 ♦(φ^1_2 ∧ ♦φ^2_2) 的自动机结构推导，手动添加容易出错

### 修复方案
- 实现 `hltl_to_precedence_edges()` 的正确版本，能处理嵌套 AND
- 或从 Büchi 自动机的 Hasse 图自动提取

### 参考
- `hierarchical_ltl_stap/specification.py`: `build_hierarchy_graph()` 构建层次图
- `hierarchical_ltl_stap/task_network.py`: `build_buchi_graph_and_poset()` 提取偏序

---

## 问题 3: Dist_mat 使用欧氏距离，非 A* 路径距离 [中等]

### 现状 (adapter.py:82-87)
```python
Dist_mat[i][j] = np.sqrt(dx**2 + dy**2)  # 欧氏距离
```

### 问题
DTTA 分配时用欧氏距离估算能量消耗，但实际路径是 A* 绕障路径（经过障碍物绕行），距离更长：
- 分配阶段的能量估算是**乐观的**（低估实际消耗）
- 某些任务在分配时看起来能量可行，实际路径规划时可能需要充电
- 例如：从 depot (3.3, 7.0) 到 SCI (1.3, 8.3) 欧氏距离 ≈ 2.5km，但 A* 绕过 crater 后可能需要 3.5km

### 影响
- DTTA 分配结果可能不是实际最优的
- 能量惩罚 exp(-cost/budget) 基于欧氏距离，与实际不符
- 充电可行性循环中的 needs_charging() 也用欧氏距离

### 修复方案
- 在 adapter.convert_from_specs() 中，用 A* 路径距离构建 Dist_mat
- 或在 EnergyAwareDTTA 中使用 EnergyManager.compute_travel_cost()（但这也用欧氏距离）
- 最佳方案：预计算所有任务对之间的 A* 路径距离缓存

### 参考
- `full_pipeline_10.py`: `astar()` 函数已实现避障路径规划
- 需要在 adapter 阶段就引入 env 对象

---

## 问题 4: AutomatonFilter 只检查前序，不跟踪自动机状态 [严重]

### 现状 (automaton_filter.py:68-71)
```python
def get_valid_candidates(self, candidate_tasks, allocated_tasks):
    for j in candidate_tasks:
        if self.predecessors[j].issubset(allocated_tasks):
            valid.append(j)
```
只检查"所有前驱是否已分配"。

### 完整做法 (文献 Algorithm 3, line 4)
应跟踪每个叶子规范的 Büchi 自动机状态 q(φ)，判断：
1. 当前状态 q 是否在分解集 D_A(φ) 中 (允许 inspec switch)
2. 当前状态 q 是否为接受状态 (任务完成)
3. 父规范的自动机状态是否已接受 (UpdateNonLeafSpecs)

具体来说，搜索状态 v = (r, φ, s, q) 中：
- s 是所有机器人的状态
- q 是所有规范（叶子+非叶子）的自动机状态
- 切换条件：q ∈ D_A(φ) 且 q' ∈ D_A(φ')

### 影响
- 当前过滤器允许任何已满足前序的任务被分配，不管自动机进度
- 无法实现文献中的 interspec type I/II switch transitions
- 无法保证 H-LTLf 语义正确性

### 修复方案
- 需要先编译 Büchi 自动机 (问题 1)
- 然后实现自动机状态跟踪器
- 在 DTTA 循环中维护所有规范的自动机状态

### 参考
- `hierarchical_ltl_stap/product_ts.py`: PA 状态转移
- `hierarchical_ltl_stap/task_network.py`: 分解集提取

---

## 问题 5: 能量惩罚是启发式的，非形式化 [低]

### 现状 (energy_manager.py:222)
```python
penalty = math.exp(-cost / self.energy_budget)
```
指数衰减启发式。

### 文献做法 (Li et al., IEEE T-RO 2025)
DTTA 原始子模函数：
```
f(S) = Σ_{j∈S} M[a][j]·V[j] + Σ_{j∉S} M[a][j]·V[j]·exp(-d_min(j,S)/d_0)
```
能量感知扩展应该是：
```
f_energy(S) = f(S) × Π_{j∈S} energy_penalty(a, j)
```
其中 energy_penalty 应该保证子模性，以保持 (1-ε)/2 近似比。

### 影响
- 当前 exp(-cost/budget) 可能不满足子模性
- 近似比保证不成立
- 实际效果：对远距离任务惩罚过重或过轻

### 修复方案
- 设计满足子模性的能量惩罚函数
- 或证明 exp(-cost/budget) 保持子模性

---

## 问题 6: DTTA 充电可行性循环用欧氏距离 [中等]

### 现状 (energy_aware_dtta.py:320)
```python
if self.energy_manager.needs_charging(a, task_pos):
```
`needs_charging()` 内部用 `compute_travel_cost()` 即欧氏距离。

### 但实际路径规划阶段
`plan_paths_with_energy_manager()` 用 A* 路距 + `cost_override`。两个阶段的距离计算**不一致**。

### 影响
- DTTA 阶段认为不需要充电的任务，路径规划阶段可能需要充电
- 充电事件数量可能不匹配

### 修复方案
- 统一使用 A* 路径距离
- 或在 DTTA 阶段就使用 A* 路径缓存

---

## 问题 7: 后处理重分配在 DTTA 框架之外 [低]

### 现状 (full_pipeline_10.py)
```python
unallocated = [t for t in Tasks if t not in allocated_tasks]
if unallocated:
    for t in unallocated:
        # 贪心分配给任务最少的能力机器人
```

### 问题
- 这是 DTTA 框架之外的 ad-hoc 修复
- 不保证子模性或近似比
- 可能导致机器人负载不均衡

### 影响
- 实际运行中 13/19 任务被重分配（DTTA 只分配了 6 个）
- 说明 DTTA 分配效果较差，可能是因为能量惩罚过重或前序约束过严

### 修复方案
- 改善 DTTA 的能量惩罚函数
- 或放宽 automaton filter 的约束
- 或增加 DTTA 的共识轮数

---

## 哪些是完整的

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

---

## 修复优先级

| 优先级 | 问题 | 工作量 | 依赖 |
|--------|------|--------|------|
| P0 | 问题 1: Büchi 自动机编译 | 大 | 需要 ltl2ba 或替代工具 |
| P0 | 问题 4: 自动机状态跟踪 | 大 | 依赖问题 1 |
| P1 | 问题 2: 前序约束自动推导 | 中 | 依赖问题 1 |
| P1 | 问题 3: A* 距离矩阵 | 中 | 需要预计算 A* 缓存 |
| P1 | 问题 6: 统一距离计算 | 小 | 依赖问题 3 |
| P2 | 问题 5: 能量惩罚形式化 | 中 | 理论分析 |
| P2 | 问题 7: 重分配策略 | 小 | 改善 DTTA 效果 |

---

## 参考文献

1. Luo & Liu, "Simultaneous Task Allocation and Planning for Multirobots Under Hierarchical Temporal Logic Specifications", IEEE T-RO, 2025
   - 代码: `Hierarchical-LTL-STAP/hierarchical_ltl_stap/`
   - 核心: specification.py (H-LTLf 定义), task_network.py (任务网络构建), buchi.py (Büchi 编译)

2. Li et al., "Efficient Decentralized Parallel Task Allocation for Multiple Robots", IEEE T-RO, 2025
   - 核心: DTTA 算法，子模函数，(1-ε)/2 近似比

3. ltl2ba 工具
   - 将 LTL 公式编译为 Büchi 自动机
   - 需要非中文路径安装
   - 当前系统路径含中文，无法直接使用
