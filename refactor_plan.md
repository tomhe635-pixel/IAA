# 重构方案：场景从"月球探索"改为"月球基地建设"

## 目标

根据最新摘要，将代码场景从月球科学探测改为月球基地建设，任务从探测类改为基建类。
核心算法（能量感知 DTTA、自动机过滤、能量管理）**不改动**。

---

## 一、摘要中的 6 类功能单元

| 编号 | 功能单元 | 英文缩写 | 对应现有区域 |
|------|---------|---------|------------|
| 1 | 科学实验区 | SCI | PSR (Water Ice) |
| 2 | 样品储存分析设施 | STO | KREEP (Thorium) |
| 3 | 生命保障系统 | LSS | MAG (Magnetic Anomaly) |
| 4 | 巡视器维护补给站 | MRS | VOL (Volcanic Domes) |
| 5 | 表土采集加工区 | REG | MELT (Melt Sheet) |
| 6 | 地表观测通信中继站 | OBS | （新增） |

---

## 二、需修改的文件（6 个）

### 1. `grid_environment.py` — 区域和建筑重命名

**区域（ZONES）替换：**

| 现有 | 改为 | 颜色方案 | 图案 |
|------|------|---------|------|
| PSR (Water Ice) | SCI (Science Lab) | 蓝色系 | `///` |
| KREEP (Thorium) | STO (Storage & Analysis) | 紫色系 | `\\\` |
| MAG (Magnetic Anomaly) | LSS (Life Support) | 橙色系 | `...` |
| VOL (Volcanic Domes) | MRS (Maintenance & Resupply) | 红色系 | `ooo` |
| MELT (Melt Sheet) | REG (Regolith Processing) | 青色系 | `---` |
| （新增） | OBS (Observatory & Relay) | 棕色系 | `xxx` |

**建筑（BUILDINGS）替换：**

| 现有 | 改为 | 说明 |
|------|------|------|
| H1 (Habitat H1) | AIR (Airlock) | 气闸舱 |
| H2 (Habitat H2) | HAB (Habitat) | 居住舱 |
| L1 (Lab L1) | LAB (Laboratory) | 实验室 |
| L2 (Lab L2) | WH (Warehouse) | 物资仓库 |
| CC (Command Center) | CC (Command Center) | 指挥中心（保留） |
| S1 (Storage S1) | SOL (Solar Array) | 太阳能阵列 |
| M1 (Maintenance M1) | GAR (Garage) | 巡视器车库 |
| P (Power Station) | WTP (Water Treatment) | 水处理站 |
| RD (Robot Depot) | RD (Robot Depot) | 机器人库（保留） |

**充电站（CHARGING_STATIONS）保留不变**，数量和位置可微调。

---

### 2. `hltl_specification.py` — 任务定义改为基建类

**LunarMissionSpec.define_mission() 中的任务替换：**

#### Phase 1: 场地勘察（对应 φ1_2）
| 现有任务 | 改为任务 | 位置 | 说明 |
|---------|---------|------|------|
| survey_PSR | site_sci | SCI 区 | 科学实验区选址勘察 |
| survey_KREEP | site_sto | STO 区 | 样品储存设施选址 |
| survey_MAG | site_lss | LSS 区 | 生命保障系统选址 |
| survey_VOL | site_mrs | MRS 区 | 维护补给站选址 |
| survey_MELT | site_reg | REG 区 | 表土采集区选址 |
| （无） | site_obs | OBS 区 | 观测中继站选址 |

#### Phase 2: 设备安装（对应 φ2_2）
| 现有任务 | 改为任务 | 位置 | 说明 |
|---------|---------|------|------|
| check_H1 | install_air | AIR 建筑 | 气闸舱安装调试 |
| check_H2 | install_hab | HAB 建筑 | 居住舱模块安装 |
| calib_L1 | install_lab | LAB 建筑 | 实验设备安装校准 |
| upload_CC | setup_comm | CC 建筑 | 通信系统部署 |
| inv_S1 | install_sol | SOL 建筑 | 太阳能阵列安装 |
| fix_P | build_wtp | WTP 建筑 | 水处理站建设 |

#### Phase 3: 深度建设与验收（对应 φ3_2）
| 现有任务 | 改为任务 | 位置 | 说明 |
|---------|---------|------|------|
| deep_PSR | test_pressure | SCI 区 | 气密性测试 |
| deep_KREEP | calibrate_sensors | STO 区 | 传感器校准 |
| deep_MAG | seal_module | LSS 区 | 舱体密封处理 |
| deep_VOL | verify_integrity | MRS 区 | 结构完整性验证 |
| deep_MELT | commission_system | REG 区 | 系统联调验收 |

#### Phase 4: 循环巡检维护（对应 φ4_2）
| 现有任务 | 改为任务 | 说明 |
|---------|---------|------|
| patrol_A (PSR↔KREEP) | patrol_north（SCI↔STO） | 北区巡检 |
| patrol_B (MAG↔VOL) | patrol_south（LSS↔MRS） | 南区巡检 |

#### H-LTLf 公式更新：

```
L1: φ1 = G¬collision ∧ ◇(φ1_2 ∧ ◇φ2_2 ∧ ◇φ3_2 ∧ G◇φ4_2)

L2: φ1_2 = ◇(site_sci ∧ ◇(site_sto ∧ ◇(site_lss ∧ ◇(site_mrs ∧ ◇(site_reg ∧ ◇site_obs)))))
    φ2_2 = ◇(install_air ∧ ◇(install_hab ∧ ◇(install_lab ∧ ◇(setup_comm ∧ ◇(install_sol ∧ ◇build_wtp)))))
    φ3_2 = ◇(test_pressure ∧ ◇(calibrate_sensors ∧ ◇(seal_module ∧ ◇(verify_integrity ∧ ◇commission_system))))
    φ4_2 = G◇(patrol_north) ∧ G◇(patrol_south)

L3: φ1_3 = ◇(site_sci ∧ ◇(site_sto ∧ ◇site_lss))          — 北区选址
    φ2_3 = ◇(site_mrs ∧ ◇(site_reg ∧ ◇site_obs))            — 南区选址
    φ3_3 = ◇(install_air ∧ ◇(install_hab ∧ ◇install_lab))    — 舱体安装
    φ4_3 = ◇(setup_comm ∧ ◇(install_sol ∧ ◇build_wtp))       — 设施安装
    φ5_3 = ◇(test_pressure ∧ ◇calibrate_sensors)              — 验收A
    φ6_3 = ◇(seal_module ∧ ◇(verify_integrity ∧ ◇commission_system)) — 验收B
```

#### 机器人能力表更新：

| 机器人 | 类型 | 能力任务 |
|--------|------|---------|
| R1 | Builder | site_sci, site_sto, site_lss, test_pressure, calibrate_sensors |
| R2 | Builder | site_mrs, site_reg, site_obs, seal_module, verify_integrity, commission_system |
| R3 | Installer | install_air, install_hab, install_lab |
| R4 | Installer | setup_comm, install_sol, build_wtp |
| R5 | Patrol | patrol_north, patrol_south |
| R6 | Multi-purpose | 任意任务 |

---

### 3. `full_pipeline_10.py` — 同步更新

- `build_hltl_mission()` 中的 `task_defs` 替换为上述建设任务
- `zone_pos` 和 `bldg_pos` 字典改为新区域/建筑坐标
- `ROBOT_TYPES` 改为 `['Builder', 'Builder', 'Installer', 'Installer', 'Patrol', 'Multi-purpose']`
- `ROBOT_CAPABILITIES` 按新任务更新
- `precedence_edges` 按新的 H-LTLf 依赖关系更新
- `cyclic_routes` 改为 `patrol_north` 和 `patrol_south`
- 标题文字从 "Multi-Robot Lunar Exploration" 改为 "Multi-Robot Lunar Base Construction"

---

### 4. `animate_execution.py` — 更新场景映射

- `LUNAR_REGIONS` 字典改为基地功能区坐标：

```python
LUNAR_REGIONS = {
    'sci_zone':    (1.3, 8.3),   # 科学实验区
    'sto_zone':    (7.8, 7.3),   # 样品储存区
    'lss_zone':    (8.8, 3.8),   # 生命保障区
    'mrs_zone':    (2.7, 4.0),   # 维护补给区
    'reg_zone':    (5.3, 2.2),   # 表土采集区
    'obs_zone':    (6.0, 8.5),   # 观测中继区
    'base_camp':   (4.5, 6.5),   # 基地营（建筑群中心）
}
```

- 任务名和机器人名对应更新
- 标题从 "Lunar Exploration" 改为 "Lunar Base Construction"

---

### 5. `visualization.py` — 更新标签

- `plot_preliminary_results()` 和 `plot_single_scenario()` 中的标题/标签：
  - "Lunar Exploration" → "Lunar Base Construction"
  - "Energy-Aware DTTA for Multi-Robot Lunar Exploration" → "Energy-Aware DTTA for Multi-Robot Lunar Base Construction"

---

### 6. `task_context.md` — 更新文档

- 场景描述改为月球基地建设
- 任务表格全部替换
- H-LTLf 公式替换
- 机器人能力表替换
- 区域说明替换

---

## 三、不改的文件

| 文件 | 原因 |
|------|------|
| `config.py` | 参数结构不变，仅默认值可能微调 |
| `adapter.py` | 格式转换逻辑通用，不依赖具体任务名 |
| `automaton_filter.py` | 时序过滤逻辑通用 |
| `energy_manager.py` | 能量管理逻辑通用 |
| `energy_aware_dtta.py` | 核心算法不变（保留充电机制） |
| `hltl_bridge.py` | 桥接逻辑通用 |
| `main_framework.py` | 流程编排不变 |
| `lunar_environment.py` | 100km 大地图独立场景 |
| `path_planner.py` | 路径规划算法独立 |
| `integrated_animation.py` | 使用 100km 大地图，独立于基地场景 |

---

## 四、执行顺序

1. `grid_environment.py` — 先改区域和建筑定义（数据源）
2. `hltl_specification.py` — 改任务定义和 H-LTLf 公式
3. `full_pipeline_10.py` — 同步更新任务、分配、公式显示
4. `animate_execution.py` — 更新场景映射
5. `visualization.py` — 更新标签文字
6. `task_context.md` — 最后更新文档

---

## 五、验证方式

改完后运行以下命令验证：

```bash
PYTHON="D:/ProgramData/Anaconda3/python.exe"

# 验证地图生成
$PYTHON grid_environment.py

# 验证完整流水线（6机器人18任务）
$PYTHON full_pipeline_10.py

# 验证动画生成
$PYTHON animate_execution.py

# 验证主框架
$PYTHON main_framework.py --mode hltl --robots 4 --tasks 10
```

所有输出应使用新的基地建设术语，无 "PSR"、"KREEP"、"survey" 等旧探索术语残留。
