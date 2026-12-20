# LSTE `cut50try`｜方案 1：Clean-Room 极简导航内核重写与同台擂台评测方案

**版本** `2026-12-21` · **开发分支** `cut50try`（继承自 `newgen@280acf3`） · **对照基线** `newgen@280acf3` · **当前状态** 方案冻结，待按阶段实施

> **核心目标**  
> 在 **100% 保持任务产出目标、未知环境目标搜索效果、连续运动质量与零误报安全底线不变** 的前提下，采用 **Clean-Room（净室并行构建 + 同台擂台 PK）** 方式，用 **1 个单进程确定性导航内核 + 1 个极薄物理安全网关（合计 ≤ 3,800 行代码、≤ 50 个物理配置参数）**，彻底替代现行横跨 6 层进程代理、297 个脚本文件（`108,889` 行）、`335` 项 YAML 参数、7 套并行状态机与 5 层嵌套看门狗的庞大规则体系，实现 **全系统规则、规范与运行时代码削减 60%～75%+**。

---

## 1. 背景诊断：为什么现行架构可以砍掉 60%+ 而不损失任何效果？

对 `cut50try` 基线（`newgen@280acf3`）的全量静态扫描显示，当前仓库非测试工程共 **466 个文件、156,298 行**，其中 `src/` 运行时源码达 **328 个模块、118,253 行**，`scripts/config/pipeline_defaults.yaml` 含 **335 个配置项**。按职责拆解现有复杂度来源：

| 复杂度分类 | 现行代码与规则载体 | 规模占比 | 第一性原理诊断 | `cut50try` 处置策略 |
| :--- | :--- | :---: | :--- | :--- |
| **1. 核心物理与算法资产** | `MiniCPM` 提示缓存、`WeDetect`（FP16+按需四裁块）、120 角箱周期核 GP、Portal 切分与房间语义分 $s_p$、拍摄时刻 TF 射线对齐与沿途视差三角化（B4）、`StreamingNavfn` + `PersistentTEB` 热交接（B1/B2）、激光前向制动限速 | **~25%** | **真金核心**——真正决定发现率、探索顺序、连续速度与安全性的数学与物理机制 | **100% 保留**，提取为无副作用的纯算子与单进程内存态调用 |
| **2. 多进程拆分导致的“分布式事务税”** | `global_frontier` → `goal_manager` → `teb_goal_bridge` → `move_base` → `teb_turn_supervisor` → `cmd_vel_mux` 跨进程传话链；10 字段 `PlannerCommandContract`；`graph vs observation` 双轨所有权；墓碑账本；5 层互相抢权的超时看门狗 | **~40%** | **人造复杂度**——将同一个决策大脑切碎在 5–6 个异步 ROS Python 进程中，为防消息乱序、旧指令残留与释放丢包而层层打补丁（`newgen` A1/A3/A4 均源于此） | **彻底消灭**——合并为单进程 `20 Hz` 确定性 Tick 内核，直连 C++ `StreamingNavfnPlanner` |
| **3. 同一概念的双轨/三轨造轮子** | ① `score_node + state_node`（`PASS/SUS-A,B,C/LOCKED`）与 `goal_manager` 内部独立候选/观测门控/完成计数器并存；② 四阶段门洞往返认证体操 + 7 状态 `PortalTransaction` + `WorkItem` + `PortalProbeLedger` + 10 类 `EvidenceContract` 并存 | **~20%** | **历史叠床架屋**——旧状态机不敢删、新需求在旁边另起炉灶，导致同一检测框被两套状态机同时滤波、同一空间待办被三本账本重复记账 | **单轨归一**——单一 `TargetHypothesis` 生命周期 + 流式过门观察与 3 层词典序动作队列 |
| **4. 停用平行宇宙与过度碎片化规范** | `rl_navigation/SAPPO`、`GroundingDINO`、旧 `gp_frontier_*`（17 文件）、`legacy_connector`、默认关闭的 `graph_route_planner`（TSP ~6,800 行）、14 个 `LSTE_NEWGEN_*` 双轨开关、`11,563` 行在线规则归因器、过时 `rltest` 规范 | **~15%** | **技术债沉淀**——早期探索路线未清理，“按职责拆文件”异化为 297 个碎片文件与深层 Mixin 迷宫 | **擂台期旁路隔离，胜出后一次性物理清除**；重构精简版 `AGENTS.md` |

---

## 2. 方案 1 总体架构设计（Clean-Room 双内核同台机制）

### 2.1 核心工程原则

1. **不动裁判、不动感知前端、不动 C++ 局部优化器**：
   - 原封不动复用 `lste_task_node`、`lste_prompt_node`、`lste_wedetect_det_node`（保证视觉输入 100% 一致）；
   - 原封不动复用 `slam_gmapping` 与 `move_base` 内部的 `StreamingNavfnPlanner` + `PersistentTebLocalPlanner`（`persistent_navigation_plugins.cpp` 已原生支持 `/lste/persistent_execution/mission_command` 流式目标与走廊等价热替换）；
   - 原封不动复用外部评测与健康裁判（`repeat_local_search.py`、`run_ten_attempts.py`、`lste_health_audit.py`、`lste_navigation_metrics.py`、`audit_search_attempt.py`、`analyze_navigation_metrics.py`），确保新旧内核在**同一把尺子**下同台对比。
2. **一键双轨切换（`LSTE_KERNEL=legacy | slim`）**：
   - 在 `scripts/config/pipeline_defaults.yaml` 与 `scripts/lifecycle/` 启动层仅新增一个顶层枚举开关 `LSTE_KERNEL`（开发期默认 `legacy`，保持现网行为零改动；评测与开发时指定 `LSTE_KERNEL=slim` 启动新内核）。
3. **严格代码预算（LOC Hard Cap）**：
   - 新内核全部 Python 模块统一置于 `src/lste_topo_access/scripts/slim/`（及底盘安全网关），**总代码量硬上限控制在 `3,800` 行以内、模块数控制在 `9` 个以内、配置项控制在 `48` 项以内**。任何新增规则若无法解释其不可替代的物理几何必要性，一律禁止合入。

### 2.2 运行时进程与数据流拓扑对比

#### 现行 `LSTE_KERNEL=legacy`（10 个自研业务节点，18 个 tmux 窗口）
```text
[Task] -> [Prompt/MiniCPM] -> [WeDetect] -> [ScoreNode] -> [StateNode (PASS/SUS/LOCK)]
                                   |                            |
[GMapping /map] -> [GlobalFrontier (8.5w LOC)] ---> [GoalManager (1.1w LOC)]
                         ^                                      |
                         +--- (terminal/replan/lease) --- [TebGoalBridge (1.24w LOC)]
                                                                |
                                                     [move_base: Navfn + TEB]
                                                                |
                                                     [TebTurnSupervisor (4.6k LOC)]
                                                                |
                                            (10-field contract) v
                                                     [CmdVelMux + VisualAlign] -> /cmd_vel
```

#### 新架构 `LSTE_KERNEL=slim`（4 个自研业务节点，极致扁平闭环）
```text
[Task] -> [Prompt/MiniCPM] -> [WeDetect] (/lste/detections)
                                   |
                                   v
[GMapping /map] --------> +---------------------------------------------------+
[/pro3/rlscan]  --------> |        lste_slim_navigator (Single Process)       |
[/pro3/wheel_odom] -----> |  1. TF Snapshot Ray & Along-Route Parallax (D01/B4)|
[TF map->odom->cam] ----> |  2. Single TargetHypothesis Tracker + A6 Events   |
                          |  3. 120-bin Periodic GP + Streaming Place-Portal  |
                          |  4. Async Navfn Prefetch + 3-Tier Lexicographic   |
                          |  5. Unified Progress Watchdog (1 Watchdog Total)  |
                          +---------------------------------------------------+
                             |                        |                    |
     PersistentGoalCommand   |                        | phase_hint         | 兼容裁判话题 (40 LOC):
     (/lste/persistent_      v                        | & task_done        | /lste/task_done (Bool)
      execution/mission_  [move_base]                 v                    | /lste/final_goal (Pose)
      command)            (StreamingNavfn +   [lste_slim_safety_mux]       | /lste/scores & /lste/state
                           PersistentTEB) ------> 1. Kinematic Brake       +---> [Unmodified Referee:
                           (/lste/cmd_vel/teb)    2. Pre-Align (>80 deg)          health_audit / metrics /
                                                  3. Terminal Visual Align        audit_search_attempt]
                                                  4. Forward-Only & Lock0
                                                      |
                                                      v
                                                  /cmd_vel
```

---

## 3. 新内核具体实现细节（9 个高内聚模块规格说明书）

新内核全部源码存放于 `src/lste_topo_access/scripts/slim/`（入口脚本暴露于 `scripts/` 供 `rosrun` 调用），严格划分为以下 **9 个模块（总预算 ~3,600 LOC）**：

| 序号 | 模块路径 | 行数预算 | 单一核心职责 | 替代的旧模块群 |
| :---: | :--- | :---: | :--- | :--- |
| 1 | `slim/slim_config.py` | ~180 LOC | 48 项具备明确物理量纲的不可变 `dataclass` 配置加载与校验 | `pipeline_defaults.yaml` 中 ~280 项导航胶水参数与多处 `rospy.get_param` fallback |
| 2 | `slim/slim_geometry.py` | ~420 LOC | 拍摄时刻 TF 相机射线投影、多视角最小二乘三角化、平面栅格切分与连通域算子 | `goal_manager_projection`、`target_ray_hypothesis`、`global_frontier_geometry` 等十余个几何脚本 |
| 3 | `slim/slim_gp_portals.py` | ~480 LOC | 120 角箱周期核 GP 激光自由距离后验（式 4）、局部开口极值提取与门洞截面几何测量 | `gp_branch_frontier`（2,446 行）及 `gp_*` 系列（6,259 行） |
| 4 | `slim/slim_topo_graph.py` | ~620 LOC | 持久 `Place–Portal` 有向图、门内法向锥语义累积 $s_p$（式 5）、流式过门提交、边界消解与 B3 早退 | `global_frontier_portal_*`（13,234 行）、`work_items`（3,226 行）、`evidence_contract`（963 行）等 |
| 5 | `slim/slim_target_tracker.py` | ~520 LOC | 单一目标假设追踪（`SIGHTED→LOCATED→APPROACH→DONE`）、沿途视差复用（B4）、假阳性 3D 拉黑与 A6 事件 | `lste_score_node`、`lste_state_node`、`goal_manager_target_*`（3,779 行）、`newgen_a6_events` |
| 6 | `slim/slim_scheduler.py` | ~480 LOC | 异步有界 `Navfn` 批量可达性校验、路线滚动预取（B1/B2）与 3 层严格词典序动作选择器 | `global_frontier_selection_*`、`planning_*`、`candidate_*`、`graph_route_*`（合计 >19,000 行） |
| 7 | `slim/slim_execution.py` | ~360 LOC | 直连 `StreamingNavfnPlanner` 指令安装、走廊热交接复核与**全系统唯一物理进展看门狗** | `teb_goal_bridge_*`（32 文件 12,403 行）、`route_lease`、`execution_watchdogs` |
| 8 | `lste_slim_navigator.py` | ~280 LOC | ROS 节点薄入口、`20 Hz` 单线程确定性 Tick 主循环、传感器快照同步及 4 个兼容裁判话题输出 | `lste_global_frontier_node`、`lste_goal_manager`、`LifecycleManager` 跨节点胶水 |
| 9 | `lste_slim_safety_mux.py` | ~260 LOC | 激光净空运动学制动限速、曲率平滑调速（B5）、$>80^\circ$ 原地预对准、末端授权视觉微调、禁倒车与锁零 | `lste_cmd_vel_mux_node`（1,194 行）+ `teb_turn_supervisor_*`（9 文件 4,601 行） |

### 3.1 感知投影与单轨目标假设追踪（`slim_geometry.py` + `slim_target_tracker.py`）

**彻底废除 `PASS / SUSPICIOUS (Sus-A/B/C) / LOCKED` 与 `GoalManager` 双轨状态机**，合并为单一物理假设流：

1. **严格拍摄时刻 TF 对齐（保留 D01 安全护栏）**：
   - 收到 `/lste/detections`（携带 `header.stamp` 源图像时间戳）后，丢弃图像年龄 $> 1.0\text{ s}$ 的陈旧帧；
   - 查询 `header.stamp` 时刻的 `map <- camera_optical_frame` 精确 TF（容差 `0.15 s`，缺失则本帧仅计非空间统计、绝不用最新车体位姿硬拼旧射线），将检测框像素中心 $(c_x, c_y)$ 通过相机内参矩阵 $\mathbf{K}$ 转为世界平面单位观测射线 $(\mathbf{o}_k, \mathbf{d}_k)$。
2. **环境与上下文线索直接入图**：
   - `env_dets` 中匹配正向线索 $\mathcal{R}$ 或负向线索 $\mathcal{N}$ 的词项，按当前机器人所在 `Place` 及相机光轴与门洞内法向夹角条件（见 §3.2）直接更新对应 `Place` 的语义词频集合，不再触发耗时的原地 5 角度扫头（`ContextObservationPolicy` 直接废除）。
3. **单一目标假设表（`TargetHypothesis`）四阶段生命周期**：
   - **`SIGHTED`（初见记录）**：匹配目标类别/属性的检测框（`score >= 0.20`, `max(w, h) >= 0.01`），若其射线与距其最近的 `FALSE_POSITIVE` 拉黑区不冲突，则创建或关联到已有假设 `track_id`，缓存最近 $K=8$ 条具有不同拍摄原点的观测射线 $\{(\mathbf{o}_k, \mathbf{d}_k, s_k, t_k)\}$（同时输出 A6 `DETECTED` 事件）。
   - **`LOCATED`（沿途视差优先三角化，融合 D02 + B4）**：
     - 在机器人**正常执行当前探索或过门路线途中**，每收到新射线即自动求解二维法向最小二乘交点：
       $$\hat{\mathbf{p}}_{\text{obj}} = \left(\sum_{k} w_k (\mathbf{I} - \mathbf{d}_k \mathbf{d}_k^\top)\right)^{-1} \sum_{k} w_k (\mathbf{I} - \mathbf{d}_k \mathbf{d}_k^\top)\mathbf{o}_k$$
     - **几何准入硬条件**：横向平移基线 $b_\perp = \max_{i,j} \|(\mathbf{o}_i - \mathbf{o}_j)_\perp\| \ge 0.20\text{ m}$、射线最大夹角 $\in [3^\circ, 90^\circ]$、前向深度 $d_k \in [0.25, 8.0]\text{ m}$、均方根正交残差 $e_{\text{rms}} \le 0.15\text{ m}$（彻底拦截原地纯旋转产生的伪深度）。
     - **按需补视差（仅在自然基线不足时触发）**：若连续命中 $\ge 2$ 帧（或单帧 `score >= 0.45`）但沿当前路线剩余航程已不足以提供 $0.20\text{ m}$ 横向基线，才在目标射线左前 $+45^\circ$ / 右前 $-45^\circ$（步长 `0.9 m`）择一经 `Navfn` 校验可达的斜向视差观察点派发。一旦途中满足几何准入，立即升级为 `LOCATED`（同步记录 A6 `LOCKED` / `VERIFIED` 事件）。
   - **`APPROACH_VERIFY`（可达安全视点逼近与负证据拉黑）**：
     - 围绕 $\hat{\mathbf{p}}_{\text{obj}}$ 在已知自由空间采样安全观察环（距离目标 $0.85\text{ m} \sim 1.45\text{ m}$、净空 $\ge 0.55\text{ m}$、视线无已知墙体遮挡），经 `Navfn` 验证后平顺逼近；随新观测动态微调视点（位移跳变 $< 0.25\text{ m}$ 时不重刷指令）。
     - **干脆利落的假阳性退回**：到达观察视点包络（距视点 $\le 0.50\text{ m}$）并开启末端重观察后，若连续 $\ge 4$ 帧独立新鲜图像（且涵盖 $\ge 2$ 个相差 $> 12^\circ$ 的朝向或 $> 0.15\text{ m}$ 的视点）均无目标检出，立即将该假设标记为 `FALSE_POSITIVE`，对其估计坐标半径 `0.90 m` 建立抑制区，**当帧无缝退回拓扑探索**（消除旧代码中 `target_candidate_room_search` 无限死循环的隐患）。
   - **`DONE`（严格完成确认）**：
     - 满足安全观察距离与轨迹一致性下，累计 $\ge 3$ 帧**不同源图像时间戳**的新鲜有效检测（`score >= 0.40`，归一化框任一维 $\ge 0.06$，时间跨度 $\ge 0.30\text{ s}$，源图年龄 $\le 0.75\text{ s}$），立即置 `/lste/task_done = true`（记录 A6 `REACHED`），底盘锁零结束。

### 3.2 GP 开口发现与流式 `Place–Portal` 拓扑图（`slim_gp_portals.py` + `slim_topo_graph.py`）

**彻底废除“进门 → 停 1s → 转身 → 退回路口”的四阶段往返认证状态机、10 类 `EvidenceContract` 与三重账本**，保留核心数学表示并升级为**流式单次过门机制**：

1. **120 角箱周期核 GP 开口提议 + 栅格截面锚定**：
   - 将最新二维激光扫描按 $N_\theta = 120$ 角箱提取保守自由距离，利用周期核 $k(\theta, \theta') = \exp\left(-2\sin^2((\theta-\theta')/2)/\ell^2\right)$ 计算方向自由距离后验均值 $\mu_t(\theta)$ 与方差 $\sigma_t^2(\theta)$（式 4，固定 $120 \times 120$ 预求逆核矩阵，单次耗时 $< 0.5\text{ ms}$）；
   - 在后验峰值方向结合当前栅格地图提取真实物理门洞/通道截面（两端障碍锚点 $\mathbf{p}_L, \mathbf{p}_R$、宽度 $w \in [0.65, 2.8]\text{ m}$、中心 $\mathbf{c}_e$ 与指向未知/目的侧的单位法向 $\mathbf{n}_e$），通过空间位置与法向一致性（匹配半径 `0.60 m`、$\mathbf{n}_e \cdot \mathbf{n}_{e'} > 0.5$）增量关联至持久边集合 $\mathcal{E}_t$。
2. **轻量截面切分与 `Place` 空间归属（保留 D10）**：
   - 在当前 `known-free` 栅格副本上绘制所有已认证 `Portal` 的切分线段，做一次连通域染色即可在 $< 3\text{ ms}$ 内获得每个 `Place` $p \in \mathcal{P}_t$ 的精确空间掩码 $\Omega_p$；
   - 当前未知边界（free 与 unknown 邻接弧段，最小弧宽 $\ge 0.70\text{ m}$）按空间掩码自动归属到对应 `Place` 的 `frontiers` 集合；已被新地图观测覆盖为自由空间或紧邻实墙的旧边界自动消解（保留 D11 的跨视点自然消解，无需 3,200 行 `WorkItem` 状态账本）。
3. **防串味的房间语义评分 $s_p$（保留物理视角锥护栏）**：
   - **采样几何门控**：仅当机器人已接近或越过门洞平面（有向深度 $d_{\text{signed}} \ge -0.25\text{ m}$）且相机朝向落在门内法向锥（$|\angle(\mathbf{h}_{\text{cam}}, \mathbf{n}_e)| \le 45^\circ$，转向期延伸不超 $90^\circ$，**背门回程绝不采样**）时，才将检测到的正负环境词归入该目的 `Place`；
   - **评分公式（式 5）**：计算去重概念覆盖率 $\kappa_p^+, \kappa_p^- \in [0, 1]$，通过零锚点分段 Logistic 饱和映射得出 $s_p = \mathrm{clip}(\phi_+(\kappa_p^+) - \lambda_- \phi_-(\kappa_p^-), -1, 1)$。
4. **流式过门观察与 B3 证据早退（砍掉 ~8,000 行认证体操的核心颠覆）**：
   - 机器人不再做“特意进门停 1 秒又退回走廊”的往返折返动作：
     - **路过顺路窥视**：在走廊正常行驶经过侧门且自然视角落入视角锥时，免费累积该 `Portal` 的初步 `peek_score`；
     - **进入即决策**：当选中某 `Portal` 跨入门内观察点（门内 $+0.45\text{ m}$）时，边平滑减速进入边采集门内激光与视觉：
       - 若 $s_p \ge 0$ 或发现新的内部子门洞（如 `env06` 的 `B2 -> B3`）或大面积深层未知区：**原地直接留在该 `Place` 继续展开（零折返）**；
       - 若满足 **B3 早退判据**（非根 `Place`、门内可见激光射线已被实墙闭合、有效未知边界簇为 0、无未探索子门洞，且无任何目标候选或 $s_p < 0$）：**立即将该 `Place` 标记为 `exhausted`（若有残余低价值边角则标为 `deferred`），当场掉头前往下一分支，无需硬等 6～8 秒驻留窗口**。

### 3.3 三层严格词典序调度与滚动预取（`slim_scheduler.py` + `slim_execution.py`）

**彻底废除 10 类 `EvidenceContract`、6,800 行 `GraphRoutePlanner`（TSP）与多级加权魔法公式**，所有候选统一经单后台线程有界 `Navfn` 池校验可达路径长度 $L_{\text{path}}$ 与首段切线角差 $|\Delta\theta_0|$ 后，按以下 **3 层严格词典序（Lexicographic Order）** 唯一确定动作：

1. **`Tier 1` — 有效目标假设（最高优先级）**：
   - 若存在 `LOCATED / APPROACH_VERIFY` 目标假设 $\rightarrow$ 选择其最优可达安全观察视点；
   - 若存在待补视差的 `SIGHTED` 强候选 $\rightarrow$ 选择可达的 $\pm 45^\circ$ 斜向视差视点。
2. **`Tier 2` — 当前活跃非负分 `Place` 局部完成（保持 DFS 空间局部性，防走廊反复横跳）**：
   - 若当前所在 `Place` 满足 $s_p \ge -0.05$ 且仍有可达未消解边界簇或内部高分未跨子 `Portal`（保障 `env06` 进 `B2` 后自然穿过内门进 `B3`） $\rightarrow$ 按 $J_{\text{local}} = L_{\text{path}} + 0.8\,|\Delta\theta_0|$ 贪心选择最顺路的下一个视点。
3. **`Tier 3` — 跨空间语义拓展、DFS 回溯与暂缓分支恢复**：
   - **3a（正向/未知 Portal 拓展）**：对当前及已知拓扑前沿上未跨越且未暂缓的 `Portal`（对于需拐弯 $|\Delta\theta_0| > 60^\circ$ 且门外已窥视到明显负分 $s_p < -0.10$ 的侧门，自动标为 `deferred` 先跳过，直取中部丁字口免进负分西屋的收益），按效用率 $U(e) = \frac{1.0 + \max(s_p, 0)}{L_{\text{path}} / v_{\text{nom}} + |\Delta\theta_0| / \omega_{\text{nom}} + 2.0}$ 降序选择；
   - **3b（DFS 父节点回溯）**：当前 `Place` 局部耗尽时，沿 DFS 树父边回溯至最近拥有未完成 `Tier 2 / 3a` 候选的祖先 `Place`；
   - **3c（语义误导自动恢复，10 行代码替代 D07）**：当全图 `Tier 1 / 2 / 3a` 均为空时，自动按距离由近及远解冻此前被标为 `deferred` 的低语义 `Portal` 并展开，直至找到目标或全图物理可达边界 100% 耗尽。

**无缝滚动预取与热交接（保留 B1/B2 精髓）**：
- 当机器人沿当前激活路径剩余距离 $L_{\text{rem}} \le 1.2\text{ m}$（或剩余预计行驶时间 $\le 2.0\text{ s}$）时，`slim_scheduler` 后台线程提前完成上述词典序下一候选 `next_goal` 的 `Navfn` 路径预计算；
- 一旦进入当前点交接包络（探索观察点 $0.55\text{ m}$）且预取路径前 $2.0\text{ m}$ 走廊在最新局部栅格中无新增障碍、转向衔接角 $< 65^\circ$，立即通过 `/lste/persistent_execution/mission_command`（递增 `seq_id`）将新目标流式推入 `StreamingNavfnPlanner`，实现 **零停车平滑弧线过渡**。

**全系统唯一进展看门狗（1 套替代原 5 套）**：
- 仅在 `slim_execution.py` 维护唯一计时器：任何激活导航动作在 **ROS 时间**内，只要每 `8.0 s` 窗口满足 **物理里程计位移 $\ge 0.12\text{ m}$** 或 **朝向目标航向误差收敛 $\ge 0.12\text{ rad}$** 或 **处于显式末端观察采样窗口（$\le 2.5\text{ s}$）**，即判定健康；
- 一旦触发 `8.0 s` 无物理进展：第 1 次向 `move_base` 触发局部清障与重规划；若累计 `16.0 s` 仍无进展，直接将该视点坐标拉黑 `120 s`（标记当前候选 `blocked`，不误判整个房间完成）并当帧切换下一词典序候选。

### 3.4 极薄底盘安全网关（`lste_slim_safety_mux.py`，~260 LOC）

直接订阅 `/lste/cmd_vel/teb`、`/pro3/rlscan`、`/pro3/wheel_odom` 及 `slim_navigator` 发出的轻量控制意图（含 `phase`、`route_initial_yaw`、`target_box_cx`、`task_done`），以 `20 Hz` 输出最终 `/cmd_vel`：

1. **任务完成硬锁零**：`task_done == True` 时无条件输出 $(0, 0)$。
2. **大角度首段切线原地预对准（替代 4,600 行 `teb_turn_supervisor`）**：
   - 当新路线首段切线与当前车头夹角 $|\Delta\theta| > 80^\circ$ 时进入 `PRE_ALIGN`；若 360° 激光扫描最小距离 $> r_{\text{robot}} + 0.02\text{ m} = 0.32\text{ m}$，输出纯角速度 $\omega = \mathrm{clip}(1.4\,\Delta\theta, -\omega_{\max}, \omega_{\max}), v = 0$，直至 $|\Delta\theta| \le 25^\circ$（或单次旋转达 $3.0\text{ s}$ 上限）后切回 `TEB_PASS_THROUGH`。彻底消除禁倒车底盘在背向路径起点时的 TEB 零速死锁，同时保住正常弯道 `~89%` 的边走边转比例。
3. **前向净空运动学制动限速与平滑调速（保留 Governor + B5）**：
   - 硬件 `forward_only`：将任何 $v_{\text{in}} < 0$ 钳为 $0$（若同时存在转向意图 $|\omega_{\text{in}}| > 0.05\text{ rad/s}$ 则保留角速度防卡死）；
   - 激光前向扇区净空 $d_{\text{clear}}$ 运动学硬上限：$v \le \min\left(v_{\max}, \sqrt{2 a_{\text{dec}} \max(0, d_{\text{clear}} - d_{\text{gap}})}\right)$（$a_{\text{dec}}=0.60\text{ m/s}^2, d_{\text{gap}}=0.45\text{ m}, v_{\max}=0.50\text{ m/s}$）；
   - 曲率与可见性平滑限速（B5）：在急弯或存在未定位 `SIGHTED` 小目标候选时，带一阶低通平滑下调线速度上限，避免急停抖动与运动模糊漏检。
4. **末端授权视觉居中（物理根除 A1 冲突）**：
   - **仅当且仅当** `phase == TERMINAL_ALIGN`（机器人已进入安全观察视点包络、准备采集最终确认帧但目标框偏离画面边缘 $|c_x - 0.5| > 0.22$）时，才允许视觉比例项叠加微调角速度；在探索、过门、斜向补视差（`PARALLAX`）和途经逼近期间，视觉模块**零方向盘控制权**。

---

## 4. 规则与规范瘦身清单（从 335 项配置与冗余规范砍至 < 50%）

### 4.1 配置参数瘦身对照（`335` 项 $\rightarrow$ `48` 项，削减 `85.7%`）

新建 `scripts/config/slim_defaults.yaml`，仅保留 **4 组共 48 个具备明确物理意义与量纲的参数**，禁止“代码硬编码一套、ROS param 默认一套、YAML 再覆盖一套”的三重歧义：

| 参数分组 | 参数数量 | 保留的核心参数项 | 被彻底砍掉的旧参数群（合计砍掉 ~287 项） |
| :--- | :---: | :--- | :--- |
| **1. 底盘几何、动力学与安全限速** | **12 项** | `robot_radius (0.30)`, `min_obstacle_dist (0.22)`, `planning_clearance (0.62)`, `max_linear_speed (0.50)`, `max_angular_speed (0.80)`, `brake_decel (0.60)`, `brake_min_gap (0.45)`, `xy_goal_tolerance (0.50)`, `pre_align_enter_deg (80)`, `pre_align_exit_deg (25)`, `angular_deadband (0.02)`, `forward_only (true)` | 全部 `SAPPO_*`（33 项）、`TURN_CONNECTOR_*`、`TEB_NATIVE_REORIENTATION_*`（7 项）、`MUX` 事务合同开关与微反转滞回魔法参数 |
| **2. 视觉感知与提示流** | **12 项** | `task_json`, `task_id`, `vllm_model`, `prompt_cache_enabled`, `wedetect_variant`, `wedetect_runtime`, `score_threshold (0.20)`, `nms_iou (0.70)`, `spin_hz (10.0)`, `max_image_age_s (1.0)`, `small_object_tile_enabled (true)`, `tile_interval_s` | 旧 `DINO_*` 参数、`PASS/SUS/LOCK/EXHAUSTED` 四档不同推理间隔、`DETECTION_TRACKING_MODE` 等未启用跟踪参数 |
| **3. 拓扑图、GP 与语义评分** | **12 项** | `gp_angle_bins (120)`, `gp_length_scale`, `portal_width_min/max (0.65/2.80)`, `portal_match_radius (0.60)`, `frontier_min_gap_m (0.70)`, `room_view_core_deg (45)`, `room_turn_defer_deg (60)`, `pos_logistic_mid/steep`, `neg_logistic_mid/steep`, `neg_penalty_weight (0.70)`, `prefetch_lookahead_m (1.20)` | 门洞认证往返重试/冷却/驻留/交接预算（18 项）、航向豁免分差/保持窗口/次数预算、区域停滞/墙钟兜底等几十项重叠参数 |
| **4. 目标几何确认与统一看门狗** | **12 项** | `sight_min_score (0.20)`, `parallax_min_baseline_m (0.20)`, `triangulation_max_rms_m (0.15)`, `observe_dist_min/max (0.85/1.45)`, `done_min_score (0.40)`, `done_min_box_size (0.06)`, `done_min_fresh_hits (3)`, `done_min_hold_s (0.30)`, `false_pos_empty_frames (4)`, `action_progress_timeout_s (8.0)`, `action_block_ttl_s (120.0)` | `SUSPICIOUS_WINDOW`、`STATE_SUBTYPE_*`、`TARGET_LOCK_ENTER/EXIT_*`（8 项）、`CONTEXT_GOAL_*`（6 项）、`REACQUIRE_*`、14 个 `LSTE_NEWGEN_*` 临时补丁开关 |

### 4.2 仓库工程规范（`LSTE/AGENTS.md`）重构要点（在 M5 阶段正式落地）

1. **模块内聚预算制**：核心导航运行时总文件数 **严禁超过 15 个**、单文件控制在 `200–700` 行内聚区间；废除导致 297 个碎片文件与跨文件 Mixin 跳转的过度拆分惯例。
2. **反补丁铁律（Anti-Patch Rule）**：严禁为单一回放案例新增特判 `if-else` 开关或新超时计时器；任何故障修复必须归结为**几何约束、可达性代价或状态机合并**，且每新增 1 个配置项必须论证为何现有 48 项物理参数无法覆盖，原则上“增一删一”。
3. **清理过时规范与轻量取证**：彻底删除早已废弃的 `Fixed-Goal Test Logs (rltest)` 章节；将 `11,563` 行的在线故障规则分类器规范瘦身为 **客观黑匣子快照规范**——运行时仅维护有界内存环并在动作超时/终止时原子落盘单文件 JSON 客观状态（位姿、激光极小值、当前候选列表、激活路线、最近检测框），根因归类统一收归离线分析脚本。

---

## 5. 分阶段实施步骤计划（Step-by-Step Roadmap）

> **执行铁律**：在 M0–M4 擂台赛全周期内，**不修改、不破坏 `legacy`（`newgen@280acf3`）任何一行业务逻辑**，确保随时可通过 `LSTE_KERNEL=legacy` 与 `LSTE_KERNEL=slim` 在同一容器内进行同台 A/B 对照。

### M0：双轨开关桩、目录骨架与基线冻结（预计 ~150 LOC）
- **具体工作**：
  1. 建立 `src/lste_topo_access/scripts/slim/__init__.py`、`slim/slim_config.py` 与 `scripts/config/slim_defaults.yaml`；
  2. 在 `scripts/config/pipeline_defaults.yaml` 增加 `LSTE_KERNEL: legacy`（默认保持 `legacy`）；在 `scripts/lifecycle/run_pipeline_tmux.sh` 及 `scripts/lifecycle/nodes/windows/*.sh` 增加 `if [[ "$LSTE_KERNEL" == "slim" ]]` 分流分支（`slim` 模式下仅启动 `pro3`、`task`、`vllm`、`prompt`、`detector`、`gmapping`、`move_base`、`slim_navigator`、`slim_safety_mux`、`vis`、`health`、`metrics`）；
  3. 编写 `scripts/tools/audit_code_complexity.py` 自动统计 `slim` 内核的总行数、文件数、配置参数数与圈复杂度（作为每次提交的 CI 硬门禁）。
- **准出条件（Exit Gate）**：`LSTE_KERNEL=legacy` 启动与现有单测 100% 绿灯；复杂度审计脚本可一键输出量化报表。

### M1：极薄安全网关 + 直连 `StreamingNavfn` 连续运动闭环（累计 ~980 LOC）
- **具体工作**：
  1. 实现 `lste_slim_safety_mux.py`（前向运动学制动限速、禁倒车、`>80°` 原地预对准、B5 平滑限速、`task_done` 锁零）；
  2. 实现 `slim/slim_execution.py`（直连 `/lste/persistent_execution/mission_command` 驱动 `StreamingNavfnPlanner` + `PersistentTebLocalPlanner`，监听进展并实现唯一 `8.0 s` 物理进展看门狗）；
  3. 编写离线单测 `test_slim_m1_motion.py` 及多航点巡航冒烟模式（给定 `env04` 一串走廊与急转弯折返航点序列）。
- **准出条件（Exit Gate）**：在 `env04` 中连续跑完含 `180°` 掉头、窄门穿越与近障的 8 个航点序列：0 碰撞（`scan_min >= 0.22 m`）、交接间隙 `P50 <= 0.50 s`、边走边转 `arc_pct >= 85%`、0 死锁。

### M2：120 角箱 GP 开口提取 + 流式 `Place–Portal` 拓扑与语义探索（累计 ~2,560 LOC）
- **具体工作**：
  1. 实现 `slim/slim_geometry.py`（栅格切分、连通域染色、TF 快照闭包）；
  2. 实现 `slim/slim_gp_portals.py`（120 角箱周期核 GP 后验与门洞截面几何锚定）；
  3. 实现 `slim/slim_topo_graph.py`（流式过门提交、门内法向锥语义评分 $s_p$、跨视点边界消解、B3 无支持负分房早退、`deferred` 分支暂缓与耗尽解冻）；
  4. 实现 `slim/slim_scheduler.py` 的异步有界 `Navfn` 校验池、滚动预取（B1/B2）与 `Tier 2 / Tier 3` 词典序选择。
- **准出条件（Exit Gate）**：在关闭目标终止（纯拓扑+语义探索模式）下，分别在 `env04`、`env06`、`env05` 跑通自主探索：
  - `env04` 中部丁字口自动暂缓负语义侧屋、优先展开高语义目标区，无目标时能回溯解冻暂缓屋；
  - `env06` 100% 发现并穿过 `B2 -> B3` 嵌套内门，B3 早退绝不误跳内门；
  - `env05` 环路拓扑无无限死循环或重访刷分。

### M3：单轨目标假设追踪、沿途视差与外部裁判零修改闭环（累计 ≤ 3,600 LOC）
- **具体工作**：
  1. 实现 `slim/slim_target_tracker.py`（拍摄时刻 TF 射线对齐、`SIGHTED → LOCATED → APPROACH_VERIFY → DONE`、B4 沿途自然平移视差优先 + 按需 $\pm 45^\circ$ 斜向补视差、多视角空检 `FALSE_POSITIVE` 空间拉黑、A6 四类语义事件）；
  2. 实现 `lste_slim_navigator.py` `20 Hz` 完整主循环，接入 `Tier 1` 抢占与 `TERMINAL_ALIGN` 末端视觉微调授权，并输出 4 个轻量裁判兼容话题（`/lste/task_done`、`/lste/final_goal`、`/lste/scores`、`/lste/state`）；
  3. 编写 `test_slim_m3_target.py` 并跑通历史边界帧回放（包括 `20261210_103800` 视差转向冲突回放与 `20261210_071312` 伪完成拦截回放）。
- **准出条件（Exit Gate）**：
  - 单元测试全绿，`slim/` + `lste_slim_*` 总代码量审计 **≤ 3,800 LOC**；
  - `20261210_071312` 故障帧回放严格拒绝误完成；
  - `LSTE_KERNEL=slim` 在 `env04` 单轮冒烟一次跑通 `task_done=true`，`lste_health_audit` 全程 `healthy`，`audit_search_attempt.py` 与 `analyze_navigation_metrics.py` 无需改一行代码即可完整生成评测报告与轨迹图。

### M4：多场景同台擂台赛（Head-to-Head Benchmark）与边缘收敛
- **具体工作**：
  - 在隔离 Docker 容器（`lste/ws:20261130`）内，严格按 §7 协议执行 `env04`（10 轮）、`env06`（10 轮）、`env05`（10 轮）及 `real_lab` 数字孪生（5–10 轮）系统级评测，并与 `LSTE_KERNEL=legacy`（`newgen@280acf3`）逐项出表对比；
  - 若发现边缘几何卡点，仅允许在 `3,800 LOC / 48 参数` 预算红线内修正几何/代价根因，禁止堆叠新特判开关。
- **准出条件（Exit Gate）**：全面满足 §6 四大验收红线。

### M5：新内核转正、8.5 万行旧代码退役与新规范生效（收官阶段）
- **具体工作**（仅在 M4 验收签字通过后执行）：
  1. 将默认内核切为 `slim`，归档删除旧 `global_frontier_*`、`goal_manager_*`、`teb_goal_bridge_*`、`teb_turn_supervisor_*`、旧 `gp_frontier_*`、`rl_navigation/SAPPO`、`GroundingDINO` 旧节点及 14 个 `NEWGEN` 兼容分支（物理净删 **~85,000+ 行**）；
  2. 将 `navigation_metrics` 替换为 `~800` 行极简 JSONL 事件黑匣子与客观快照器；
  3. 更新 `LSTE/AGENTS.md` 与 `docs/introduction.md`，完成 `cut50try` 最终交付。

---

## 6. 严格验收标准（Four-Pillar Acceptance Gates）

`cut50try` 方案 1 必须同时通过以下 **四道一票否决红线**，方可视为挑战成功：

### 6.1 复杂度与规则削减红线（Cut-50%+ Gate）
- [ ] **核心导航代码缩减 ≥ 95%，全仓运行时源码缩减 ≥ 65%**：新导航与安全控制内核（`slim/*` + `lste_slim_*`）非空有效代码 **≤ 3,800 LOC**（对比原 `lste_topo_access/scripts` + `mux` 的 `110,083 LOC` 缩减 **96.5%**；计入保留的感知前端、C++ 插件与精简遥测后，M5 全仓 `src/` 总代码量从 `118,253 LOC` 降至 **≤ 18,000 LOC**，净砍 **~85%**，远超 50% 目标）。
- [ ] **配置参数缩减 ≥ 80%**：导航与流水线生效配置从 `335` 项降至 **≤ 55 项**（设计目标 `48` 项），零双轨特性开关。
- [ ] **状态机、看门狗与进程数砍半以上**：自研业务 ROS 节点从 `10` 个降至 **`4` 个**（`-60%`）；跨层状态机从 `7` 套降至 **`2` 套**；超时看门狗从 `5` 层归一为 **`1` 个**物理进展看门狗。

### 6.2 任务搜索效果与连续运动质量红线（Performance & Motion Quality Gate）
- [ ] **成功率（SR）不退化且消除旧死循环**：
  - `env04`（10 轮）：**SR ≥ 90%**（力争 **10/10 = 100%**，追平 `newgen Stage B` `8/8` 与论文基线 `10/10`）；
  - `env06`（10 轮）：**SR ≥ 90%**，且 **`B2 -> B3` 嵌套内门进入率 = 100%**（彻底根除 `newgen Stage B` Trial 2 暴露的旧 `target_candidate_room_search` 死循环）；
  - `env05`（10 轮）：**SR ≥ 80%**（在相同世界文件下不因早退或评分退化提前误入 `a1` 低矮纸箱死角；若启用统一的激光/地图安全裕度，表现不劣于基线）。
- [ ] **搜索效率与耗时不退化**：
  - `env04` 首次空间匹配时间 **P50 ≤ 150 s**，完成时间 **P50 ≤ 175 s**，**SPL ≥ 0.40**；
- [ ] **运动连续性（Stage B 核心成果 100% 保住）**：
  - `env04` 首次匹配前静止时长 `idle` **P50 ≤ 15.0 s**（对比 Stage A `102.0 s` 保持 >85% 降幅）；
  - 单轮长停顿累计 `Long Stop Sum (>= 5 s)` **P50 = 0.0 s**；
  - 边走边转弧线运动占比 `arc_pct` **P50 ≥ 85%**；
  - 路线热交接延迟 `handoff r2v` **P50 ≤ 0.55 s，P90 ≤ 1.80 s**。

### 6.3 安全性与真值零误报红线（Safety & Fidelity Gate）
- [ ] **零误报完成（False Positive = 0%）**：所有触发 `/lste/task_done = true` 的轮次，经 Gazebo 真值位姿与相机视线旁路审计（`target_geometric_evaluation` / `audit_search_attempt.py`），目标真实处于视野可观测范围内，**误完成数 = 0**；历史伪完成回放 `20261210_071312` 100% 拦截。
- [ ] **物理防撞底线**：正式运行轮次激光最小净空 `scan_min >= 0.22 m`，倒车线速度输出严格为 `0.0 m/s`。
- [ ] **运行健壮性**：全批次 **0 Python 未捕获异常、0 节点崩溃退出、0 跨代次指令死锁**，`lste_health_audit` 全程无 `unhealthy` 告警。

### 6.4 单机计算资源红线（Lightweight Resource Gate）
- [ ] **GPU 显存与视觉帧率不退化**：峰值显存 **≤ 1.95 GiB**（基线 `1.88 GiB`），`WeDetect` 推理频率 **P50 ≥ 9.5 Hz**，Gazebo 仿真 `RTF` 不低于同机 `legacy` 基线（`≥ 0.62`）。
- [ ] **CPU 与 IPC 显著下降**：由于砍掉 5 个高频轮询/序列化的 Python 中间节点，导航决策层 Python 进程总 CPU 核数占用较 `legacy` **下降 ≥ 30%**。

---

## 7. Benchmark 比较协议与基线对照矩阵

### 7.1 公平评测协议（Fairness & Reproducibility Protocol）

1. **硬件与容器环境锁定**：统一在 `kjy-MS-7D90`（RTX 4090 D）的同一隔离 Docker 镜像 `lste/ws:20261130` 中单容器串行执行，禁止多容器并发抢占 CPU/GPU 造成 RTF 漂移。
2. **输入、起点与外部看门狗锁定**：
   - 相同的 `WORLD`、`TASK_JSON`、`PRO3_SPAWN_X/Y/YAW`、相同的 `MiniCPM` 缓存提示词与 `WeDetect-base` 权重；
   - 相同的外部批次看门狗（`300 s` 原地半径 `0.35 m` 静止看门狗 / `600 s` 单轮总时限）；
   - 相同的离线审计流水线（`audit_search_attempt.py` + `analyze_navigation_metrics.py` + `plot_world_run.py`）。
3. **配对对照执行**：在冻结 `cut50try` M3 代码后，用同一批次脚本交替或连续运行 `LSTE_KERNEL=legacy`（即 `newgen@280acf3`）与 `LSTE_KERNEL=slim`，全量保留所有成功与失败轮次的原始日志、快照与 `snapshot.sha256`，不剔除异常轮、不做人工重分类。

### 7.2 场景与性能指标对照矩阵（填写模板与真实历史锚点）

#### 表 A：核心场景 `env04`（`yellow_cup`，多房间语义引导）同台对比

| 指标 | 论文 `LSTE` 基线 (10 轮) | `newgen` Stage A (10 轮) | `newgen` Stage B (`280acf3`, 8 轮) | **`cut50try` (`slim`, 10 轮目标)** | 实测结果（待填） |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **成功率 SR** | 100% (10/10) | 70.0% (7/10) | **100% (8/8)** | **≥ 90% (目标 10/10)** | — |
| **误报完成数 (False Positive)** | 0 | 0 | **0** | **0 (硬红线)** | — |
| **首次空间匹配 P50 (s)** | — | 286.8 | **140.55** | **≤ 145.0** | — |
| **任务完成耗时 P50 / Mean (s)** | 190.0 (Mean) | 293.4 (P50) | **173.70 (P50)** | **≤ 175.0 (P50)** | — |
| **路径长度 (m) / SPL** | 70.7 m / 0.419 | — | 59.3–84.0 m | **SPL ≥ 0.41** | — |
| **匹配前静止 `idle` P50 / Max (s)** | — | 102.0 / — | **13.0 / 14.5** | **≤ 14.0 / ≤ 18.0** | — |
| **`stop2` (>= 2 s 停顿次数) P50** | — | — | **1.0** (0–2) | **≤ 1.5** | — |
| **长停顿累计 `LongStop (>= 5 s)` (s)** | — | — | **0.0** | **0.0** | — |
| **边走边转占比 `arc_pct` P50** | — | — | **88.6%** | **≥ 85.0%** | — |
| **热交接延迟 `r2v` P50 / P90 (s)** | — | — | **0.485 / 1.719** | **≤ 0.50 / ≤ 1.75** | — |
| **Detector 帧率 (Hz) / 仿真 RTF** | — | — | **9.61 Hz / 0.632** | **≥ 9.5 Hz / ≥ 0.63** | — |

#### 表 B：跨场景泛化回归矩阵（`env06`、`env05`、`real_lab`）

| 场景与核心考验点 | 论文基线参考 (10 轮 / 26 轮) | `newgen@280acf3` 现状与已知痛点 | **`cut50try` (`slim`) 验收目标** | 实测结果（待填） |
| :--- | :---: | :--- | :--- | :---: |
| **`env06` (`plant`)**<br>走廊多门 + `B2 -> B3` 嵌套内门 | SR `100%` (10/10)<br>`205.5 ± 92.2 s`<br>`76.7 m`, SPL `0.436` | `2/3` 成功；`3/3` 均穿过 `B2->B3`，但 Trial 2 陷入旧代码 `target_candidate_room_search` 循环 | **10 轮 SR ≥ 90%**；`B2->B3` 穿越率 **100%**；通过单轨 `FALSE_POSITIVE` 拉黑机制 **0 死循环** | — |
| **`env05` (`ladder`)**<br>环形走廊 + 干扰房 `a1` 低矮纸箱 | SR `100%` (10/10)<br>`253.8 ± 91.5 s`<br>`95.3 m`, SPL `0.405` | `B*=0` 走西/南走廊成功（`275.4 s`, `idle 83 s`）；`B*=1` 早退修复后因过早进北侧干扰房 `a1` 卡在低于 2D 激光平面的 `0.40 m` 纸箱 | **10 轮 SR ≥ 80%**；环形图去重正常，负向/无线索侧门延迟进入机制抑制过早钻入 `a1`，同时保持 `idle ≤ 20 s` | — |
| **`real_lab` (数字孪生)**<br>真实实验室大尺度楼宇泛化 | 26 轮 SR `88.5%` (23/26) | 未在 `newgen` B 阶段单独复跑 | **5–10 轮零调参直接迁移 SR ≥ 85%**，验证 48 项物理参数无场景过拟合 | — |

#### 表 C：架构、规则与资源瘦身终审记分牌（`audit_code_complexity.py` 自动采集）

| 审计维度 | `legacy` (`newgen@280acf3`) | `cut50try` (`slim` 擂台期 M4) | `cut50try` (M5 清理收官后) | 削减比例 (M5 vs Legacy) |
| :--- | :---: | :---: | :---: | :---: |
| **导航与速度控制层 Python LOC** | `110,083` (298 文件) | **`≤ 3,800` (9 文件)** | **`≤ 3,800` (9 文件)** | **-96.5%** |
| **全仓 `src/` 运行时总 LOC** | `118,253` (328 文件) | 并存期双内核隔离 | **`≤ 18,000` (~25 文件)** | **-84.8%** |
| **生效 YAML 参数项数** | `335` 项 + 14 个 `NEWGEN` 开关 | **`48` 项 (`slim_defaults.yaml`)** | **`48` 项 (0 历史兼容开关)** | **-85.7%** |
| **自研业务 ROS 节点数** | `10` 个 | **`4` 个** | **`4` 个** | **-60.0%** |
| **状态机 / 账本 / 看门狗套数** | `7` 状态机 / `4` 账本 / `5` 看门狗 | **`2` 状态机 / `1` 拓扑图 / `1` 看门狗** | **`2` 状态机 / `1` 拓扑图 / `1` 看门狗** | **-73.3%** |
| **单机 GPU VRAM / 导航 CPU 核数** | `1.88 GiB` / `~2.80 Cores` (全栈) | 实测填表 | **VRAM `≤ 1.90 GiB` / Nav CPU `-30%+`** | **更轻量** |

---

## 8. 风险预案与回退保障

1. **零沉没成本护栏**：在 M4 擂台赛完全胜出之前，旧内核无任何文件被删改，`LSTE_KERNEL=legacy` 随时可一键跑出 `newgen@280acf3` 100% 一致的基线结果。
2. **门内语义串味防护**：`slim_topo_graph.py` 必须把“门内有向深度 $\ge -0.25\text{ m}$ + 相机光轴夹角 $\le 45^\circ$ + 背门回程禁采”写成单元测试硬断言（复刻历史东西房串味回归测试），通过后才允许进入 M2 闭环。
3. **C++ 插件边界解耦**：`StreamingNavfnPlanner` 与 `PersistentTebLocalPlanner` 在 `slim` 模式下仅使用单调递增 `transaction_id = route_id = seq_id`（`graph_transaction_id = seq_id`），无需修改任何一行 C++ 代码即可天然满足原有插件内部的新鲜度检查，同时把 `mux` 侧的 10 字段跨节点合同彻底卸载。
