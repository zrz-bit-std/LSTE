# LSTE newgen｜A6 语义目标事件旁路实现与验证

2026-12-20 · 开发分支 `newgen` · 基线 `78437fc` · [ABC 方案](20261220_newgen_abc_plan.md)

## 1. 实现范围与开关

按方案 §2 A6 与 §6.1 实现独立旁路语义目标事件，保留原有 `PASS / SUSPICIOUS / LOCKED` 感知状态机与 `task_done` 判据，默认不改变运动控制或停车逻辑：

- 新增 `src/lste_topo_access/scripts/newgen_a6_events.py`（已注册至 `src/lste_topo_access/CMakeLists.txt`），提供 `TargetSemanticEventTracker` 与 `validate_depth_support`。
- 开关配置（`scripts/config/pipeline_defaults.yaml`、`scripts/lifecycle/nodes/session.sh`、`run_start.experiment.newgen`）：
  - `LSTE_NEWGEN_A6=1`：默认启用旁路事件记录；置 `0` 时完全静默恢复 A1–A5 原行为。
  - `LSTE_NEWGEN_A6_FIND_ONLY=0`：默认关闭；仅当显式另建“仅寻找模式”实验组置 `1` 时，才允许在 `VERIFIED` 成立后触发 `found_verified_find_only` 完成。
- 四类语义事件（经 `/lste/goal_arbitration` 上报并由 `lste_navigation_metrics` 纳入 `target_lifecycle` 与 `a6_target_events` 快照）：
  - `DETECTED`（`target_semantic_detected`）：候选框、分数、图像时间戳、位姿、轨迹 ID 与重检标记 `recheck`。
  - `LOCKED`（`target_semantic_locked`）：达到现有 `STATE_LOCKED` 或 `target_follow_confirmed` 条件时记录。
  - `VERIFIED`（`found_verified`）：要求同任务、同轨迹、标签兼容、新鲜图像时间戳、`>=2` 独立帧（同帧重读不累计，切换轨迹清零历史不跨轨迹合并），且满足多视角 TF 射线几何（`>=3` 不同相机原点、横向基线 `>=0.20 m`、交角 `2°–90°`、残差 `<=0.10 m`、漂移 `<=0.25 m`）**或**经过校验的对齐深度支持（`16UC1`/`32FC1`、时间戳差 `<=0.25 s`、框内有效样本与跨帧世界坐标一致）。
  - `REACHED`（`target_semantic_reached`）：仅在同轨迹已 `VERIFIED` 后到达安全观察位置时触发；未验证即触发 `task_done` 时绝不补发 `REACHED`，并标记 `task_done_without_verified=true`。

## 2. 深度话题核对与评估端口径

- 已核对 `src/lste_core/urdf/pro3_semantic_camera.xacro`：当前仿真 Pro3 仅实例化 RGB 相机（`libgazebo_ros_camera.so`，发布 `/kinect/hd/image_color_rect` 与 `/kinect/hd/camera_info`），未实例化深度传感器，因此配置中的 `/kinect/hd/image_color_rect/compressedDepth` 无深度消息。
- 评估端在 `target_geometric_evaluation.depth_contract_status` 与 `found_verified.sidecar_audit.depth_status` 中显式报告 `no_depth_frames_received`，不再将缺失深度话题混淆为检测失败；`validate_depth_support` 同时支持 `16UC1`/`32FC1` 深度校验以适配具备深度的平台。

## 3. 验证结果

- **单元测试（444 项全通过，2.6 s）**：新增 `src/lste_topo_access/test/test_newgen_a6.py` 覆盖真实目标多视角验证、`16UC1`/`32FC1` 深度验证及时间戳/编码/遮挡离散拒绝、相似干扰物标签不匹配、目标缺席、短时遮挡、轨迹切换隔离、纯原地旋转/重复帧/过期帧拒绝、未验证 `task_done` 不发 `REACHED`、`LSTE_NEWGEN_A6=0` 静默、`LSTE_NEWGEN_A6_FIND_ONLY` 隔离与 `navigation_metrics` 旁路交叉审计。
- **历史回放（`replay_newgen.py /replay` 全通过）**：新增 `20261210_071312` 回放验证——历史日志完成前 2 秒内 13 个候选框评估帧空间匹配为 0，A6 正确记录 `DETECTED` 与 `LOCKED`，拒绝触发 `found_verified` 与 `REACHED`。
- **闭环冒烟（`runtime/newgen_b_20261220/a6_smoke1`，env04 1 轮，`20261220_171234`）**：`status=success`，`run_start.experiment.newgen` 完整记录 `A6=true, A6_FIND_ONLY=false`，实时记录 `DETECTED`（2337.74 s）与 `LOCKED`（2337.94 s），`depth_contract_status=no_depth_frames_received`。该轮沿视线近似直行（横向基线约 0.18 m < 0.20 m）且无深度传感器，A6 如实保持 `verified=false`、`reached=false` 且不改变原始 `task_done`（247.77 s）。
