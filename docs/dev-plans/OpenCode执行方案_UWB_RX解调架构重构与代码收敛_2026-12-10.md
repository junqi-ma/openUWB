# OpenCode 执行方案：UWB RX 解调架构重构与代码收敛（2026-12-10）

> 本执行方案对应设计文档 [UWB_RX解调架构重构详细设计_2026-12-10.md](file:///home/junqima/workspace/openUWB/.worktrees/rx-prune-2026-12-10/docs/design/UWB_RX解调架构重构详细设计_2026-12-10.md)，用于在 worktree `/home/junqima/workspace/openUWB/.worktrees/rx-prune-2026-12-10`（分支 `refactor/rx-prune-2026-12-10`）上分阶段完成 `phy/hrp/rx` 的架构收敛、冗余清理与目录重整。

---

## 1. 执行总览与红线约束

### 1.1 基线与目标
- **起始基线**：`refactor/rx-prune-2026-12-10`（`453fee1`，加上工作树中已通过 `dev` 与 `debug-scalar` 验证的 3 项正确性修复）。
- **量化目标**：
  - `phy/hrp/rx` 总代码量从 **~17,836 行** 收敛至 **~8,500–10,000 行**；
  - PHR 与 Payload BPM 相关内核 **2 合 1**（均具备原始 `rx` 直读 + 融合 CFO + `frac_mf_bank` SFO 补偿）；
  - SECDED 实现 **2 合 1**；
  - 彻底清除仅服务于旧单测的僵尸内核（4 候选盲跳频、旧 soft-chip 路径、旧 LLR Viterbi、假 fallback 控制流）；
  - 全量单元与集成测试零回归，解调吞吐保持或优于 Phase 0 基线。

### 1.2 工程红线（`AGENTS.md`）
1. **单向层边界**：严格保持 `support → dsp → phy_hrp → {sic, sensing}`、`runtime → phy_hrp + sic + sensing + radio`，禁止反向依赖。
2. **禁止放宽 QA 容差**：迁移旧单测到新统一 API 时，必须保留原有输入夹具与 `BOOST_CHECK_CLOSE` 等数值断言容差。
3. **Test Architecture v2**：所有测试统一在 `tests/CMakeLists.txt` 注册，使用 `tier:unit|integration|mc|device` × `domain:*` 标签；`tier:unit` 单 suite Release `<1s`（Debug `-Og` `<3s`）。
4. **构建与 SIMD 规范**：所有 `cmake` / `ctest` 命令统一前缀 `env -u LD_LIBRARY_PATH`；禁止 `-march=native`；保持 `UwbSimd.cmake` 编译期 ISA 一致性。
5. **证据口径**：仅报告软件/回放验证结果，不宣称硬件/上板结果。

---

## 2. 分阶段执行计划（Phase 0 – Phase 4）

> 每个 Phase 必须独立完成编译与测试验证并单独提交（未获用户明确指令前不自动 merge/push）。

### Phase 0：锁定正确性修复基线
- **目标**：将工作树中已通过 `dev`（71/71）和 `debug-scalar`（65/65）的 3 项正确性修复固化为一个干净 commit：
  1. `lib/phy/hrp/rx/periodic_lock_tracker.cc` + `tests/unit/runtime/qa_uwb_target_lock_core.cc`（Locked/Holdover 离群值直接 `return false`）；
  2. `lib/phy/hrp/rx/stage_fec_secded.cc` + `lib/phy/hrp/rx/stage_phr_payload_decode.cc` + `tests/unit/phy/qa_uwb_rx_fused_phr.cc` + `tests/unit/phy/qa_uwb_demod_core_fec_joint_ml.cc`（SECDED DED 不翻比特）；
  3. `include/openuwb/runtime/rx/continuous_rx_engine.h` + `lib/runtime/rx/continuous_rx_engine.cc` + `include/openuwb/phy/hrp/rx/demod_result.h` + `tests/unit/runtime/qa_uwb_runtime_contract.cc`（几何校验参数化与 `cir_values` 注释明确）。
- **验证**：`git diff --cached` 核对后提交，作为后续重构对比基准。

---

### Phase 1：统一 PHR & Payload BPM 相关内核（核心算法收益）
- **目标**：消除 PHR 无 SFO 补偿、读 `derotated` 缓冲的缺陷，实现 PHR 与 Payload 共享一套已知跳频双正交相关内核。
- **具体修改**：
  1. 在 `internal/stage_cir_cmf.h` 与 `stage_cmf_softchips.cc` 中抽取 `BpmFieldSpec`、`BpmFieldMetrics` 与统一入口 `correlate_bpm_known_hop_fused_cfo()`（支持 `mf_taps.size() == 1` Bypass 特化及多抽头 AVX2/NEON/Scalar `dot2` 特化，内置 `frac_mf_bank` SFO 分数延迟插值）。
  2. 将 `stage_phr_fused_cmf()` 与 `stage_payload_fused_cmf()` 同时切换到该统一内核，均直读原始 `rx` 与 `cfo_w_rad`。
  3. 收缩 `demodulator_plan.cc` 中 `derotated` 覆盖范围（不再为 PHR 旋转整段缓冲）。
  4. 新增定向单测：验证在 `qa_uwb_demod_core_fec_joint_ml.cc` `reps=256, hz=-25000, reuse=0` 场景下，**独立 PHR 译码**即可正确恢复 `rate=6.81, len=127`（不再出现 4-bit SECDED 静默碰撞），并补充 PHR SFO 漂移专项测试。
- **验证门禁**：
  - `env -u LD_LIBRARY_PATH cmake --build --preset dev -j`
  - `env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "domain:phy|domain:sic" --output-on-failure -j`
  - `env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar -j && env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "domain:phy" --output-on-failure -j`

---

### Phase 2：统一 FEC、单测迁移与僵尸内核清理
- **目标**：合并重复 SECDED，迁移历史单测到统一 API，彻底删除不再使用的僵尸路径与假控制流。
- **具体修改**：
  1. **合并 SECDED**：保留单一 `parse_phr_secded()`（在 `stage_fec_secded.cc`），删除 `stage_phr_payload_decode.cc` 中重复的 `phr_secded_parse()`。
  2. **迁移 7 个 `tests/unit/phy/` 单测文件**（保持输入夹具与断言容差不变，仅替换调用入口为统一 `correlate_bpm_known_hop_fused_cfo` / `decode_phr_biorth_soft` / `decode_payload_biorth_soft` / `demodulate_burst`）：
     - `tests/unit/phy/qa_uwb_rx_fused_cmf.cc`
     - `tests/unit/phy/qa_uwb_rx_fused_phr.cc`
     - `tests/unit/phy/qa_uwb_demod_core_fec_joint_ml.cc`
     - `tests/unit/phy/qa_uwb_demod_core_timing_cfo_sfd.cc`
     - `tests/unit/phy/qa_uwb_demod_core_cir_pipeline.cc`
     - `tests/unit/phy/qa_uwb_demod_core_kernel_grid.cc`
     - `tests/unit/phy/test_demod_contracts.cc`
  3. **删除僵尸代码**：
     - 相关器：`correlate_field`、`correlate_payload`、`correlate_phr`、`correlate_payload_fused_cfo`；
     - 解码与 soft-chip 旧路径：`stage_phr`、`stage_payload_fcs`、`bprf_demod*`、`vitdec_cl3_soft*`；
     - 编排假抽象：`plan_packet_execution`、`integer_grid_ok` 透传、`run_on_demand_with_full_stream_fallback`、`compute_ondemand_extension_rotation_range`、`demodulator.cc` 中 `phr_fusion_requested` 死分支；
     - 未用去旋变体：`stage_cfo.h` / `stage_cfo_sfd.cc` 中无调用方的 `derotate_range_recurrence` / `derotate_range_scalar` / `derotate_range_reference`（若仅测试对比需要则移入对应 test TU）。
- **验证门禁**：
  - `python3 tools/check_layer_boundaries.py`
  - `env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit|tier:integration" -LE "tier:device" --output-on-failure -j`

---

### Phase 3：数据契约与 Workspace 瘦身
- **目标**：清理 `DemodScratch` 膨胀缓冲与 `DemodResult` 内部计数器，理顺外部模块契约。
- **具体修改**：
  1. **清理 `DemodScratch`（`include/openuwb/phy/hrp/rx/demod_scratch.h`）**：
     - 删除僵尸容器：`work`、`energy`、`metric`、`corr`、`softchip_corr`、`Metrics`、`fused.soft_g0/g1`、`fused.llr0/llr1`、`DdPllConfig`；
     - 将 `fused` 与 `fused_phr` 收敛为共享 `BpmWorkspace` + 两份 `BpmFieldMetrics`；
     - 按 `sync` / `channel` / `bpm` / `fec` 分组整理成员（可提供 `using DemodScratch = DemodWorkspace;` 兼容别名或直接平滑切换）。
  2. **拆分 `DemodResult` 诊断计数器**：
     - 保留 `stage_timing_us`、`stage_cfo_us`、`stage_sfd_us`、`stage_cir_us`、`stage_phr_us`、`stage_payload_us`、`stage_total_us`，确保 `lib/sic/unified/pipeline.cc` 与 `lib/runtime/rx/scheduled_rx_dsp_worker.cc` 零修改或最小修改；
     - 将 `stage_phr_fused_*`、`stage_fused_*`、`stage_grid_rejects`、`stage_fused_fallbacks` 移入 `DemodTelemetry`（可选输出指针）；
     - 移除 `DemodConfig::RealtimeFastDefault()`（统一使用 `DemodConfig::Default()`），并评估清理 `cir_values` 兼容字段（同步适配测试）。
- **验证门禁**：
  - 全量编译 `dev` 与 `debug-scalar`，运行 `tier:unit|tier:integration`（排除 `tier:device`）；
  - 核验 `lib/sic/`、`lib/runtime/`、`lib/sensing/`、`apps/` 全通过。

---

### Phase 4：目录重组、命名归一与最终交付门禁
- **目标**：按正交子域整理源码与内部头文件结构，完成全预设交付级验收。
- **具体修改**：
  1. 将 `lib/phy/hrp/rx/` 内部文件按以下子目录重组（公开头文件保持 `<openuwb/phy/hrp/rx/*.h>` 路径稳定）：
     - `lib/phy/hrp/rx/burst_demodulator.cc`（原 `demodulator.cc` + 精简后的 `demodulator_plan.cc`）
     - `lib/phy/hrp/rx/sync/`（`timing_sync.cc`、`fold_acquire.cc`、`cfo_estimator.cc`、`sfd_locator.cc`）
     - `lib/phy/hrp/rx/channel/`（`cir_estimator.cc`）
     - `lib/phy/hrp/rx/bpm/`（`bpm_correlator.cc`、`bpm_simd_kernels.h`）
     - `lib/phy/hrp/rx/fec/`（`secded.cc`、`viterbi_biorth.cc`、`rs63_55.cc`、`frame_decoder.cc`）
     - `lib/phy/hrp/rx/simd/`（`rx_simd_ops.cc`）
     - `lib/phy/hrp/rx/acq/` 与 `lib/phy/hrp/rx/tracking/`（流式前端独立归位）
  2. 同步更新 `lib/phy/hrp/CMakeLists.txt` 与 `tools/check_layer_boundaries.py`。
  3. **完整交付验收门禁**：
     - `python3 tools/check_layer_boundaries.py`
     - `dev` / `debug-scalar` / `release-full` / `ci-no-uhd` 全量构建与全量 `ctest`（排除无硬件的 `radio.uhd_backend_device`）
     - `release-avx512` 全量编译（核验 AVX-512 强符号）
     - `tests/integration/install_consumer/run_native_install_consumer.sh`
     - 一次串行 ABBA 解调吞吐回归（对比 Phase 0 基线，确认无性能回退）。

---

## 3. 风险清单与缓解策略

| 风险项 | 触发点 | 缓解与兜底措施 |
|---|---|---|
| PHR 起始样点浮点对齐偏差 | Phase 1 切换 `correlate_bpm_known_hop_fused_cfo` 后，PHR 首芯片位置与旧 `llround` 存在半样点差异 | 核对 `sfd_locator` 输出的精确 SFD 结束样点与 `decompose_sfo_position()` 偏移基准，以已知零 SFO / 负 SFO 夹具双端交叉验证 |
| 1-tap Bypass 与多抽头 SIMD 边界对齐 | `mf_taps.size() == 1` 读边界越界或模板长度对齐差异 | 复用现有 `dot_topk_x4` / `dot2` 尾部安全边界检查，并在 `debug-scalar` + `asan` 下跑全量 `domain:phy` |
| 单测迁移时隐性放宽容差 | Phase 2 改写 7 个 `tests/unit/phy/*.cc` | 禁止修改任何 `BOOST_CHECK_CLOSE` 百分比与 BER/SNR 门限，仅替换被测函数签名 |
| 公共头/目录调整破坏下游安装消费 | Phase 3–4 修改 `include/openuwb/phy/hrp/rx/*.h` | 强制运行 `run_native_install_consumer.sh` 与 `ci-no-uhd` 门禁 |
| 阶段回滚需求 | 任一 Phase 出现不可预期回归 | 每个 Phase 独立 commit，支持单步 `git revert` 且不波及前序 Phase |

---

## 4. 检查清单（Checklist）

每阶段完成时，依次核对以下命令均以 **退出码 0** 通过（统一使用 `env -u LD_LIBRARY_PATH`）：

- [ ] **层边界检查**：`python3 tools/check_layer_boundaries.py`
- [ ] **日常快闭环（Phase 1–3）**：
  - `env -u LD_LIBRARY_PATH cmake --preset dev`
  - `env -u LD_LIBRARY_PATH cmake --build --preset dev -j`
  - `env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit|tier:integration" -LE "tier:device" --output-on-failure -j`
- [ ] **标量 Debug 检查（Phase 1–4）**：
  - `env -u LD_LIBRARY_PATH cmake --preset debug-scalar`
  - `env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar -j`
  - `env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "tier:unit" --output-on-failure -j`
- [ ] **交付门禁（仅 Phase 4 最终验收）**：
  - `release-full` 全量构建 + `ctest`（`-LE "tier:device"`）
  - `ci-no-uhd` 全量构建 + `ctest`
  - `release-avx512` 全量编译
  - `env -u LD_LIBRARY_PATH bash tests/integration/install_consumer/run_native_install_consumer.sh`
  - 串行 ABBA 吞吐对比记录（含提交号、CPU、ISA、构建预设与均值/P95）
