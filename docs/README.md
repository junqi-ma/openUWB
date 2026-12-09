# OpenUWB 文档索引

更新：2026-12-09。`docs/` 按**面向读者/使用者**与**面向开发者/工程历史**分门别类组织，根目录仅保留核心入口与状态说明。

## 目录结构

| 目录 / 文件 | 用途 |
| :--- | :--- |
| [README.zh-CN.md](README.zh-CN.md) / [ARCHITECTURE.md](ARCHITECTURE.md) / [开发状态.md](开发状态.md) / [CHANGELOG.md](CHANGELOG.md) | 项目总览、架构边界、当前开发状态与变更日志 |
| `guides/` | **使用与环境指南（面向用户与新读者）**：构建预设、运行参数、DPDK / UHD 环境配置 |
| `design/` | **架构原理与技术设计（面向开发者）**：Runtime 规范、Baseband/Radio/SIC/Sensing 设计蓝图、物理层算法方案 |
| `dev-plans/` | **开发执行方案与任务书**：OpenCode 分阶段执行方案与重构提示词（含 `openuwb_refactor/`） |
| `performance/` | **性能分析与验收报告**：各阶段重构验收报告、ABBA 实测记录与基准数据 |
| `sic/` | **SIC 专题文档**：前导码/离散 CIR 自干扰消除设计与阶段报告 |
| `twr/` | **TWR 模块状态说明（占位）**：原型已归档至 `archive/twr-prototype` 分支 |
| `archive/` | **历史归档**：2026-10-06 及更早 GNU Radio / X410 阶段开发记录 |

---

## 1. 快速阅读与使用指南（面向用户与新读者）

- **项目介绍与主线能力**
  - [简体中文 README](README.zh-CN.md) · [英文 README](../README.md)
  - [系统架构与分层依赖（ARCHITECTURE.md）](ARCHITECTURE.md)
  - [当前开发状态（2026-12-08）](开发状态.md) · [变更日志（CHANGELOG.md）](CHANGELOG.md)
- **构建、运行与硬件环境（`guides/`）**
  - [原生 UHD 与 C++ 构建使用说明](guides/原生UHD与C++构建使用说明.md)（CMake 预设、安装导出与 CLI 参数）
  - [DPDK + USRP X410 + Mellanox CG600 启用指南](guides/DPDK_X410_CG600启用.md)
  - [本机 UHD / DPDK / AVX-512 问题与绕过](guides/本机UHD_DPDK_AVX512问题与绕过.md)
  - [接收工具与 Python/C++ 入口区别](../tools/rx/README.md)

---

## 2. 架构原理与技术设计（面向开发者）

- **核心规范与代码边界**
  - [Runtime 架构设计原理与开发规范](design/Runtime架构设计原理与开发规范.md)
  - [解调与窗口执行代码边界](design/架构_解调与窗口执行.md)
  - [统一日志与调试接口开发建议](design/开发建议_统一日志与调试接口_2026-11-20.md)
  - [开源 SDR 架构深度评审与重构建议（2026-12-09）](design/开源SDR架构深度评审与重构建议_2026-12-09.md)
  - [开源工程化审视与后续重构路线图（2026-12-09）](design/开源工程化审视与后续重构路线图_2026-12-09.md)
- **近期架构重构设计方案（2026-12）**
  - [TX/RX Baseband 与 Runtime 统一重构方案（2026-12-07）](design/TX_RX_Baseband与Runtime统一重构方案_2026-12-07.md)
  - [Radio 层架构设计与多 USRP 重构方案（2026-12-07）](design/Radio层架构设计与多USRP重构方案_2026-12-07.md)
  - [SIC 与 Sensing 架构重构设计方案（2026-12-08）](design/SIC与Sensing架构重构设计方案_2026-12-08.md)
  - [TX 与 Radar 原生 UHD 流水线及统一复数 CIR 架构设计方案（2026-12-05）](design/TX与Radar原生UHD流水线及统一复数CIR架构设计方案_2026-12-05.md)
  - [独立发射机每帧实时生成与稀疏多相合成架构方案（2026-12-05）](design/独立发射机每帧实时生成与稀疏多相合成架构方案_2026-12-05.md)
  - [统一稀疏波形合成框架与 TX_SIC 性能优化开发方案（2026-12-06）](design/统一稀疏波形合成框架与TX_SIC性能优化开发方案_2026-12-06.md)
- **物理层与波形设计**
  - [decoder CFO / SFD 码栅格与成形群时延](design/decoder_CFO_SFD码栅格与成形群时延.md)
  - [固定 491.52 MS/s 采样率发射脉冲低拖尾方案](design/固定491p52采样率_发射脉冲低拖尾方案.md)
  - [真实 UWB 包随机 PreambleOverlap 实现方案](design/实现方案_真实UWB包随机PreambleOverlap.md)

---

## 3. 开发执行方案与任务书（`dev-plans/`）

- **2026-12 原生架构统一重构执行方案**
  - [PHY HRP TX 重构执行方案（2026-12-07）](dev-plans/OpenCode执行方案_PHY_HRP_TX重构_2026-12-07.md)
  - [PHY HRP RX 重构执行方案（2026-12-07）](dev-plans/OpenCode执行方案_PHY_HRP_RX重构_2026-12-07.md)
  - [Runtime RX 重构执行方案（2026-12-07）](dev-plans/OpenCode执行方案_Runtime_RX重构_2026-12-07.md)
  - [Runtime Sensing 与 TX 重构执行方案（2026-12-07）](dev-plans/OpenCode执行方案_Runtime_Sensing与TX重构_2026-12-07.md)
  - [Radio 层重构执行方案（2026-12-08）](dev-plans/OpenCode执行方案_Radio层重构_2026-12-08.md)
  - [SIC 与 Sensing 重构执行方案（2026-12-08）](dev-plans/OpenCode执行方案_SIC与Sensing重构_2026-12-08.md)
  - [Support 整理与上层工具下沉执行方案（2026-12-08）](dev-plans/OpenCode执行方案_Support整理与上层工具下沉_2026-12-08.md)
  - [Runtime 调用契约统一与 APP 层重构执行方案（2026-12-08）](dev-plans/OpenCode执行方案_Runtime调用契约统一与APP层重构_2026-12-08.md)
  - [SIMD 门禁统一与 APP 工具及日志收敛执行方案（2026-12-09）](dev-plans/OpenCode执行方案_SIMD门禁统一与APP工具及日志收敛_2026-12-09.md)
  - [TWR 归档至独立分支与 Main 轻占位清理执行方案（2026-12-09）](dev-plans/OpenCode执行方案_TWR归档至独立分支与Main轻占位清理_2026-12-09.md)
  - [Stage A：构建规范化与 CI 门禁及开源门面治理执行方案（2026-12-09）](dev-plans/OpenCode执行方案_StageA_构建规范化与CI门禁及开源门面治理_2026-12-09.md)
- **2026-11 全仓库迁移与解调链路重构方案**
  - [openUWB 全仓库架构重构执行方案（2026-11-20）](dev-plans/OpenCode执行方案_openUWB全仓库架构重构_2026-11-20.md) · [Phase 2/3/4 Prompt](dev-plans/openuwb_refactor/phase2_prompt.md)
  - [原生接收与解调重构执行方案](dev-plans/原生接收与解调重构执行方案.md)
  - [65/48 重采样 250 MHz 信道滤波器设计与验收（2026-11-24）](dev-plans/OpenCode执行方案_65_48重采样250MHz信道滤波器设计与验收_2026-11-24.md)
  - [Acquire 前端折叠前导码互相关设计与验收（2026-11-24）](dev-plans/OpenCode执行方案_Acquire前端折叠前导码互相关设计与验收_2026-11-24.md)
  - [Timing 架构重构与加速（2026-11-24）](dev-plans/OpenCode执行方案_Timing架构重构与加速_2026-11-24.md) · [Stage-1 Timing 统一 CIR 累加（2026-11-25）](dev-plans/OpenCode执行方案_Stage1_Timing统一CIR累加架构重构_2026-11-25.md)
  - [CFO 估计架构重构（2026-11-24）](dev-plans/OpenCode执行方案_CFO估计架构重构_2026-11-24.md)
  - [SFD 全链路架构重构与优化（2026-11-24）](dev-plans/OpenCode执行方案_SFD全链路架构重构与优化_2026-11-24.md)
  - [解调链路无用回退分支清理与重构（2026-11-25）](dev-plans/OpenCode执行方案_解调链路无用回退分支清理与重构_2026-11-25.md)
  - [解调主线全场景回归测试方案（2026-11-25）](dev-plans/OpenCode执行方案_解调主线全场景回归测试方案_2026-11-25.md)

---

## 4. 专题验收报告与历史归档

- **里程碑验收（`performance/`）**
  - [openUWB 全仓库架构重构验收报告（2026-11-20）](performance/openUWB架构重构验收报告_2026-11-20.md)
  - [Ninja 与头文件解耦重构验收报告（2026-11-21）](performance/Ninja与头文件解耦重构验收报告_2026-11-21.md)
  - [SIC 接入 openuwb_rx 开发与回放验证（2026-11-21）](performance/SIC接入openuwb_rx开发与回放验证_2026-11-21.md)
  - [独立发射机每帧实时生成与稀疏多相合成验收报告（2026-12-06）](performance/独立发射机每帧实时生成与稀疏多相合成验收报告_2026-12-06.md)
  - [Stage A 构建规范化与 CI 门禁验收报告（2026-12-09）](performance/StageA构建规范化与CI门禁验收报告_2026-12-09.md)
  - [低 SNR 复现工具与统计口径](../tools/rx/low_snr_eval/README.md)
- **TWR 专题（`twr/`）**
  - [TWR 模块状态说明（占位）](twr/README.md)（原型与阶段文档已归档至分支 `archive/twr-prototype`，标签 `archive/twr-prototype-2026-12`）
- **历史归档（`archive/`）**
  - [2026-10-06 及更早阶段开发状态历史记录](archive/开发状态_历史记录_截至2026-10-06.md)
