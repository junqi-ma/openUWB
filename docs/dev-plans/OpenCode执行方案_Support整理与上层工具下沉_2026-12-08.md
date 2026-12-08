# OpenCode 多 Subagent 执行方案：Support 整理与上层工具下沉（2026-12-08）

## 1. 文档信息与重构目标

- **目标域**：Layer 0 `openuwb::support`（`include/openuwb/support/`、`lib/support/`），以及散落在 `phy/hrp`、`sensing`、`sic`、`radio`、`runtime/rx`、`apps/`、`tests/` 中的纯工具下沉与去重；同步更新 `tests/integration/install_consumer/run_native_install_consumer.sh`、`tests/CMakeLists.txt` 与 `tools/check_layer_boundaries.py`。
- **前置基线**：`main`（`b5e8b5e`），建议独立分支 `refactor/support-cleanup`。
- **架构原则**：`openuwb_support` 是整个单向依赖 DAG 的根节点（零上层域依赖），保持“纯、小、基线 ISA”定位。

### 1.1 已拍板核心约束

1. **硬性边界（不可突破）**：
   - `openuwb_support` 严禁依赖任何上层域，严禁引入文件/环境变量/线程/锁（`log.h` 仅允许 `apps`/`runtime` 使用的约定保持不变，纯工具头文件 `hash.h`、`checked_math.h`、`parse.h` 必须保持无 I/O、无状态、无异常或显式 bool 返回）。
   - `lib/support/CMakeLists.txt` 严禁启用 `uwb_simd_apply()`，确保能力探测与基线库在无 AVX2 机器上可安全加载。
   - **不移动 `runtime/core/`**（`bounded_slot_pool.h`、`worker_affinity.h`、`resource_locator.h`、`scheduled_dump_io.h` 涉及线程/互斥锁/文件系统，继续留在 `runtime/core/` 以保持 Layer 1A 纯净性）。
   - **保留 `include/openuwb/support/domain_config.h`** 不做破坏性删除（当前由 `tx_engine.h` 及 `tests/integration/install_consumer/run_native_install_consumer.sh` 实测覆盖）。
   - **暂不修改 `include/openuwb/twr/twr_config_fields.h:360`**（其 `config_hash` 使用历史常量 `1469598103934665603ull` 少一位末尾 `7`，留待后续 TWR 专项重构统一处理，避免本轮误伤 TWR hash QA）。
2. **数值与性能红线**：
   - 所有哈希（FNV-1a-64）字节序、整数溢出检查、整数向下取整除法 `floor_div`、时间截断逻辑必须与原实现逐位一致。
   - 严禁在热路径引入堆分配或 `std::vector` 隐式扩容。
   - 禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`。

---

## 2. 目标目录结构与新旧文件映射

| 类别 | 原文件 / 现状 | 目标文件 / 改动要点 |
|---|---|---|
| **新增哈希库** | `sync_kernels.h`、`stage_simd_utils.cc`、`lib/sic/internal/common_math.h`、`lib/sic/unified/config_and_templates.cc` 各自手写 FNV-1a-64 | 新增 `include/openuwb/support/hash.h`（header-only，`namespace openuwb::support`），统一提供 `fnv1a64_*` 家族 |
| **规范 Checked Math** | `include/openuwb/support/checked_math.h` 误用 `openuwb::sensing::radar_i64_*`；`floor_div` 与 `finite_cf/cd` 藏在 `lib/sic/internal/common_math.h` | 重构 `checked_math.h` 到 `openuwb::support::checked_i64_*`，并吸纳 `floor_div` 与 `is_finite_complex` |
| **扩展 Timing** | `lib/sic/internal/common_math.h` 与 `lib/runtime/rx/continuous_rx_engine.cc` 各自包装微秒计时 | `include/openuwb/support/timing.h` 增补 `elapsed_us_f_since(Clock::time_point t0)`，上层删去重复包装 |
| **新增纯解析库** | `parse_double`/`parse_u64`/`parse_i64`/`split_csv`/`parse_hex_bytes`/`json_escape` 在 `tx_cli.cc`/`radar_cli.cc`/`rx_cli.cc`/`twr_native_phy_demo.cc`/`pipeline_result_json.h` 重复实现 | 新增 `include/openuwb/support/parse.h`（纯 C++17 标准库，无 I/O，header-only） |
| **清理 Support 残留** | `gr_complex.h` 仅剩 1 处生产头与 8 个单测；`defaults.h` 与 `sample_rate.h` 重复定义采样率且含 GRC 注释；`burst_schedule_grid.h` 用 `#ifndef` 宏守卫；`lib/support/uwb_*.cc` 旧前缀 | 迁移后删除 `gr_complex.h`；`defaults.h` 复用 `sample_rate.h` 常量并清注释；`burst_schedule_grid.h` 改 `#pragma once`；重命名 `simd_runtime.cc` / `kernel_backend.cc` |
| **门禁与单测** | `tests/unit/support/` 缺少新工具单测；`check_layer_boundaries.py` 仅拦 `INCLUDED_*` 宏守卫 | 新增 `tests/unit/support/qa_uwb_support_utils.cc`；`run_native_install_consumer.sh` 校验新头安装；`check_layer_boundaries.py` 禁止 `gr_complex.h` 与 `#ifndef OPENUWB_` 宏守卫 |

---

## 3. 精确 API 契约与门禁规则

### 3.1 `include/openuwb/support/hash.h`

```cpp
#pragma once
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace openuwb {
namespace support {

inline constexpr uint64_t kFnv1a64Offset = 14695981039346656037ULL;
inline constexpr uint64_t kFnv1a64Prime  = 1099511628211ULL;

inline uint64_t fnv1a64_bytes(uint64_t h, const void* data, size_t count) noexcept;
inline uint64_t fnv1a64_u32_le(uint64_t h, uint32_t v) noexcept;
inline uint64_t fnv1a64_u64_le(uint64_t h, uint64_t v) noexcept;
inline uint64_t fnv1a64_u64(uint64_t h, uint64_t v) noexcept;    // raw host-endian 8 bytes (matches SIC historical key)
inline uint64_t fnv1a64_i64(uint64_t h, int64_t v) noexcept;
inline uint64_t fnv1a64_f32(uint64_t h, float v) noexcept;       // 32-bit IEEE pattern via memcpy
inline uint64_t fnv1a64_f64(uint64_t h, double v) noexcept;      // 64-bit IEEE pattern via memcpy
inline uint64_t fnv1a64_cf32(uint64_t h, std::complex<float> v) noexcept; // 分别喂 real/imag float
inline uint64_t fnv1a64_word64(uint64_t h, const void* data, size_t bytes) noexcept; // 8-byte word stride + byte tail (matches sic/unified/config_and_templates.cc)

} // namespace support
} // namespace openuwb
```

> **注意字节序保真**：`sync_kernels.h` 原有 3 套历史哈希方式：
> 1. `detail::fnv1a_u32` / `fnv1a_u64` 按小端字节序喂 `fnv1a_bytes` → 对应 `fnv1a64_u32_le` / `fnv1a64_u64_le`；
> 2. `real_sync_template_key` / `shaped_template_key` 按 `uint32_t` 整字直接异或 `(h ^ static_cast<uint64_t>(bits[0])) * kFnv1a64Prime`；
> 3. `cir_template_key` 按 `static_cast<uint8_t>(code[i])` 逐字节异或。
> 迁入 `hash.h` 后，若某个调用点原本逐字或按小端异或，**必须保持与原实现完全相同的算术路径**，不得强行改写字节序导致缓存 key 变化。

### 3.2 `include/openuwb/support/checked_math.h`

- 命名空间统一为 `openuwb::support`（移除 `openuwb::sensing` 与 `radar_` 前缀）：
  - `checked_i64_from_size(size_t v, int64_t& out) noexcept`
  - `checked_i64_from_u64(uint64_t v, int64_t& out) noexcept`
  - `checked_i64_mul(int64_t a, int64_t b, int64_t& out) noexcept`
  - `checked_i64_add(int64_t a, int64_t b, int64_t& out) noexcept`
  - `checked_i64_sub(int64_t a, int64_t b, int64_t& out) noexcept`
- 新增下沉的纯数学辅助（来自 `lib/sic/internal/common_math.h`）：
  - `floor_div(int64_t a, int64_t b) noexcept`（支持负被除数向负无穷取整）
  - `is_finite_complex(const std::complex<float>& v) noexcept` 与 `is_finite_complex(const std::complex<double>& v) noexcept`

### 3.3 `include/openuwb/support/timing.h`

- 在 `openuwb::timing` 中增补：
  ```cpp
  /// Fractional microseconds elapsed since t0 (matches SicTimings /
  /// ContinuousRxEngine elapsed_us_f contract).
  inline double elapsed_us_f_since(Clock::time_point t0)
  {
      return elapsed_us_f(t0, now());
  }
  ```

### 3.4 `include/openuwb/support/parse.h`

- 命名空间 `openuwb::support`，仅依赖 C++17 标准库（`<cmath>`, `<cstdint>`, `<cstdlib>`, `<cerrno>`, `<limits>`, `<string>`, `<string_view>`, `<vector>`）：
  - `inline bool parse_double(std::string_view text, double& out) noexcept`（严格整串解析 + `std::isfinite(out)`，拒绝空串与尾随垃圾字符）
  - `inline bool parse_u64(std::string_view text, uint64_t& out) noexcept`（严格整串十进制解析，拒绝空串、负号 `'-'`、前导空白之外的非数字及溢出）
  - `inline bool parse_i64(std::string_view text, int64_t& out) noexcept`（严格整串十进制解析，拒绝空串、尾随字符与 `ERANGE` 溢出）
  - `inline std::vector<std::string> split_csv(std::string_view text)`（按 `,` 切分并 trim 两端空白，跳过空段）
  - `inline bool parse_hex_bytes(std::string_view hex, std::vector<uint8_t>& out, std::string& error)`（支持忽略空白/`0x` 可选或保持原 `tx_cli.cc` 严格偶数 hex 契约——与原 `tx_cli.cc` 逐行等价）
  - `inline std::string json_escape(std::string_view text)`（转义 `"`、`\`、控制字符 `\b`/`\f`/`\n`/`\r`/`\t` 及 `< 0x20` 为 `\u00XX`）

### 3.5 `tools/check_layer_boundaries.py` 门禁增量

1. 扩展 `STALE_GUARD_RE`：在 `include/openuwb/` 下除 `INCLUDED_`、`INCLUDED_GNURADIO_UWB_` 外，同步禁止 `#ifndef OPENUWB_` 传统宏守卫（强制统一使用 `#pragma once`）。
2. 新增退役头检查：全仓（`include/`、`lib/`、`apps/`、`tests/`）禁止再 `#include <openuwb/support/gr_complex.h>`。

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑与并行度

```text
Wave 0 (Coordinator)
  └── 切分支 refactor/support-cleanup，跑基线 check_layer_boundaries.py & dev-avx2 确认绿灯
        │
        ▼
Wave 1 (Subagent A: Support 地基收敛，单兵优先完成以冻结新 API)
  └── 新增 hash.h, parse.h；重构 checked_math.h, timing.h, defaults.h, burst_schedule_grid.h；
      重命名 lib/support/{uwb_simd_runtime,uwb_kernel_backend}.cc 并更新 lib/support/CMakeLists.txt
        │
        ▼
Wave 2 (3 个 Subagent 严格并行，零文件冲突，依赖 Wave 1)
  ├── Subagent B: phy/hrp + sensing + radio 迁移 (checked_math / hash / 删 gr_complex)
  ├── Subagent C: sic + runtime/rx 迁移 (common_math 转发 / config_and_templates / continuous_rx_engine)
  └── Subagent D: apps/ 纯解析与 JSON 转义收敛 (tx_cli, radar_cli, rx_cli, twr_native_phy_demo, pipeline_result_json)
        │
        ▼
Wave 3 (Coordinator 集成、测试迁出、删除退役头与门禁收口)
  └── 删除 include/openuwb/support/gr_complex.h；更新 8 个测试文件中的 gr_complex + qa_uwb_radar_timing_core.cc；
      新增 tests/unit/support/qa_uwb_support_utils.cc 并注册 tests/CMakeLists.txt；
      更新 run_native_install_consumer.sh 与 tools/check_layer_boundaries.py；跑全套验证
```

### 4.2 文件所有权矩阵（严禁越界编辑）

| 执行者 | 独占修改/新建范围 | 禁止触碰范围 |
|---|---|---|
| **Subagent A** | `include/openuwb/support/{hash.h,parse.h,checked_math.h,timing.h,defaults.h,burst_schedule_grid.h}`、`lib/support/*` | `gr_complex.h`（Wave 3 删除）、`domain_config.h`、所有上层域与 `tests/` |
| **Subagent B** | `include/openuwb/phy/hrp/common/sync_kernels.h`、`lib/phy/hrp/rx/stage_simd_utils.cc`、`lib/phy/hrp/common/sync_cir_core.cc`、`include/openuwb/phy/hrp/rx/acq/energy_preamble_detector.h`、`lib/sensing/radar_sfd_core.cc`、`lib/sensing/radar_timing_core.cc`、`include/openuwb/radio/uhd_config.h` | `support/`、`sic/`、`runtime/`、`apps/`、`tests/` |
| **Subagent C** | `lib/sic/internal/common_math.h`、`lib/sic/unified/config_and_templates.cc`、`lib/runtime/rx/continuous_rx_engine.cc` | `support/`、`phy/`、`sensing/`、`radio/`、`apps/`、`tests/` |
| **Subagent D** | `apps/openuwb_tx/tx_cli.cc`、`apps/openuwb_radar/radar_cli.cc`、`apps/openuwb_rx/rx_cli.cc`、`apps/twr_native_phy_demo.cc`、`apps/pipeline_result_json.h` | `include/`、`lib/`、`tests/` |
| **Coordinator** | 删除 `include/openuwb/support/gr_complex.h`；`tests/unit/phy/{qa_uwb_hrp_mod_core.cc,qa_uwb_hrp_mod_rx_loopback.cc,demod_core_test_helpers.h,hrp_mod_test_helpers.h}`；`tests/unit/sensing/qa_uwb_radar_{timing_core,sfd_core,cir_estimator,cir_core}.cc`；`tests/unit/support/qa_uwb_support_utils.cc`；`tests/CMakeLists.txt`；`tests/integration/install_consumer/run_native_install_consumer.sh`；`tools/check_layer_boundaries.py` | 不擅自改写算法语义 |

---

## 5. 各 Subagent 详细指令清单

### 5.1 Subagent A（Support 地基整理）

1. 新建 `include/openuwb/support/hash.h`（按 §3.1 契约实现，header-only）。
2. 新建 `include/openuwb/support/parse.h`（按 §3.4 契约实现，header-only，无 `std::iostream`/`cstdio`）。
3. 更新 `include/openuwb/support/checked_math.h`：
   - 命名空间改为 `openuwb::support`，符号重命名为 `checked_i64_from_size`、`checked_i64_from_u64`、`checked_i64_mul`、`checked_i64_add`、`checked_i64_sub`。
   - 增加 `floor_div` 与 `is_finite_complex`（`std::complex<float>` / `std::complex<double>`）。
4. 更新 `include/openuwb/support/timing.h`：增补 `elapsed_us_f_since(Clock::time_point t0)`。
5. 更新 `include/openuwb/support/burst_schedule_grid.h`：
   - `#ifndef OPENUWB_SUPPORT_BURST_SCHEDULE_GRID_H` 替换为 `#pragma once`（删除末尾 `#endif`）。
   - 将文件内全部 `sensing::radar_i64_*` 调用替换为 `checked_i64_*`（同在 `openuwb::support` 命名空间下）。
   - 清理文件头注释中过时的 `uwb_radar_checked_math.h`、`uwb_radar_cir_estimator.h`、`uwb_echo_burst_backend.h` 文件名引用。
6. 更新 `include/openuwb/support/defaults.h`：
   - `#include <openuwb/support/sample_rate.h>`。
   - `kSampleRateHz = support::kWorkRate998p4MHz`、`kNativeSampleRateHz = support::kNativeRate737p28MHz`、`kCg400NativeSampleRateHz = support::kNativeRate491p52MHz`。
   - 清理 `GRC YAML`、`block factory defaults`、`UwbDetector`、`UwbScheduledExtractor` 等历史注释表述（保持所有常量名与数值 100% 不变，确保 `qa_uwb_defaults` 全过）。
7. 重命名 `lib/support/uwb_simd_runtime.cc` → `lib/support/simd_runtime.cc`、`lib/support/uwb_kernel_backend.cc` → `lib/support/kernel_backend.cc`，同步更新 `lib/support/CMakeLists.txt`。

### 5.2 Subagent B（PHY / Sensing / Radio 迁移）

1. `include/openuwb/phy/hrp/common/sync_kernels.h` 与 `lib/phy/hrp/rx/stage_simd_utils.cc`：
   - 引入 `<openuwb/support/hash.h>`。
   - 删除 `detail::kFnvOffsetBasis`、`detail::kFnvPrime`、`detail::fnv1a_bytes`、`detail::fnv1a_u32`、`detail::fnv1a_u64` 的重复定义；`stage_simd_utils.cc:56-70` 改为调用 `support::kFnv1a64Offset`、`support::fnv1a64_bytes`、`support::fnv1a64_u32_le`、`support::fnv1a64_u64_le`。
   - `real_sync_template_key`、`cir_template_key`、`shaped_template_key` 复用 `support::kFnv1a64Offset` / `support::kFnv1a64Prime`（注意保留逐字/逐字节计算顺序，确保 key 逐位不变）。
2. `lib/phy/hrp/common/sync_cir_core.cc`、`lib/sensing/radar_sfd_core.cc`、`lib/sensing/radar_timing_core.cc`、`include/openuwb/radio/uhd_config.h`：
   - 将全部 `sensing::radar_i64_*` / `radar_i64_*` 替换为 `openuwb::support::checked_i64_*`。
3. `include/openuwb/phy/hrp/rx/acq/energy_preamble_detector.h`：
   - 删除 `#include <openuwb/support/gr_complex.h>`，改为 `#include <complex>`，将 `std::vector<gr_complex> fir_taps_;` 改为 `std::vector<std::complex<float>> fir_taps_;`。

### 5.3 Subagent C（SIC / Runtime-RX 迁移）

1. `lib/sic/internal/common_math.h`：
   - `#include <openuwb/support/checked_math.h>` 与 `#include <openuwb/support/hash.h>`。
   - 删除自实现的 `kFnvOffset`、`kFnvPrime`、`finite_cf`、`finite_cd`、`floor_div`、`elapsed_us_u64`、`elapsed_us_f`、`fnv1a_bytes`、`hash_mix_*`、`hash_*`，保留极薄的 `using` / `inline` 转发到 `openuwb::support` 与 `openuwb::timing`（`elapsed_us_since` / `elapsed_us_f_since`），使 `lib/sic/*` 其余文件无需大面积修改。
2. `lib/sic/unified/config_and_templates.cc`：
   - 移除匿名命名空间中手写的 `hash_words64`，改为调用 `openuwb::support::fnv1a64_word64`。
3. `lib/runtime/rx/continuous_rx_engine.cc`：
   - 删除第 116–119 行多余的 `elapsed_us` 本地包装函数，调用点直接替换为 `timing::elapsed_us_f(...)`。

### 5.4 Subagent D（Apps 纯解析与 JSON 转义收敛）

1. `apps/openuwb_tx/tx_cli.cc`、`apps/openuwb_radar/radar_cli.cc`、`apps/openuwb_rx/rx_cli.cc`、`apps/twr_native_phy_demo.cc`、`apps/pipeline_result_json.h`：
   - 引入 `<openuwb/support/parse.h>`。
   - 删除各文件内重复的 `parse_double`、`parse_u64`、`parse_i64`、`split_csv`、`parse_hex_bytes`、`json_escape`，改为调用 `openuwb::support::*`（保持各 CLI 报错文案和边界校验逻辑一致，如范围限制 `<= 65535`、`> 0` 等仍在调用侧保留）。

### 5.5 Coordinator（Wave 3 收口）

1. 将 8 个残留 `#include <openuwb/support/gr_complex.h>` 的测试文件迁移至 `<complex>` + `std::complex<float>`（或局部 `using gr_complex = std::complex<float>;`）：
   - `tests/unit/phy/qa_uwb_hrp_mod_core.cc`
   - `tests/unit/phy/qa_uwb_hrp_mod_rx_loopback.cc`
   - `tests/unit/phy/demod_core_test_helpers.h`
   - `tests/unit/phy/hrp_mod_test_helpers.h`
   - `tests/unit/sensing/qa_uwb_radar_timing_core.cc`（同时将 `openuwb::sensing::radar_i64_{mul,add}` 改为 `openuwb::support::checked_i64_{mul,add}`）
   - `tests/unit/sensing/qa_uwb_radar_sfd_core.cc`
   - `tests/unit/sensing/qa_uwb_radar_cir_estimator.cc`
   - `tests/unit/sensing/qa_uwb_radar_cir_core.cc`
2. 删除 `include/openuwb/support/gr_complex.h`。
3. 新增 `tests/unit/support/qa_uwb_support_utils.cc` 覆盖：
   - `hash.h`（`fnv1a64_bytes`、`fnv1a64_u32_le`、`fnv1a64_u64_le`、`fnv1a64_word64` 已知向量与小端/大端一致性）；
   - `checked_math.h`（`checked_i64_*` 溢出边界、`floor_div` 正/负被除数与负除数、`is_finite_complex` NaN/Inf）；
   - `parse.h`（`parse_double`、`parse_u64` 拒绝负号/溢出/尾随字符、`parse_i64`、`split_csv`、`parse_hex_bytes`、`json_escape`）。
   在 `tests/CMakeLists.txt` 注册 `qa_uwb_support_utils.cc`（无需链接额外重库，仅 `openuwb_support`）。
4. 更新 `tests/integration/install_consumer/run_native_install_consumer.sh`：将 `openuwb/support/hash.h`、`openuwb/support/checked_math.h`、`openuwb/support/parse.h` 加入已安装头文件校验清单。
5. 更新 `tools/check_layer_boundaries.py`：新增 `gr_complex.h` 禁用检查与 `#ifndef OPENUWB_` 宏守卫检查。

---

## 6. 验收命令与通过标准

```sh
# 1. 静态层边界与纯净性门禁
python3 tools/check_layer_boundaries.py

# 2. 日常 dev-avx2 快速构建与受影响域全测
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -R "qa_uwb_(defaults|log|timing|support_utils|radar_timing|sync_cir)" --output-on-failure -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L rx_sic --output-on-failure -j

# 3. 交付级全量验证（no-uhd + scalar-debug + install_consumer）
env -u LD_LIBRARY_PATH cmake --preset no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --test-dir build/no-uhd -E "uwb_qa_uwb_uhd_backend_device" --output-on-failure -j

env -u LD_LIBRARY_PATH cmake --preset scalar-debug
env -u LD_LIBRARY_PATH cmake --build --preset scalar-debug -j
env -u LD_LIBRARY_PATH ctest --test-dir build/scalar-debug -E "uwb_qa_uwb_uhd_backend_device" --output-on-failure -j

rm -rf /tmp/openuwb-support-install
env -u LD_LIBRARY_PATH cmake --install build/no-uhd --prefix /tmp/openuwb-support-install
env -u LD_LIBRARY_PATH tests/integration/install_consumer/run_native_install_consumer.sh --prefix /tmp/openuwb-support-install
```

**通过标准**：
- `check_layer_boundaries.py` 返回 `OK`；
- `no-uhd`、`scalar-debug` 全量非设备测试 100% 通过，`uwb_qa_support_utils` 与 `run_native_install_consumer.sh` 全绿；
- 全仓 `grep -rn "gr_complex\.h\|radar_i64_" include/ lib/ apps/ tests/` 零命中。
