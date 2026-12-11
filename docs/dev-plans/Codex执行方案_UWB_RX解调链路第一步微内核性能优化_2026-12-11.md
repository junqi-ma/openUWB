# Codex 执行方案：UWB RX 解调链路第一步微内核性能优化（2026-12-11）

> - **基线提交**：`main @ e9a3d1e`（已完成 RX 解调路径剪枝与 Phase 0–5 架构收敛）。
> - **目标**：在不改变物理层算法语义、不放宽任何既有 QA 容差、兼容 `AVX2` / `AVX512` / `SCALAR` 三种编译宏路径、保持零堆分配契约的前提下，完成第一步（微内核与热路径零风险优化）开发。
> - **参考约定**：[`AGENTS.md`](../../AGENTS.md)。

---

## 0. 本步范围与目标

| 子模块 | 目标文件 | 核心动作 | 预期单点提速 |
|---|---|---|---|
| **1. ML CFO 核** | [`lib/phy/hrp/rx/sync/cfo_ml.cc`](../../lib/phy/hrp/rx/sync/cfo_ml.cc) | 预计算旋转因子表 + `float` AVX2 Radix-2 FFT + `__m256d` AVX2 Newton 精化 | 净估计耗时 **4×–8×** |
| **2. CL-3 Viterbi & FEC 零分配** | [`lib/phy/hrp/rx/fec/viterbi_biorth.cc`](../../lib/phy/hrp/rx/fec/viterbi_biorth.cc)、[`lib/phy/hrp/rx/fec/secded.cc`](../../lib/phy/hrp/rx/fec/secded.cc)、[`include/openuwb/phy/hrp/rx/demod_scratch.h`](../../include/openuwb/phy/hrp/rx/demod_scratch.h) | `__m128` 无分支 4-state ACS + 4-bit 压缩回溯；彻底消除 Trace/Rescue 路径堆分配 | Viterbi **3×–5×**，低 SNR 路径 **0 次 `malloc`** |
| **3. Timing 热循环去模去分支** | [`lib/phy/hrp/rx/sync/timing_sync.cc`](../../lib/phy/hrp/rx/sync/timing_sync.cc) | `align_and_merge_blocks` 分段连续化消除 64 位 `%` 除法；`evaluate_cir_par` 无分支求和 | 合并与 PAR 阶段 **3×–6×** |

---

## 1. 模块一：ML CFO 微内核重写（`cfo_ml.cc`）

### 1.1 问题描述
在 [`cfo_ml.cc`](../../lib/phy/hrp/rx/sync/cfo_ml.cc#L48-L80) 与 [`#L251-L321`](../../lib/phy/hrp/rx/sync/cfo_ml.cc#L251-L321) 中：
1. **朴素标量 `double` FFT**：`fft_radix2_inplace()` 每包在蝶形外层现场调用 `std::cos`/`std::sin`，内层以串行链式复乘 `w *= wlen` 递推旋转因子（1024 点最后一级连乘 512 次），既阻断指令级并行，又在纯标量 `double` 上浪费了 4× 吞吐。
2. **标量 Newton-Raphson 精化**：`eval_spectrum()` 在每次迭代中对最多 `count = 232` 个符号做纯标量 `std::complex<double>` 循环，且每 32 点调一次 `std::cos`/`std::sin`（最多 5 轮迭代 × 3 次回溯 = 15 遍遍历）。

### 1.2 数学原理

#### (1) 粗搜（Zero-Padded 周期图 FFT）精度分析
设经 Huber 软限幅后的符号相关序列为 $\tilde{z}[k]\ (k=0,\dots,N-1)$，补零至 $N_{\text{fft}} = \operatorname{next\_pow2}(\max(256, 4N)) \in \{256, 512, 1024, 2048\}$：
$$
X[m] = \sum_{k=0}^{N-1} \tilde{z}[k] e^{-j \frac{2\pi}{N_{\text{fft}}} m k}, \quad m \in [0, N_{\text{fft}})
$$
- **为什么粗搜可安全降至 `float`（FP32）**：FFT 仅用于定位全局主峰 bin $k_{\text{best}}$ 并做三点对数抛物线插值给出 Newton 初值 $\omega^{(0)}$。$4\times$ 补零后主瓣宽度覆盖 8 个 bin，FP32（24-bit 尾数，$\approx 10^{-7}$ 相对误差）引入的频偏初值误差 $< 10^{-4}$ bin（$< 0.1\text{ Hz}$），远小于 Newton 局部二次收敛域（$\pm 0.5$ bin $\approx \pm 480\text{ Hz}$），**对最终估计精度零影响**。

#### (2) 精化（中心化周期图 Newton-Raphson）向量化数学形式
令中心化下标 $u_k = k - \frac{N-1}{2}$，$v_k(\omega) = \tilde{z}[k] e^{-j\omega u_k}$，周期图目标函数及其一、二阶导数为：
$$
S_0(\omega) = \sum_{k=0}^{N-1} v_k(\omega), \quad S_1(\omega) = \sum_{k=0}^{N-1} u_k v_k(\omega), \quad S_2(\omega) = \sum_{k=0}^{N-1} u_k^2 v_k(\omega)
$$
$$
J(\omega) = |S_0(\omega)|^2, \quad J'(\omega) = 2 \operatorname{Im}\!\big(S_0^*(\omega) S_1(\omega)\big), \quad J''(\omega) = 2\Big(|S_1(\omega)|^2 - \operatorname{Re}\!\big(S_0^*(\omega) S_2(\omega)\big)\Big)
$$
- **为什么精化保留 `double`（AVX2 `__m256d`，4 路并行）**：
  - $u_k^2 \le 128^2 = 16384$，$S_2$ 与 $J''$ 动态范围较大，且代码保留 `J2 < -1e-18` 凹性判据与 `|accepted| < 1e-8` 收敛门限；
  - 用 **AVX2 4-wide `double`（SoA 实虚分离）** 一次算 4 个符号，$N = 232$ 仅需 **58 次迭代**（约 0.3–0.5 µs/轮），既拿满 4× SIMD 吞吐，又保证与原标量 `double` 实现几乎逐位一致（绝对无需放宽 [`qa_uwb_cfo_ml.cc`](../../tests/unit/phy/qa_uwb_cfo_ml.cc#L344-L353) 中 `5 Hz` 容差）。
- **4 路复指数向量递推**：
  - 构造 4 路初始相量（实部 `ph_re`、虚部 `ph_im`）：
    $$\mathbf{p}_0 = \big[e^{-j\omega u_0},\; e^{-j\omega (u_0+1)},\; e^{-j\omega (u_0+2)},\; e^{-j\omega (u_0+3)}\big]$$
  - 每步统一乘以标量广播步进 $d_4 = e^{-j 4\omega} = \cos(4\omega) - j\sin(4\omega)$：
    $$\mathbf{p}_{m+1} = \mathbf{p}_m \cdot d_4$$
  - 每 16 组（即 64 个符号）仅做 1 次重锚（4 点用 `ph0 * [1, step1, step2, step3]` 派生，全循环只需 1 次 `cos/sin` / 64 点，较原实现减少 **2×** 超越函数调用且消除串行依赖）。

### 1.3 修改设计
1. **预计算旋转因子表（只读常量/冷初始化，零每包分配）**：
   - 在 `cfo_ml.cc` 匿名命名空间中，按 `nfft ∈ {256, 512, 1024, 2048}` 缓存只读表（`static const` 一次初始化，线程安全）：
     - `bitrev[nfft]`（位反转置换表，支持 `nfft <= 2048`；超长退回原位计算）；
     - `twiddle_re[nfft/2]`, `twiddle_im[nfft/2]`（按级打包的 FP32 旋转因子 $W_{len}^j = \cos(-2\pi j/len) + j\sin(-2\pi j/len)$，SoA 存储）。
2. **`float` SoA AVX2 Radix-2 FFT**：
   - 使用栈上 16 KiB 对齐缓冲（`alignas(32) float re[2048], im[2048]` 覆盖 `nfft <= 2048`；若超出则退回 `workspace.cfo_fft_buf`）。
   - 位反转拷贝同时完成 `make_zt(k)` 写入与尾部清零（省去一遍 `assign` + 一遍填充 + 原地置换交换）。
   - 蝶形分两段：
     - `len = 2, 4`（`half = 1, 2`）：直接手写小步长无跨度合并（`len=2` 纯加减，`len=4` 乘 `-j` 仅交换实虚符号，零乘法）；
     - `len >= 8`（`half >= 4`）：在 `#if UWB_SIMD_HAVE_AVX2` 下用 `__m256`（8 路 `float`）一次做 8 个蝶形（`len >= 16`）或 `__m128`（`len == 8`），全部使用 `_mm256_fmadd_ps` / `_mm256_fmsub_ps`；无 AVX2 时回退到查表标量蝶形（依然比原 `w *= wlen` 快 2× 以上）。
3. **AVX2 `__m256d` `eval_spectrum`**：
   - 在 FFT 之前将软限幅序列直接写入栈上对齐数组 `alignas(32) double zt_re[512], zt_im[512]`（当 `count <= 512`；超出时退回 `workspace.cfo_fft_buf`），彻底避免 FFT 破坏输入后在 `#L245-L246` 再重算一遍 `make_zt(k)`。
   - 在 `#if UWB_SIMD_HAVE_AVX2` 下用 `__m256d` 同时累加 `s0_re/im, s1_re/im, s2_re/im`（6 个向量累加器，最后水平规约）；尾部 `< 4` 个点走标量收尾。
   - **保持所有边界/回溯/凹性判据不变**：`max_step = kPi / count`、`J2 < -1e-18`、最多 5 轮 × 3 次回溯、`std::abs(accepted) < 1e-8` 全部原样保留，确保极端低 SNR 与干扰场景行为零回退。

### 1.4 预期改动文件
- [`lib/phy/hrp/rx/sync/cfo_ml.cc`](../../lib/phy/hrp/rx/sync/cfo_ml.cc)：引入 `<openuwb/support/simd_config.h>` 与 `<immintrin.h>`（受 `UWB_SIMD_HAVE_AVX2` 守卫），替换 `fft_radix2_inplace` 与 `eval_spectrum`。
- （可选）若不想使用大栈数组，也可在 [`DemodWorkspace`](../../include/openuwb/phy/hrp/rx/demod_scratch.h) 中增加 `cfo_fft_re` / `cfo_fft_im`（并在 [`DemodWorkspace::reserve()`](../../lib/phy/hrp/rx/burst_demodulator.cc#L22) 预留 2048），推荐优先使用栈上 16 KiB + 超大退回 `workspace.cfo_fft_buf` 以保持 `DemodWorkspace` 精简。

---

## 2. 模块二：`__m128` 无分支 4-State CL-3 Viterbi 与 FEC 零堆分配（`viterbi_biorth.cc` + `secded.cc`）

### 2.1 问题描述
1. **分支预测惩罚与回溯写带宽**（[`viterbi_biorth.cc`](../../lib/phy/hrp/rx/fec/viterbi_biorth.cc#L222-L262)）：
   - `vitdec_cl3_biorth()` 对每个符号调用 8 次 `cl3_acs_update_soft()`，内部使用 `if (m < ns[nst])` 标量分支。随机载荷下分支预测命中率接近 50%，触发高频流水线冲刷；且每步写 `4 bytes` 到 `back[N*4]`（1250 步 = 5 KB），并先执行 `std::fill_n(stack, N*4, 0)` 清零。
2. **热路径与救援路径残留堆分配**：
   - [`viterbi_biorth.cc:272-273`](../../lib/phy/hrp/rx/fec/viterbi_biorth.cc#L272-L273)：`vitdec_cl3_biorth_trace()` 每次调用新建 `std::vector<float> diff(N * 4, INF)` 与 `std::vector<uint8_t> alt(N * 4, 0)`；调用方 [`secded.cc`](../../lib/phy/hrp/rx/fec/secded.cc) 局部构造 `Cl3TrellisTrace tr`（内部 4 个 `std::vector` 堆分配）。
   - [`viterbi_biorth.cc:180,334`](../../lib/phy/hrp/rx/fec/viterbi_biorth.cc#L334)：`local_cl3_trellis_flip_biorth()`（及 `local_cl3_trellis_flip()`）每次调用分配 `std::vector<int8_t> back(len * 4, 0)`，在 Trellis-Chase 救援循环内单包可触发 20+ 次 `malloc/free`。
   - [`secded.cc:305`](../../lib/phy/hrp/rx/fec/secded.cc#L305)：`rescue_payload_biorth()` Phase 2 存在局部 `std::vector<int8_t> work_bits`。

### 2.2 数学原理（100% 逐位等价证明，含平局决胜规则）

IEEE 802.15.4a CL-3 卷积码 `poly2trellis(3, [2 5])` 的状态转移为：
$$
\text{nst} = (u \ll 1) \mid (\text{st} \gg 1), \quad g_0 = \text{st} \gg 1, \quad g_1 = u \oplus (\text{st} \ \& \ 1)
$$
每个目标状态 $\text{nst} \in \{0, 1, 2, 3\}$ 恰好有两条入边（共享输入比特 $u = \text{nst} \gg 1$，前驱状态分别为偶数 $2(\text{nst}\ \&\ 1)$ 和奇数 $2(\text{nst}\ \&\ 1)+1$）：

| 目标状态 `nst` | 候选 A（偶前驱，较小 `st`） | 候选 B（奇前驱，较大 `st`） |
|---:|---|---|
| **0** (`u=0`) | `st=0`: `surf[0] - a0` | `st=1`: `surf[1] + a0` |
| **1** (`u=0`) | `st=2`: `surf[2] - a1` | `st=3`: `surf[3] + a1` |
| **2** (`u=1`) | `st=0`: `surf[0] + a0` | `st=1`: `surf[1] - a0` |
| **3** (`u=1`) | `st=2`: `surf[2] + a1` | `st=3`: `surf[3] - a1` |

**向量化构造（单 `__m128` 寄存器装全部 4 状态 `surf = [s0, s1, s2, s3]`）**：
1. 重排前驱状态：
   - `even = _mm_shuffle_ps(surf, surf, _MM_SHUFFLE(2, 0, 2, 0))` $\rightarrow [s_0, s_2, s_0, s_2]$
   - `odd  = _mm_shuffle_ps(surf, surf, _MM_SHUFFLE(3, 1, 3, 1))` $\rightarrow [s_1, s_3, s_1, s_3]$
2. 构造分支度量向量：
   - `bm_a = _mm_set_ps(+a1, +a0, -a1, -a0)`（lane 0..3 依次为 `-a0, -a1, +a0, +a1`）
   - `bm_b = _mm_xor_ps(bm_a, sign_mask)`（取反即 `[+a0, +a1, -a0, -a1]`）
3. 加法与**严格 `<` 平局决胜**（与原参考实现 `if (m < ns[nst])` 及 [`qa_uwb_demod_core_fec_joint_ml.cc:1971`](../../tests/unit/phy/qa_uwb_demod_core_fec_joint_ml.cc#L1971) 零输入平局单测 100% 一致）：
   - `candA = _mm_add_ps(even, bm_a)`
   - `candB = _mm_add_ps(odd, bm_b)`
   - `lt = _mm_cmplt_ps(candB, candA)` $\rightarrow$ 仅当**严格** `candB < candA` 时该 lane 为全 `1`（平局 `candB == candA` 保留较小 `st` 的 `candA`）
   - `surf = _mm_min_ps(candB, candA)`（注意参数顺序：x86 `minps(a, b)` 定义为 `(a < b) ? a : b`，故 `candB` 在前严格等价于 `candB < candA ? candB : candA`）
   - `back_mask[t] = static_cast<uint8_t>(_mm_movemask_ps(lt))`（仅 4 bits，无需初始化 `back_mask`）
4. **4-bit 压缩回溯公式**：
   - 因目标状态 `cur` 自身已编码了输入比特 $u = \text{cur} \gg 1$，回溯每步仅需：
     ```cpp
     out[t] = static_cast<int8_t>(cur >> 1);
     cur = ((cur & 1) << 1) | ((back_mask[t] >> cur) & 1);
     ```
   - 空间从 `4 bytes/step` 降至 `1 byte/step`（2048 步仅 2 KiB 栈内存，可完全驻留 L1d；保留 1 `uint8_t`/step 省去半字节移位分支，L1 吞吐更高）。

*(注：`t = 0` 不可达态 `surf = [0, 1e30f, 1e30f, 1e30f]`：`candA` 与 `candB` 在 `nst=1,3` 上均为 `1e30f ± a1 == 1e30f`（float32 ULP 在 `1e30` 处为 `~1e23`），`lt` 为 0，`surf` 保持 `1e30f`，与原标量路径完全一致。)*

### 2.3 修改设计
1. **`vitdec_cl3_biorth()`**：
   - 仅在 `#if UWB_SIMD_HAVE_AVX2` 下启用上述 `__m128` 无分支 ACS + `uint8_t back_mask[kCl3StackTraceMax]`（超长 `N > 2048` 退回堆 vector），确保 `UWB_SIMD=SCALAR`（`debug-scalar` 预设）走纯标量参考核。
   - Scalar 分支保持现有实现不变，作为逐位对照基线。
2. **消除 `vitdec_cl3_biorth_trace()` 与 `local_cl3_trellis_flip_biorth()` 堆分配**：
   - `local_cl3_trellis_flip_biorth()` 与 `local_cl3_trellis_flip()`：改用已有的 `Cl3BackBuffer storage; int8_t* back = storage.get(len);`（8 KiB 栈缓冲，涵盖所有合法窗口长度），彻底消灭救援循环内 20+ 次 `std::vector<int8_t> back(len * 4, 0)` 分配。
   - `vitdec_cl3_biorth_trace()`：同样为 `diff` 和 `alt` 增加栈上定长缓冲（`float diff_stack[kCl3StackTraceMax * 4]`、`uint8_t alt_stack[kCl3StackTraceMax * 4]`，约 40 KiB，仅在 `N > 2048` 时退回堆分配）；同时将 `Cl3TrellisTrace` 放入 [`DemodWorkspace`](../../include/openuwb/phy/hrp/rx/demod_scratch.h) 的 `bpm_payload.decode`（在 `reserve()` 预留 `21 + 2048`），由 `secded.cc` 复用而不是每包局部构造。
   - [`secded.cc:305`](../../lib/phy/hrp/rx/fec/secded.cc#L305)：`work_bits` 改为栈定长数组 `int8_t work_bits[kCl3StackTraceMax]`（或复用 `workspace.bpm_payload.decode.decoded`），并确认 `local_cl3_trellis_flip_biorth` 接受裸指针 `int8_t* out_bits`（保留 `std::vector<int8_t>&` 重载以兼容单测）。

### 2.4 预期改动文件
- [`lib/phy/hrp/rx/fec/viterbi_biorth.cc`](../../lib/phy/hrp/rx/fec/viterbi_biorth.cc)
- [`lib/phy/hrp/rx/fec/secded.cc`](../../lib/phy/hrp/rx/fec/secded.cc) & [`lib/phy/hrp/rx/fec/frame_decoder.h`](../../lib/phy/hrp/rx/fec/frame_decoder.h)
- [`include/openuwb/phy/hrp/rx/demod_scratch.h`](../../include/openuwb/phy/hrp/rx/demod_scratch.h) & [`lib/phy/hrp/rx/burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc)（在 `DemodWorkspace::reserve()` 中预留 `Cl3TrellisTrace` 四个缓冲）。

---

## 3. 模块三：Timing 热循环去取模除法与去分支（`timing_sync.cc`）

### 3.1 问题描述
1. **1.7 万次 64 位整数取模除法**（[`timing_sync.cc:300-338`](../../lib/phy/hrp/rx/sync/timing_sync.cc#L300-L338)）：
   - `align_and_merge_blocks()` 在 `sh ∈ [-8, +8]`（17 次）× `bg_scan_len = 1016` 的双层循环中，对每个元素执行 `jj = static_cast<size_t>((j % m + m) % m)`。x86-64 64 位 `idiv` 吞吐极低（10–30 cycles）且彻底阻断编译器自动向量化。
2. **带分支的 PAR 背景均值循环**（[`timing_sync.cc:205-213`](../../lib/phy/hrp/rx/sync/timing_sync.cc#L205-L213)）：
   - `evaluate_cir_par()` 在 1016 次循环中逐点执行 `std::llabs(i - peak_i)`、`if (cyclic) d = std::min(...)`、`if (d > kGuardBandSamples)` 累加背景能量，无法向量化。

### 3.2 数学原理

#### (1) 循环移位点积/累加的二段连续拆解
对于长度 $M = \text{bg\_scan\_len}$、移位 $s \in [-R, +R]$（$|s| < M$）：
- **循环模式（`cyclic == true`）**：令 $s_+ = (s \ge 0) ? s : (s + M) \in [0, M)$，则 $j = (i + s) \bmod M$ 天然拆为两段**严格连续、无分支、无取模**的内存区间：
  - 第 1 段：$i \in [0,\; M - s_+)$，对应 `secondary[i + s_+]`（长度 $M - s_+$）；
  - 第 2 段：$i \in [M - s_+,\; M)$，对应 `secondary[i - (M - s_+)]`（长度 $s_+$）。
- **非循环模式（`cyclic == false`）**：
  - 若 $s \ge 0$：$i \in [0,\; M - s)$，对应 `secondary[i + s]`；
  - 若 $s < 0$：$i \in [-s,\; M)$，对应 `secondary[i + s]`。

两段均变为连续数组的 `float` 点积 / 向量加法，可直接被 AVX2 向量化。

#### (2) PAR 背景均值的无分支代数等价替换
设总和 $S_{\text{all}} = \sum_{i=0}^{M-1} a[i]$，保护带半径 $G = \text{kGuardBandSamples}$，峰值下标 $p = \text{best\_idx}$：
- 保护带内下标集合为 $\mathcal{G} = \{i \in [0, M) : d_{\text{cyc/lin}}(i, p) \le G\}$；
- 当 $2G + 1 < M$ 时，保护带外背景和与点数严格满足：
  $$
  S_{\text{bg}} = S_{\text{all}} - \sum_{i \in \mathcal{G}} a[i], \quad C_{\text{bg}} = M - |\mathcal{G}|
  $$
- 在 `double` 精度下对非负 `float` 能量数组做总和减保护带和（保护带长度仅 $2G+1 \ll M$），相对舍入误差 $< 10^{-14}$，且整段 $S_{\text{all}}$ 求和零分支、可完全向量化；当 `bg_cnt == 0`（极窄 ROI）时直接用 `S_all - acc[best_idx]`（`bg_cnt = M - 1`）。

### 3.3 修改设计
1. **`align_and_merge_blocks()`**：
   - 抽取小辅助函数 `double dot_f32_to_f64(const float* a, const float* b, size_t n)`（`#if UWB_SIMD_HAVE_AVX2` 下用 `__m256d` 4-wide `cvtps_pd + fmadd_pd` 保持与原 `double score` 几乎逐位一致）与 `void add_inplace_f32(float* dst, const float* src, size_t n)`。
   - 按 `cyclic` 与 `sh` 正负拆分为 1 段或 2 段连续调用，彻底移除 `%` 运算。
2. **`evaluate_cir_par()`**：
   - 先无分支累加全数组 `total_sum = sum_f32_to_f64(acc, bg_scan_len)`；
   - 再仅遍历保护带区间 `[lo, hi]`（若 `cyclic` 且跨 `0` 或 `M-1` 边界，拆成头尾两段连续小区间，注意对 $2G+1 \ge M$ 夹紧为全数组避免重复扣除）计算 `guard_sum` 与 `guard_cnt`；
   - 计算 `bg_sum = std::max(0.0, total_sum - guard_sum)`、`bg_cnt = bg_scan_len - guard_cnt`；若 `bg_cnt == 0` 且 `bg_scan_len > 1`，退回 `bg_sum = std::max(0.0, total_sum - acc[best_idx])`、`bg_cnt = bg_scan_len - 1`。

### 3.4 预期改动文件
- [`lib/phy/hrp/rx/sync/timing_sync.cc`](../../lib/phy/hrp/rx/sync/timing_sync.cc)（仅改内部匿名命名空间 `evaluate_cir_par` 与 `align_and_merge_blocks`，不改变任何公开签名）。

---

## 4. 给 Codex 的硬性约束与验收清单

### 硬性约束（必须遵守）
1. **SIMD 宏一致性**：全部 AVX2/SSE intrinsics 必须包裹在 `#if UWB_SIMD_HAVE_AVX2`（通过 `#include <openuwb/support/simd_config.h>` 引入）中，严禁使用 `-march=native` 或裸 `__AVX2__` 绕过 `UWB_SIMD=SCALAR` 构建。
2. **不放宽任何 QA 容差**：不得修改任何 `tests/` 中的精度阈值或平局断言。
3. **测试增量（遵守 Test Architecture v2）**：
   - 在现有 [`tests/unit/phy/qa_uwb_demod_core_fec_joint_ml.cc`](../../tests/unit/phy/qa_uwb_demod_core_fec_joint_ml.cc) 中补充 1 条单测：验证 `vitdec_cl3_biorth` SIMD 路径与标量参考实现在随机输入 + 全零/构造平局输入下**逐位完全一致**，且 `vitdec_cl3_biorth_trace` + `rescue_payload_biorth` 热调用不增长 `DemodWorkspace` 缓冲容量。
   - 在 [`tests/unit/phy/qa_uwb_cfo_ml.cc`](../../tests/unit/phy/qa_uwb_cfo_ml.cc) 中验证全部既有 sweep / 低 SNR / 干扰 / 大 SFO 用例全绿。
   - 保持 `tools/check_layer_boundaries.py` 通过。

### 验收命令（每条命令均须加 `env -u LD_LIBRARY_PATH`）
```sh
# 1. 层边界门禁
python3 tools/check_layer_boundaries.py

# 2. 日常 AVX2 快闭环（构建 + PHY/Runtime 单元回归）
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" --output-on-failure -j

# 3. 标量一致性回归（确保 UWB_SIMD=SCALAR 路径可编且全绿）
env -u LD_LIBRARY_PATH cmake --preset debug-scalar
env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar --target openuwb_test_phy -j
env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "domain:phy" -LE "tier:mc" --output-on-failure -j
```
