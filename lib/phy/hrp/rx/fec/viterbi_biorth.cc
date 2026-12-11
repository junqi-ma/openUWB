// SPDX-License-Identifier: GPL-3.0-or-later


// Implementations for the BPRF/CL-3 FEC and RS(63,55) stages.
// The header (demod_fec.h) keeps only declarations and the inline kernels.
#include "frame_decoder.h"
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/support/simd_config.h>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <utility>
#include <vector>


// Stage C1 split of stage_fec.cc: stage_fec_viterbi TU (zero semantic change).
namespace openuwb::hrp::rx::detail {
namespace {

inline void cl3_trellis_tables(int o0[4][2], int o1[4][2], int nxt[4][2])
{
    for (int st = 0; st < 4; ++st) {
        for (int u = 0; u < 2; ++u) {
            const auto step = openuwb::hrp::codec::cl3_transition(st, u);
            o0[st][u] = step.g0;
            o1[st][u] = step.g1;
            nxt[st][u] = step.next_state;
        }
    }
}


// ---------------------------------------------------------------------------
// Unrolled 4-state CL-3 ACS (poly2trellis(3,[2 5])).
//
// next = (u << 1) | (st >> 1), g0 = st >> 1, g1 = u ^ (st & 1).  Each target
// state therefore has exactly two predecessor edges, and both share the same
// u (so the old `for (st) for (u)` nested loop visited them in ascending st
// order):
//
//   nst = 0: (st=0,u=0) code 0, (st=1,u=0) code 1
//   nst = 1: (st=2,u=0) code 2, (st=3,u=0) code 3
//   nst = 2: (st=0,u=1) code 4, (st=1,u=1) code 5
//   nst = 3: (st=2,u=1) code 6, (st=3,u=1) code 7
//
// `code = (u << 2) | st` is exactly the survivor byte the reference loop
// stored.  The eight edges below are emitted as explicit statements with the
// same comparison (`strictly less`, i.e. the smaller (st, u) keeps an exact
// tie) and the same per-target order as the reference, so the decoded bits are
// bit-identical.  Targets that receive no improving edge keep the
// zero-initialised back pointer, exactly like the reference.
// ---------------------------------------------------------------------------
inline constexpr size_t kCl3StackTraceMax = 21 + 2048;

inline void cl3_acs_update(int m, int nst, int8_t code, int8_t* bslot, int* ns)
{
    if (m < ns[nst]) {
        ns[nst] = m;
        *bslot = code;
    }
}

inline void cl3_acs_update_soft(float m, int nst, int8_t code, int8_t* bslot,
                                float* ns)
{
    if (m < ns[nst]) {
        ns[nst] = m;
        *bslot = code;
    }
}

// Tracing-ACS update: keeps the runner-up metric (`ns2`) and the competing
// edge (`nalt`) alongside the survivor, matching the reference loop exactly.
inline void cl3_trace_update(float m, int nst, int8_t code, int8_t* bslot,
                             float* ns, float* ns2, uint8_t* nalt)
{
    if (m < ns[nst]) {
        ns2[nst] = ns[nst];
        nalt[nst] = static_cast<uint8_t>(*bslot);
        ns[nst] = m;
        *bslot = code;
    } else if (m < ns2[nst]) {
        ns2[nst] = m;
        nalt[nst] = static_cast<uint8_t>(code);
    }
}

// Traceback buffer covers the reserved PHR and payload length. Longer
// inputs fall back to a heap vector. Both are
// zero-filled, matching std::vector's value initialisation.
struct Cl3BackBuffer {
    int8_t stack[kCl3StackTraceMax * 4];
    std::vector<int8_t> heap;
    int8_t* get(size_t N)
    {
        const size_t n = N * 4;
        if (n > sizeof(stack)) {
            heap.assign(n, int8_t{0});
            return heap.data();
        }
        std::fill_n(stack, n, int8_t{0});
        return stack;
    }
};

inline float cl3_soft_path_metric(float path, int o0, int o1,
                                  float llr0, float llr1)
{
    const float c0 = (2.0f * static_cast<float>(o0) - 1.0f) * llr0;
    const float c1 = (2.0f * static_cast<float>(o1) - 1.0f) * llr1;
    return path + c0 + c1;
}

inline float cl3_biorth_branch(float m0, float m1, int o0, int o1)
{
    return (o0 == 0) ? (o1 ? m0 : -m0) : (o1 ? m1 : -m1);
}


} // namespace

void vitdec_cl3(const int8_t* rx, size_t N, std::vector<int8_t>& out)
{
    const int INF = 1000000;
    int surf[4] = { 0, INF, INF, INF };
    Cl3BackBuffer storage;
    int8_t* back = storage.get(N);
    for (size_t t = 0; t < N; ++t) {
        const int r0 = rx[2 * t];
        const int r1 = rx[2 * t + 1];
        int8_t* bt = back + t * 4;
        int ns[4] = { INF, INF, INF, INF };
        cl3_acs_update(surf[0] + ((r0 ^ 0) + (r1 ^ 0)), 0, 0, bt + 0, ns);
        cl3_acs_update(surf[1] + ((r0 ^ 0) + (r1 ^ 1)), 0, 1, bt + 0, ns);
        cl3_acs_update(surf[2] + ((r0 ^ 1) + (r1 ^ 0)), 1, 2, bt + 1, ns);
        cl3_acs_update(surf[3] + ((r0 ^ 1) + (r1 ^ 1)), 1, 3, bt + 1, ns);
        cl3_acs_update(surf[0] + ((r0 ^ 0) + (r1 ^ 1)), 2, 4, bt + 2, ns);
        cl3_acs_update(surf[1] + ((r0 ^ 0) + (r1 ^ 0)), 2, 5, bt + 2, ns);
        cl3_acs_update(surf[2] + ((r0 ^ 1) + (r1 ^ 1)), 3, 6, bt + 3, ns);
        cl3_acs_update(surf[3] + ((r0 ^ 1) + (r1 ^ 0)), 3, 7, bt + 3, ns);
        surf[0] = ns[0];
        surf[1] = ns[1];
        surf[2] = ns[2];
        surf[3] = ns[3];
    }
    int best = 0;
    for (int i = 1; i < 4; ++i)
        if (surf[i] < surf[best])
            best = i;
    out.resize(N);
    int cur = best;
    for (size_t t = N; t-- > 0;) {
        const int v = back[t * 4 + cur];
        out[t] = static_cast<int8_t>(v >> 2);
        cur = v & 3;
    }
}

void local_cl3_trellis_flip(const float* llr0,
                            const float* llr1,
                            size_t lo,
                            size_t hi,
                            int start_st,
                            int end_st,
                            const size_t* force_t,
                            const uint8_t* force_u,
                            size_t n_force,
                            std::vector<int8_t>& out_bits)
{
    int o0[4][2], o1[4][2], nxt[4][2];
    cl3_trellis_tables(o0, o1, nxt);
    const size_t len = hi - lo;
    const float INF = 1e30f;
    float surf[4] = { INF, INF, INF, INF };
    surf[start_st] = 0.0f;
    Cl3BackBuffer storage;
    int8_t* back = storage.get(len);
    for (size_t i = 0; i < len; ++i) {
        const size_t t = lo + i;
        int forced = -1;
        for (size_t f = 0; f < n_force; ++f) {
            if (force_t[f] == t) {
                forced = static_cast<int>(force_u[f]);
                break;
            }
        }
        float ns[4] = { INF, INF, INF, INF };
        for (int st = 0; st < 4; ++st) {
            if (surf[st] > 1e20f)
                continue;
            for (int u = 0; u < 2; ++u) {
                if (forced >= 0 && u != forced)
                    continue;
                const float m = cl3_soft_path_metric(
                    surf[st], o0[st][u], o1[st][u], llr0[t], llr1[t]);
                const int nst = nxt[st][u];
                if (m < ns[nst]) {
                    ns[nst] = m;
                    back[i * 4 + nst] = static_cast<int8_t>((u << 2) | st);
                }
            }
        }
        for (int s = 0; s < 4; ++s)
            surf[s] = ns[s];
    }
    int cur = end_st;
    if (surf[cur] > 1e20f) {
        for (int s = 0; s < 4; ++s)
            if (surf[s] < surf[cur])
                cur = s;
    }
    for (size_t i = len; i-- > 0;) {
        const int v = back[i * 4 + cur];
        out_bits[lo + i] = static_cast<int8_t>(v >> 2);
        cur = v & 3;
    }
}

namespace {

void vitdec_cl3_biorth_scalar(const float* m0, const float* m1, size_t N,
                              std::vector<int8_t>& out, bool terminated)
{
    const float INF = 1e30f;
    float surf[4] = { 0.0f, INF, INF, INF };
    Cl3BackBuffer storage;
    int8_t* back = storage.get(N);
    for (size_t t = 0; t < N; ++t) {
        const float a0 = m0[t];
        const float a1 = m1[t];
        int8_t* bt = back + t * 4;
        float ns[4] = { INF, INF, INF, INF };
        // Eight explicit edges in the same (st, u) order as vitdec_cl3_soft():
        // (0,0) (0,1) (1,0) (1,1) (2,0) (2,1) (3,0) (3,1).  Branch values are
        // spelled out from cl3_biorth_branch() so the kernel stays branch-free.
        cl3_acs_update_soft(surf[0] - a0, 0, 0, bt + 0, ns);
        cl3_acs_update_soft(surf[1] + a0, 0, 1, bt + 0, ns);
        cl3_acs_update_soft(surf[2] - a1, 1, 2, bt + 1, ns);
        cl3_acs_update_soft(surf[3] + a1, 1, 3, bt + 1, ns);
        cl3_acs_update_soft(surf[0] + a0, 2, 4, bt + 2, ns);
        cl3_acs_update_soft(surf[1] - a0, 2, 5, bt + 2, ns);
        cl3_acs_update_soft(surf[2] + a1, 3, 6, bt + 3, ns);
        cl3_acs_update_soft(surf[3] - a1, 3, 7, bt + 3, ns);
        for (int i = 0; i < 4; ++i)
            surf[i] = ns[i];
    }
    int best = 0;
    if (!terminated) {
        for (int i = 1; i < 4; ++i)
            if (surf[i] < surf[best])
                best = i;
    }
    out.resize(N);
    int cur = best;
    for (size_t t = N; t-- > 0;) {
        const int v = back[t * 4 + cur];
        out[t] = static_cast<int8_t>(v >> 2);
        cur = v & 3;
    }
}

#if UWB_SIMD_HAVE_AVX2
bool try_vitdec_cl3_biorth_simd(const float* m0, const float* m1, size_t N,
                                 std::vector<int8_t>& out, bool terminated)
{
    uint8_t stack[kCl3StackTraceMax];
    std::vector<uint8_t> heap;
    uint8_t* back_mask = stack;
    if (N > kCl3StackTraceMax) {
        heap.resize(N);
        back_mask = heap.data();
    }
    constexpr float kInf = 1e30f;
    const __m128 inf = _mm_set1_ps(kInf);
    const __m128 sign = _mm_set1_ps(-0.0f);
    __m128 metrics = _mm_set_ps(kInf, kInf, kInf, 0.0f);
    const auto update = [&](size_t t) {
        const __m128 even = _mm_shuffle_ps(metrics, metrics, _MM_SHUFFLE(2, 0, 2, 0));
        const __m128 odd = _mm_shuffle_ps(metrics, metrics, _MM_SHUFFLE(3, 1, 3, 1));
        const __m128 pair = _mm_unpacklo_ps(_mm_load_ss(m0 + t), _mm_load_ss(m1 + t));
        const __m128 signs = _mm_set_ps(0.0f, 0.0f, -0.0f, -0.0f);
        const __m128 branch = _mm_xor_ps(_mm_movelh_ps(pair, pair), signs);
        const __m128 a = _mm_add_ps(even, branch);
        const __m128 b = _mm_add_ps(odd, _mm_xor_ps(branch, sign));

        // Strict comparison keeps the even predecessor on ties. The
        // sentinel clamp also matches the scalar rejection of NaN edges.
        const __m128 first = _mm_min_ps(a, inf);
        back_mask[t] = static_cast<uint8_t>(_mm_movemask_ps(_mm_cmplt_ps(b, first)));
        metrics = _mm_min_ps(b, first);
    };

    update(0);
    const int first_valid = _mm_movemask_ps(_mm_cmplt_ps(metrics, inf));
    __m128 max_metrics = _mm_set1_ps(-kInf);
    for (size_t t = 1; t < N; ++t) {
        update(t);
        max_metrics = _mm_max_ps(max_metrics, metrics);
    }
    if (_mm_movemask_ps(_mm_cmplt_ps(max_metrics, inf)) == 0xf) {
        float costs[4];
        _mm_storeu_ps(costs, metrics);
        int cur = 0;
        if (!terminated) {
            for (int i = 1; i < 4; ++i)
                if (costs[i] < costs[cur])
                    cur = i;
        }
        out.resize(N);
        for (size_t t = N; --t > 0;) {
            out[t] = static_cast<int8_t>(cur >> 1);
            cur = ((cur & 1) << 1) | ((back_mask[t] >> cur) & 1);
        }
        // At t=0 a lane with no improving edge has the scalar default code 0.
        out[0] = static_cast<int8_t>((cur >> 1) & (first_valid >> cur));
        return true;
    }
    // An unreachable lane after the initial step requires the original
    // default traceback code, which cannot be represented by a predecessor bit.
    return false;
}
#endif

} // namespace

void vitdec_cl3_biorth(const float* m0, const float* m1, size_t N,
                       std::vector<int8_t>& out, bool terminated)
{
#if UWB_SIMD_HAVE_AVX2
    // Setup and compressed traceback cost more than scalar ACS on a PHR.
    if (N > kPhrSymbols && try_vitdec_cl3_biorth_simd(m0, m1, N, out, terminated))
        return;
#endif
    vitdec_cl3_biorth_scalar(m0, m1, N, out, terminated);
}

void vitdec_cl3_biorth_trace(const float* m0, const float* m1, size_t N,
                             Cl3TrellisTrace& tr,
                             bool terminated)
{
    const float INF = 1e30f;
    float surf[4] = { 0.0f, INF, INF, INF };
    Cl3BackBuffer storage;
    int8_t* back = storage.get(N);
    float diff_stack[kCl3StackTraceMax * 4];
    uint8_t alt_stack[kCl3StackTraceMax * 4];
    std::vector<float> diff_heap;
    std::vector<uint8_t> alt_heap;
    float* diff = diff_stack;
    uint8_t* alt = alt_stack;
    if (N > kCl3StackTraceMax) {
        diff_heap.resize(N * 4);
        alt_heap.resize(N * 4);
        diff = diff_heap.data();
        alt = alt_heap.data();
    }
    for (size_t t = 0; t < N; ++t) {
        const float a0 = m0[t];
        const float a1 = m1[t];
        int8_t* bt = back + t * 4;
        float ns[4] = { INF, INF, INF, INF };
        float ns2[4] = { INF, INF, INF, INF };
        uint8_t nalt[4] = { 0, 0, 0, 0 };
        cl3_trace_update(surf[0] - a0, 0, 0, bt + 0, ns, ns2, nalt);
        cl3_trace_update(surf[0] + a0, 2, 4, bt + 2, ns, ns2, nalt);
        cl3_trace_update(surf[1] + a0, 0, 1, bt + 0, ns, ns2, nalt);
        cl3_trace_update(surf[1] - a0, 2, 5, bt + 2, ns, ns2, nalt);
        cl3_trace_update(surf[2] - a1, 1, 2, bt + 1, ns, ns2, nalt);
        cl3_trace_update(surf[2] + a1, 3, 6, bt + 3, ns, ns2, nalt);
        cl3_trace_update(surf[3] + a1, 1, 3, bt + 1, ns, ns2, nalt);
        cl3_trace_update(surf[3] - a1, 3, 7, bt + 3, ns, ns2, nalt);
        for (int i = 0; i < 4; ++i) {
            surf[i] = ns[i];
            diff[t * 4 + i] = ns2[i] - ns[i];
            alt[t * 4 + i] = nalt[i];
        }
    }
    int best = 0;
    if (!terminated) {
        for (int i = 1; i < 4; ++i)
            if (surf[i] < surf[best])
                best = i;
    }
    tr.bits.resize(N);
    tr.states.resize(N + 1);
    tr.margins.resize(N);
    tr.lose_u.resize(N);
    int cur = best;
    tr.states[N] = static_cast<int8_t>(cur);
    for (size_t t = N; t-- > 0;) {
        const int v = back[t * 4 + cur];
        tr.bits[t] = static_cast<int8_t>(v >> 2);
        tr.margins[t] = diff[t * 4 + cur];
        tr.lose_u[t] = static_cast<uint8_t>(alt[t * 4 + cur] >> 2);
        cur = v & 3;
        tr.states[t] = static_cast<int8_t>(cur);
    }
}

void local_cl3_trellis_flip_biorth(const float* m0,
                                   const float* m1,
                                   size_t lo,
                                   size_t hi,
                                   int start_st,
                                   int end_st,
                                   const size_t* force_t,
                                   const uint8_t* force_u,
                                   size_t n_force,
                                   int8_t* out_bits)
{
    int o0[4][2], o1[4][2], nxt[4][2];
    cl3_trellis_tables(o0, o1, nxt);
    const size_t len = hi - lo;
    const float INF = 1e30f;
    float surf[4] = { INF, INF, INF, INF };
    surf[start_st] = 0.0f;
    Cl3BackBuffer storage;
    int8_t* back = storage.get(len);
    for (size_t i = 0; i < len; ++i) {
        const size_t t = lo + i;
        int forced = -1;
        for (size_t f = 0; f < n_force; ++f) {
            if (force_t[f] == t) {
                forced = static_cast<int>(force_u[f]);
                break;
            }
        }
        float ns[4] = { INF, INF, INF, INF };
        for (int st = 0; st < 4; ++st) {
            if (surf[st] > 1e20f)
                continue;
            for (int u = 0; u < 2; ++u) {
                if (forced >= 0 && u != forced)
                    continue;
                const float m = surf[st] + cl3_biorth_branch(
                    m0[t], m1[t], o0[st][u], o1[st][u]);
                const int nst = nxt[st][u];
                if (m < ns[nst]) {
                    ns[nst] = m;
                    back[i * 4 + nst] = static_cast<int8_t>((u << 2) | st);
                }
            }
        }
        for (int s = 0; s < 4; ++s)
            surf[s] = ns[s];
    }
    int cur = end_st;
    if (surf[cur] > 1e20f) {
        for (int s = 0; s < 4; ++s)
            if (surf[s] < surf[cur])
                cur = s;
    }
    for (size_t i = len; i-- > 0;) {
        const int v = back[i * 4 + cur];
        out_bits[lo + i] = static_cast<int8_t>(v >> 2);
        cur = v & 3;
    }
}

void clip_biorth_metrics(float* m0, float* m1, size_t N,
                         float clip_factor)
{
    if (!m0 || !m1 || N < 16 || !(clip_factor > 0.0f))
        return;
    constexpr size_t kMaxSamples = 1024;
    float sample[kMaxSamples];
    size_t ns = 0;
    if (N <= kMaxSamples) {
        for (size_t i = 0; i < N; ++i)
            sample[i] = std::max(std::abs(m0[i]), std::abs(m1[i]));
        ns = N;
    } else {
        const size_t stride = (N + kMaxSamples - 1) / kMaxSamples;
        for (size_t i = 0; i < N && ns < kMaxSamples; i += stride)
            sample[ns++] = std::max(std::abs(m0[i]), std::abs(m1[i]));
    }
    if (ns == 0)
        return;
    const size_t mid = ns / 2;
    std::nth_element(sample, sample + mid, sample + ns);
    const float median = sample[mid];
    if (!(median > 0.0f))
        return;
    const float limit = clip_factor * median;
    for (size_t i = 0; i < N; ++i) {
        float a = m0[i];
        if (a > limit)
            a = limit;
        else if (a < -limit)
            a = -limit;
        m0[i] = a;
        float b = m1[i];
        if (b > limit)
            b = limit;
        else if (b < -limit)
            b = -limit;
        m1[i] = b;
    }
}

} // namespace openuwb::hrp::rx::detail

namespace openuwb::hrp::rx::detail {
namespace {
// CL-3 Viterbi reference implementation (truncated mode): the double
// `for (st) for (u)` ACS loop kept as the bit-exact reference for the
// unrolled kernels below (and for cl3_trellis_tables users).  The hard and
// soft paths share path selection and traceback; metric types differ.
template <typename Metric, typename ExtendPath>
inline void vitdec_cl3_truncated(size_t N, Metric inf,
                                ExtendPath extend, std::vector<int8_t>& out)
{
    // octal 2 = 010 -> g0 = [0 1 0]; octal 5 = 101 -> g1 = [1 0 1].
    int o0[4][2], o1[4][2], nxt[4][2];
    cl3_trellis_tables(o0, o1, nxt);
    Metric surf[4] = { Metric{0}, inf, inf, inf };
    std::vector<int8_t> back(N * 4);
    for (size_t t = 0; t < N; ++t) {
        Metric ns[4] = { inf, inf, inf, inf };
        for (int st = 0; st < 4; ++st) {
            for (int u = 0; u < 2; ++u) {
                const Metric m = extend(t, surf[st], o0[st][u], o1[st][u]);
                const int nst = nxt[st][u];
                if (m < ns[nst]) {
                    ns[nst] = m;
                    back[t * 4 + nst] = static_cast<int8_t>((u << 2) | st);
                }
            }
        }
        for (int i = 0; i < 4; ++i)
            surf[i] = ns[i];
    }
    int best = 0;
    for (int i = 1; i < 4; ++i)
        if (surf[i] < surf[best])
            best = i;
    out.resize(N);
    int cur = best;
    for (size_t t = N; t-- > 0;) {
        const int v = back[t * 4 + cur];
        out[t] = static_cast<int8_t>(v >> 2);
        cur = v & 3;
    }
}
} // namespace
} // namespace openuwb::hrp::rx::detail
