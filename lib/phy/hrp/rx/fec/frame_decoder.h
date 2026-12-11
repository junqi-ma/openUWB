// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/common/hrp_codec.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_result.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb::hrp::rx {

struct WorkSampleProvider;

// ---------------------------------------------------------------------------
// R3 helpers: BPRF spreading LFSR, CL-3 Viterbi, and SECDED parity.
// All verified against the MATLAB golden reference (phr_ref2.mat / decode_uwb).
// ---------------------------------------------------------------------------
namespace detail {

struct PayloadDecodeWorkspace;
struct Cl3TrellisTrace;

// IEEE 802.15.4a BPRF data-scrambler spreading (lrwpan.internal.createScrambler):
// a 15-bit LFSR with s[i] = s[i-14] ^ s[i-15].  The initial state depends
// on the preamble code index; values below were exported from MATLAB R2025b
// lrwpan.internal.createScrambler for codes 9–12. This distinction is required
// for DW1000 PHR/payload data.
// Returns the +/-1 spreading stream over [start_bit, start_bit+nbits).
// The PHR field uses offset 0; the payload field is offset by the number of
// PHR active chips (21 symbols x 64 chips/burst = 1344).
using openuwb::hrp::codec::bprf_spreading;

void vitdec_cl3(const int8_t* rx, size_t N, std::vector<int8_t>& out);

// SECDED encode: 13 systematic bits -> 19-bit codeword (13 data + 6 parity).
// Parity matrix rows from lrwpan.internal.hrpSECDED (verified against golden).
using openuwb::hrp::codec::hrp_secded;

// IEEE 802.15.4 CRC-16 (reflected polynomial 0x8408, init 0).  FCS algorithm
// used by DW1000 / QM35 frames (matches uwbdecoder.ieee802154CRC16).
using openuwb::hrp::codec::crc16_802154;

// ---------------------------------------------------------------------------
// IEEE 802.15.4a RS(63,55) over GF(2^6) — matches lrwpan.internal.hrpRS.
// Field primitive poly: x^6 + x^5 + 1 (0x61).  Generator roots alpha^1..alpha^8
// with alpha = 2 (the element x).  Symbols are 6-bit, packed MSB-first.
// Systematic codeword layout (low-first poly): [55 data][8 parity] symbols =
// 330 data bits + 48 parity bits = 378 bits.  Partial blocks are formed by
// LEADING zero-padding the data field to 330 bits (verified on golden vectors).
// ---------------------------------------------------------------------------

// GF(2^6) multiply (poly 0x61).
using openuwb::hrp::codec::rs_gf_mul;

// GF(2^6) power a^n (n may be negative via modular reduction mod 63).
using openuwb::hrp::codec::rs_gf_pow;

using openuwb::hrp::codec::rs_gf_inv;

// Precomputed alpha^i / alpha^{-j} kernel lookups (GF(2^6), alpha = 2).
using openuwb::hrp::codec::rs_gf_alpha_inv_pow;
using openuwb::hrp::codec::rs_gf_alpha_pow;

// Pack 378 MSB-first bits -> 63 GF(2^6) symbols.
using openuwb::hrp::codec::rs_bits_to_syms;

// Unpack nsym symbols -> 6*nsym MSB-first bits.
using openuwb::hrp::codec::rs_syms_to_bits;

// Syndromes S_i = r(alpha^i), i=1..8.  Low-first: r(x) = sum_j r[j] x^j.
// Horner: s = (((r62 * ai) ^ r61) * ai ^ ...) ^ r0, one table multiply per
// coefficient (the old loop maintained alpha^j separately with a second
// multiply per coefficient).
void rs_syndromes(const int* r63, int* S8);

// Berlekamp-Massey over GF(2^6) on `count` syndromes S[0..count-1].
// Returns L; Lambda[0..L] with Lambda[0]=1.
int rs_berlekamp_massey_len(const int* S, int count, int* Lambda /* len >= 9 */);

// Berlekamp-Massey on S1..S8.  Returns L; Lambda[0..L] with Lambda[0]=1.
int rs_berlekamp_massey(const int* S8, int* Lambda /* len >= 9 */);

// Chien search: roots of Lambda at alpha^{-j} => error at position j.
// Returns number of roots (may exceed L if uncorrectable).
// alpha^{-j} comes from the precomputed table and Lambda(alpha^{-j}) is
// evaluated by Horner from the highest coefficient.
int rs_chien_search(const int* Lambda, int L, int* err_pos /* <=4 */);

// Forney (b=1, roots alpha^1..): e_j = Omega(X^{-1}) / Lambda'(X^{-1}).
void rs_forney(const int* S8, const int* Lambda, int L,
               const int* err_pos, int nerr, int* err_val);

bool rs_apply_corrections(int* symbols, const int* syndromes,
                          const int* locator, int degree,
                          const int* positions, int count);

// Reinsert the leading zero bits removed from shortened systematic blocks.
void expand_rs_codeword(const int8_t* coded, size_t data_bits, int8_t* block);

// Decode one RS(63,55) block: 378 coded bits -> 330 data bits (MSB-first).
// Returns false if the block is uncorrectable (more than t=4 symbol errors).
bool rs_decode_block(const int8_t* coded378, int8_t* data330);

// Full-stream RS decoder for a PSDU of `data_bits` bits (e.g. 8*L).
// Splits the coded bit stream into num_blocks = ceil(data_bits/330) blocks,
// each carrying min(330, remaining) data bits + 48 parity bits.  Partial
// blocks are leading-zero-padded to 330 data bits before decode.
bool rs_decode_stream(const std::vector<int8_t>& coded,
                      size_t data_bits,
                      std::vector<int8_t>& data_out);

void pack_psdu_bytes(const std::vector<int8_t>& bits, std::vector<uint8_t>& bytes);

bool check_psdu_fcs(const std::vector<uint8_t>& bytes,
                    uint16_t& calculated, uint16_t& received);

// Reusable buffers for the payload hard/soft decoders.  The fused payload
// stage owns one of these in DemodWorkspace, so the per-packet work vectors keep
// their capacity instead of being reallocated for every frame.  Passing
// nullptr keeps the original self-allocating behaviour (legacy callers and QA).


// Shared RS + PSDU assembly + FCS tail for the ordinary hard and soft
// decoder paths.  `out` is reset first;
// `out.ok` is set only when the RS decode succeeded, and `out.fcs_pass` then
// reports the CRC verdict (a false FCS is a decoded-but-rejected frame, not a
// decoder failure).
bool finish_rs_crc_payload(const std::vector<int8_t>& rs_cw,
                           size_t psdu_bits,
                           PayloadResult& out,
                           PayloadSubTimers* sub = nullptr,
                           PayloadDecodeWorkspace* ws = nullptr);

// Shared hard-decision payload backend: concatenate the 21 PHR symbols and the
// payload symbols, run the truncated CL-3 Viterbi, remove the 19 systematic PHR
// bits and the two tail bits, RS-decode, pack LSB-first and compute the FCS.
// The payload decoder calls it with g0/g1 produced by BPM correlation and
// uses the shared
// FEC/FCS implementation and length conventions.
bool decode_payload_hard(const std::vector<int8_t>& g0p,
                         const std::vector<int8_t>& g1p,
                         const std::vector<int8_t>& g0,
                         const std::vector<int8_t>& g1,
                         size_t psdu_bits,
                         PayloadResult& out,
                         PayloadSubTimers* sub = nullptr,
                         PayloadDecodeWorkspace* ws = nullptr);

// Re-solve a local CL-3 trellis window [lo, hi) between fixed endpoint states
// while forcing the loser input bit at one or two target steps.
void local_cl3_trellis_flip(const float* llr0,
                            const float* llr1,
                            size_t lo,
                            size_t hi,
                            int start_st,
                            int end_st,
                            const size_t* force_t,
                            const uint8_t* force_u,
                            size_t n_force,
                            std::vector<int8_t>& out_bits);

// RS(63,55) Errors-and-Erasures decoder (`v` erasures + `e` unknown errors,
// 2*e + v <= 8).  v may go up to 8: with v = 8 the block is pure-erasure
// decoded and the Berlekamp-Massey residual must be empty (e = 0); v > 8
// falls back to the plain errors-only decoder.
bool rs_decode_block_erasures(const int8_t* coded378,
                              const int* eras_pos,
                              int v,
                              int8_t* data330);

// ===========================================================================
// Joint bi-orthogonal ML CL-3 decoding (Wave 1 / JOINT-ML-VITERBI).
//
// IEEE 802.15.4 HRP BPM-BPSK maps the two CL-3 coded bits (o0, o1) onto the
// four bi-orthogonal points (+A,0), (-A,0), (0,+A), (0,-A):
//
//   (0,0) -> (+A, 0)     (0,1) -> (-A, 0)
//   (1,0) -> (0, +A)     (1,1) -> (0, -A)
//
// With (m0, m1) the two half-symbol matched-filter outputs, the exact negative
// log-likelihood (up to a symbol-common constant) is
//
//   branch(o0, o1, t) = (o0 == 0) ? (o1 ? +m0[t] : -m0[t])
//                                 : (o1 ? +m1[t] : -m1[t])
//
// and Viterbi minimises the path sum.  This keeps the BPM position and the
// BPSK polarity coupled.  The legacy split soft metric
// (llr0 = |m0| - |m1|, llr1 = max(m) - max(-m)) throws that coupling away:
// for m0 = +1.0, m1 = -0.8 the true runner-up branch (1,1) costs -0.8, but the
// split LLR turns it into the *worst* branch (+0.4).  Everything below uses
// this branch metric with the same 4-state 8-edge unrolled kernels, the same
// edge order and the same strict `<` tie break as the legacy functions.
// ===========================================================================
// ML counterpart of vitdec_cl3_soft(): same trellis, same edge order, same
// traceback.  `terminated == true` forces the final state to 0 (the standard
// appends two zero tail bits after the last RS codeword).
void vitdec_cl3_biorth(const float* m0, const float* m1, size_t N,
                       std::vector<int8_t>& out,
                       bool terminated = false);

// Tracing ML Viterbi: bits/states/margins/lose_u have exactly the same shape
// and semantics as vitdec_cl3_soft_trace().  `margins[t]` is the winning path
// metric minus the best competing merged edge (`ns2 - ns`, including the
// INF-INF == 0 behaviour of unreachable states); `lose_u[t]` is the input bit
// of that competing edge.  The eight edges are emitted in the reference
// nested-loop (st, u) order with the same strict `<` tie break.
void vitdec_cl3_biorth_trace(const float* m0, const float* m1, size_t N,
                             Cl3TrellisTrace& tr,
                             bool terminated = false);

// Bi-orthogonal twin of local_cl3_trellis_flip(): re-solve [lo, hi) between
// fixed endpoint states while forcing the loser input bit at up to two steps.
void local_cl3_trellis_flip_biorth(const float* m0,
                                   const float* m1,
                                   size_t lo,
                                   size_t hi,
                                   int start_st,
                                   int end_st,
                                   const size_t* force_t,
                                   const uint8_t* force_u,
                                   size_t n_force,
                                   int8_t* out_bits);

inline void local_cl3_trellis_flip_biorth(const float* m0,
                                   const float* m1,
                                   size_t lo,
                                   size_t hi,
                                   int start_st,
                                   int end_st,
                                   const size_t* force_t,
                                   const uint8_t* force_u,
                                   size_t n_force,
                                   std::vector<int8_t>& out_bits)
{
    local_cl3_trellis_flip_biorth(m0, m1, lo, hi, start_st, end_st,
                                 force_t, force_u, n_force, out_bits.data());
}

// Pulse-interference guard for the bi-orthogonal metrics.  The per-symbol
// amplitude max(|m0|, |m1|) is summarised by a deterministic strided sample
// (<= 1024 points, fixed stack array, zero heap allocation) and clamped to
// +/- clip_factor * median.  Sign patterns are preserved, but a single 50x
// burst can no longer outvote hundreds of clean symbols in the Viterbi path.
// `N < 16` or a non-positive median (e.g. an all-zero buffer) skips safely.
void clip_biorth_metrics(float* m0, float* m1, size_t N,
                         float clip_factor = 4.0f);

// Bi-orthogonal twin of rescue_payload_soft(): identical two-phase logic
// (Phase 1 RS errors-and-erasures v = 2/4/6/8, Phase 2 six single + fifteen
// pair trellis flips), only the local re-decode uses the ML branch metric.
// Each Phase 2 flip whose plain RS decode fails is additionally retried with
// a joint RS erasure decode over the four weakest symbols outside the flipped
// window (then the two weakest).  Only a full-frame CRC-16 match is accepted.
bool rescue_payload_biorth(const float* m0,
                           const float* m1,
                           size_t total,
                           size_t psdu_bits,
                           const Cl3TrellisTrace& tr,
                           PayloadResult& out,
                           PayloadSubTimers* sub = nullptr,
                           PayloadDecodeWorkspace* ws = nullptr);

// End-to-end bi-orthogonal payload entry point.  Same contract as
// decode_payload_soft(): the 21 PHR symbols are prepended to the payload
// symbols, one tracing Viterbi decodes the joint stream, the first 19
// systematic PHR bits and the two tail bits are removed, and the shared
// finish_rs_crc_payload() performs RS + PSDU assembly + FCS.  The rescue runs
// only when that first attempt does not pass the FCS.  A false FCS therefore
// still returns `ok == true, fcs_pass == false`, exactly like the soft path.
//
// `ws->llr0_joint` / `llr1_joint` are reused as the joined m0/m1 buffers (they
// are plain float workspaces; the name is historical).  With a workspace the
// scratch buffers are reused across calls.
bool decode_payload_biorth_soft(const float* m0p,
                                const float* m1p,
                                const float* m0,
                                const float* m1,
                                size_t payload_symbols,
                                size_t psdu_bits,
                                PayloadResult& out,
                                PayloadSubTimers* sub = nullptr,
                                PayloadDecodeWorkspace* ws = nullptr,
                                bool terminated = false,
                                bool enable_clip = false);

// Bi-orthogonal PHR entry point (21 symbols, fixed `terminated = false`
// because the PHR is followed by the payload in the same continuous CL-3
// trellis).  uwb_demod_fec.h cannot include uwb_demod_phr.h (that header
// includes this one), so the SECDED/parser tail is implemented here from the
// same hrp_secded() primitive and the same 13 corrected-address table.  Note:
// the phr_secded_parse() "long length tail-energy rollback" heuristic is NOT
// replicated; Wave 2 re-checks this decode against decode_phr_decisions() and
// the soft-chip energy at the uwb_demod_phr.h layer.  `soft_chips` and
// `ns_sfd` are accepted only to keep the call sites symmetric.
bool decode_phr_biorth_soft(const float* m0p,
                            const float* m1p,
                            const std::vector<float>& soft_chips,
                            const NsSfdResult& ns_sfd,
                            PhrResult& out);

} // namespace detail


} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later


namespace openuwb::hrp::rx {
struct DemodWorkspace;

// ---------------------------------------------------------------------------
// Stage 6 — BPRF PHR demod + convolutional decode + SECDED (R3).
// Matches helperUWBBPRFDemod + helperUWBConvDec + helperUWBPHRDecode:
//   * 21 BPM-BPSK symbols (0.85 Mbps PHR: 64 chips/burst, 512 chips/symbol),
//     de-spread with the scrambler LFSR (offset 0).
//   * rate-1/2 CL-3 Viterbi (trunc), keep the 19 PHR bits.
//   * SECDED single-bit correction / double-bit detection -> PSDU length.
// Golden: coded/decoded PHR match MATLAB, psdu_length=127, secded_pass=1.
// Build (or reuse) the PHR spreading stream.  The PN depends only on the code
// index and the fixed 21-symbol geometry; the channel template is rebuilt per
// packet by decode_phr_field().
bool prepare_phr_pn_sequence(DemodWorkspace& workspace, size_t code_index);

// Experimental fused PHR metrics + the shared PHR FEC/SECDED parser.  The PHR
// field is generated directly from CFO-compensated IQ with 164-point templates
// (38 taps), so no PHR soft-chip FIR is required.  The 21 raw g0/g1 decisions
// are cached for the payload joint Viterbi.  Returns false on unsupported
// geometry, range violations, non-finite metrics or decode failure; the caller
// retries the complete legacy stream once.  Timings are always reported when
// the corresponding work was performed.
bool decode_phr_field(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::DemodConfig& profile,
                         const TimingResult& timing,
                         const CirResult& cir,
                         const std::vector<float>& prefix_soft_chips,
                         const NsSfdResult& ns_sfd,
                         PhrResult& out,
                         DemodWorkspace& workspace,
                         uint64_t& template_us,
                         uint64_t& correlate_us,
                         uint64_t& decode_us,
                         uint64_t& decode_ns,
                         size_t& symbols_out,
                         double cfo_w_rad = 0.0,
                         const WorkSampleProvider* provider = nullptr);

} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later

namespace openuwb::hrp::rx {
// ---------------------------------------------------------------------------
// Stage 7 — payload BPM-BPSK + RS + FCS (R4).
// Mirrors helperUWBPayloadDecode + lrwpan.internal.hrpRS + ieee802154CRC16:
//   * payload field at 6.81 Mbps (8 chips/burst, 64 chips/symbol), scrambler
//     LFSR offset = 21 PHR symbols * 64 = 1344.
//   * joint rate-1/2 CL-3 Viterbi decode of [PHR | payload] codewords, then
//     slice out the RS-coded stream (drop the first 19 PHR bits + 2 tails).
//   * RS(63,55) decode (detail::rs_decode_stream) -> PSDU bits.
//   * pack bits to bytes LSB-first, compute IEEE 802.15.4 CRC-16 FCS.
// Golden: 127 payload bytes, fcs_pass=1, received==calculated==0x584b.
// ---------------------------------------------------------------------------

// Build (or reuse) the BPRF payload spreading stream for the fused kernel.
// The PN sequence depends only on the code index and the decoded symbol count,
// so it is cached across packets; the channel template is still rebuilt for
// every packet and counted separately.
bool prepare_payload_pn_sequence(DemodWorkspace& workspace,
                              size_t code_index,
                              size_t symbols);

// Experimental fused payload metrics + FEC/FCS decode.  Reuses the PHR
// decisions and the CIR/phase frozen by the prefix pass.  When `phr_g0`/
// `phr_g1` are supplied by the fused PHR stage, the joint Viterbi consumes
// those raw 21 decisions directly and the prefix does not need PHR soft chips;
// otherwise it re-runs bprf_demod() from the legacy prefix.  The optional
// `phr_llr0`/`phr_llr1` pair carries the same 21 PHR symbols as soft LLRs and
// is only consumed by the in-place soft retry (attempt 2).  Returns false on
// any unsupported configuration, range/short-window violation, fused-decode
// failure or FCS failure; the caller then retries the complete legacy stream
// once.
// `template_us`, `correlate_us` and `decode_us` are populated even when a later
// stage fails so the attempted work is not hidden.
bool decode_payload_field(const std::complex<float>* rx,
                             size_t n,
                             const openuwb::hrp::rx::DemodConfig& profile,
                             const TimingResult& timing,
                             const CirResult& cir,
                             const std::vector<float>& prefix_soft_chips,
                             const NsSfdResult& ns_sfd,
                             const PhrResult& phr,
                             PayloadResult& out,
                             DemodWorkspace& workspace,
                             uint64_t& template_us,
                             uint64_t& correlate_us,
                             uint64_t& decode_us,
                             uint64_t& decode_ns,
                             size_t& symbols_out,
                             const std::vector<int8_t>* phr_g0 = nullptr,
                             const std::vector<int8_t>* phr_g1 = nullptr,
                             PayloadSubTimers* sub = nullptr,
                             const std::vector<float>* phr_llr0 = nullptr,
                             const std::vector<float>* phr_llr1 = nullptr,
                             double cfo_w_rad = 0.0,
                             const WorkSampleProvider* provider = nullptr);

} // namespace openuwb::hrp::rx
