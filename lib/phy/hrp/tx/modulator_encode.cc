/*
 * openuwb::hrp::tx implementation: the STS DRBG table and the pulse-shaping
 * lookup tables (kStsDrbgBprf, kPulse48), the RS/PHR/convolution/placement
 * helpers and all modulator entry points.  These bodies were moved out of
 * include/openuwb/phy/hrp/tx/modulator.h; the header now declares the
 * public API and structs.
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/phy/hrp/tx/modulator.h>

#include <openuwb/phy/hrp/common/frame_params.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include "openuwb/dsp/vec_ops.h"
#include "modulator_internal.h"
// Stage C1 split of modulator.cc (zero semantic change): see modulator_internal.h.
namespace openuwb {
namespace hrp { namespace tx {
namespace detail {

const int* rs_generator()
{
    // g(x) = Π_{i=1..8} (x + α^i), α=2, low-first, deg 8.
    static const std::array<int, 9> g = [] {
        std::array<int, 9> poly{};
        poly[0] = 1;
        int deg = 0;
        for (int i = 1; i <= 8; ++i) {
            const int root = hrp::codec::rs_gf_pow(2, i);
            int ng[10] = {};
            for (int j = 0; j <= deg; ++j) {
                ng[j] ^= hrp::codec::rs_gf_mul(poly[j], root);
                ng[j + 1] ^= poly[j];
            }
            ++deg;
            for (int j = 0; j <= deg; ++j)
                poly[j] = ng[j];
        }
        return poly;
    }();
    return g.data();
}

void bits_to_nsyms(const int8_t* bits, int nsym, int* syms)
{
    hrp::codec::rs_bits_to_syms(bits, nsym, syms);
}

void rs_encode_330(const int8_t* data330, int8_t* coded378)
{
    int dsym[55];
    bits_to_nsyms(data330, 55, dsym);
    const int* g = rs_generator();
    int reg[8] = {};
    for (int i = 54; i >= 0; --i) {
        const int fb = dsym[i] ^ reg[7];
        int nreg[8];
        nreg[0] = hrp::codec::rs_gf_mul(fb, g[0]);
        for (int k = 1; k < 8; ++k)
            nreg[k] = reg[k - 1] ^ hrp::codec::rs_gf_mul(fb, g[k]);
        for (int k = 0; k < 8; ++k)
            reg[k] = nreg[k];
    }
    int cw[63];
    for (int i = 0; i < 55; ++i)
        cw[i] = dsym[i];
    for (int i = 0; i < 8; ++i)
        cw[55 + i] = reg[i];
    hrp::codec::rs_syms_to_bits(cw, 63, coded378);
}

bool rs_encode_stream(const int8_t* data_bits,
                             size_t data_bits_n,
                             std::vector<int8_t>& coded)
{
    coded.clear();
    if (data_bits_n == 0)
        return true;
    const size_t num_blocks = (data_bits_n + 329) / 330;
    coded.reserve(data_bits_n + 48 * num_blocks);
    size_t off = 0;
    for (size_t b = 0; b < num_blocks; ++b) {
        const size_t this_data = std::min<size_t>(330, data_bits_n - off);
        int8_t block330[330];
        std::memset(block330, 0, sizeof(block330));
        const size_t data_start = 330 - this_data;
        for (size_t i = 0; i < this_data; ++i)
            block330[data_start + i] = static_cast<int8_t>(data_bits[off + i] & 1);
        int8_t block378[378];
        rs_encode_330(block330, block378);
        for (size_t i = 0; i < this_data; ++i)
            coded.push_back(block378[data_start + i]);
        for (size_t i = 0; i < 48; ++i)
            coded.push_back(block378[330 + i]);
        off += this_data;
    }
    return coded.size() == data_bits_n + 48 * num_blocks;
}

void convenc_cl3(const int8_t* bits, size_t n, std::vector<int8_t>& coded)
{
    int state = 0;
    coded.resize(2 * n);
    for (size_t t = 0; t < n; ++t) {
        const auto step = hrp::codec::cl3_transition(state, bits[t] & 1);
        coded[2 * t] = static_cast<int8_t>(step.g0);
        coded[2 * t + 1] = static_cast<int8_t>(step.g1);
        state = step.next_state;
    }
}

void bytes_to_lsb_bits(const uint8_t* bytes,
                              size_t n,
                              std::vector<int8_t>& bits)
{
    bits.resize(n * 8);
    for (size_t i = 0; i < n; ++i)
        for (int b = 0; b < 8; ++b)
            bits[8 * i + b] = static_cast<int8_t>((bytes[i] >> b) & 1);
}

void encode_phr19(size_t psdu_bytes,
                         size_t sync_repetitions,
                         bool ranging,
                         std::vector<int8_t>& phr19)
{
    int8_t sys13[13] = {};
    // Data rate 6.81 Mb/s = index 2, MSB-first.
    sys13[0] = 1;
    sys13[1] = 0;
    for (int i = 0; i < 7; ++i)
        sys13[2 + i] = static_cast<int8_t>((psdu_bytes >> (6 - i)) & 1);
    sys13[9] = ranging ? 1 : 0;
    sys13[10] = 0;
    // Preamble duration: 16/64/1024/4096.  Non-native SYNC lengths still
    // advertise the nearest native (64 or 1024) like MATLAB BPRF.
    size_t idx = 1; // 64
    if (sync_repetitions >= 1024)
        idx = 2;
    else if (sync_repetitions <= 16)
        idx = 0;
    sys13[11] = static_cast<int8_t>((idx >> 1) & 1);
    sys13[12] = static_cast<int8_t>(idx & 1);
    // hrp::codec::hrp_secded only accepts std::vector<int8_t>, so calling it would
    // re-introduce a per-frame heap allocation.  Inline the identical parity
    // computation here; the frozen public header keeps the codec contract.
    static const uint16_t kParity[6] = {
        0b1110110100111, // p1
        0b0000000000011, // p2
        0b0000111111100, // p3
        0b0111000111100, // p4
        0b1011011001101, // p5
        0b1101101010110, // p6
    };
    phr19.resize(19);
    for (int i = 0; i < 13; ++i)
        phr19[i] = sys13[i];
    for (int r = 0; r < 6; ++r) {
        int p = 0;
        for (int i = 0; i < 13; ++i)
            if (kParity[r] & (1u << (12 - i)))
                p ^= sys13[i];
        phr19[13 + r] = static_cast<int8_t>(p);
    }
}

bool encode_hrp_packet(const uint8_t* psdu,
                              size_t psdu_len,
                              const ModConfig& cfg,
                              ModScratch& scratch,
                              const int8_t* /*sfd*/,
                              size_t n_sfd,
                              CodedGeometry& g)
{
    g = CodedGeometry{};
    g.n_base = packet_samples_998p4(
        cfg.sync_repetitions, n_sfd, psdu_len, cfg.insert_sts);
    g.n_out = packet_samples_998p4(
        cfg.sync_repetitions, n_sfd, psdu_len, cfg.insert_sts, &cfg.pulse);
    if (g.n_base == 0 || g.n_out == 0 || g.n_out > kMaxHrpTxSamples)
        return false;

    detail::bytes_to_lsb_bits(psdu, psdu_len, scratch.psdu_bits);
    if (!detail::rs_encode_stream(scratch.psdu_bits.data(),
                                  scratch.psdu_bits.size(),
                                  scratch.rs_cw))
        return false;

    detail::encode_phr19(psdu_len, cfg.sync_repetitions, cfg.ranging,
                         scratch.phr19);
    scratch.conv_in.clear();
    scratch.conv_in.insert(scratch.conv_in.end(),
                           scratch.phr19.begin(),
                           scratch.phr19.end());
    scratch.conv_in.insert(scratch.conv_in.end(),
                           scratch.rs_cw.begin(),
                           scratch.rs_cw.end());
    scratch.conv_in.push_back(0);
    scratch.conv_in.push_back(0);
    detail::convenc_cl3(scratch.conv_in.data(), scratch.conv_in.size(),
                        scratch.coded);

    g.nsym = scratch.rs_cw.size();
    g.n_enc_sym = scratch.conv_in.size(); // 19+nsym+2
    if (g.n_enc_sym != kPhrSymbols + g.nsym)
        return false;

    g.sync_chips = cfg.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    g.sfd_chips = n_sfd * openuwb::hrp::kHrpChipsPerSymbol;
    g.sts_chips = cfg.insert_sts ? kStsChipsBprf : 0;
    g.phr_chips = kPhrSymbols * kPhrChipsPerSymbol;
    g.pay_chips = g.nsym * kPayloadChipsPerSymbol;
    g.n_chips = g.sync_chips + g.sfd_chips + g.sts_chips + g.phr_chips +
                g.pay_chips;
    if (g.n_chips * openuwb::hrp::kHrpSamplesPerChip != g.n_base)
        return false;
    if (g.n_base + pulse_tail_extra(cfg.pulse) != g.n_out)
        return false;
    g.phr_chip0 = g.sync_chips + g.sfd_chips + g.sts_chips;

    scratch.g0.resize(g.n_enc_sym);
    scratch.g1.resize(g.n_enc_sym);
    for (size_t s = 0; s < g.n_enc_sym; ++s) {
        scratch.g0[s] = scratch.coded[2 * s];
        scratch.g1[s] = scratch.coded[2 * s + 1];
    }
    return true;
}
} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
