// Offline DW3000 SC16 windows at 737.28 or 1250 MS/s -> full C++ demod.
// No UHD device, GNU Radio scheduler, or CFO skip workaround.
#include <openuwb/phy/hrp/rx/demodulator.h>
#include "sync/sfd_locator.h"
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/resample_window.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <fstream>
#include <memory>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace openuwb;

template <class T> std::vector<T> load(const std::string& path)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) throw std::runtime_error("Cannot open " + path);
    const auto bytes = f.tellg();
    if (bytes <= 0 || static_cast<size_t>(bytes) % sizeof(T))
        throw std::runtime_error("Invalid data length: " + path);
    std::vector<T> v(static_cast<size_t>(bytes) / sizeof(T));
    f.seekg(0);
    if (!f.read(reinterpret_cast<char*>(v.data()), bytes))
        throw std::runtime_error("Cannot read " + path);
    return v;
}

int main(int argc, char** argv)
try {
    const bool x420 = argc > 1 && std::string(argv[1]) == "--native-rate";
    if (x420) {
        if (argc < 3 || std::string(argv[2]) != "1250000000")
            throw std::runtime_error("--native-rate expects 1250000000 for offline X420 RX");
        argv += 2;
        argc -= 2;
    }
    const bool par_experiment = argc == 11;
    if (argc != 9 && !par_experiment) {
        std::cerr << "Usage: uwb_dw3000_decode [--native-rate 1250000000] IQ STARTS TEMPLATE TAPS PREAMBLE SFD PRE_GUARD WINDOW"
                     " [off|sync|sfd|both|guarded|window3|window3-sfd acquire|locked|sfd-probe]\n";
        std::cerr << "For 1250 MS/s, TAPS is eq16 (use - for default) or wide.\n";
        return 2;
    }
    const auto tmpl = load<std::complex<float>>(argv[3]);
    std::ifstream iq(argv[1], std::ios::binary), starts(argv[2]);
    if (!iq || !starts) throw std::runtime_error("Cannot open IQ or starts file");
    openuwb::hrp::rx::DemodConfig p;
    p.frame.code_index = 10;
    p.frame.sync_repetitions = std::stoul(argv[5]);
    p.cir.repetitions = p.frame.sync_repetitions > p.cir.skip_initial_repetitions
        ? p.frame.sync_repetitions - p.cir.skip_initial_repetitions : p.frame.sync_repetitions;
    p.frame.sfd_mode = argv[6];
    p.cir.soft_chip_mode = openuwb::hrp::rx::CirSoftChipMode::Full;
    bool sfd_probe = false;
    if (par_experiment) {
        const std::string par = argv[9];
        const std::string strategy = argv[10];
        if ((par != "off" && par != "sync" && par != "sfd" &&
             par != "both" && par != "guarded" && par != "window3" && par != "window3-sfd") ||
            (strategy != "acquire" && strategy != "locked" && strategy != "sfd-probe"))
            throw std::runtime_error("Invalid PAR mode or synchronization strategy");
        // Use the same detection and decode settings as the live replay.
        (void)par;
        sfd_probe = strategy == "sfd-probe";
        if (strategy == "locked") {
            p.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
            p.timing.search_margin = 0;
            p.timing.max_backtrack_symbols = 0;
        } else {
            p.timing.search_margin = 131072;
            p.timing.max_backtrack_symbols = 128;
        }
    }
    const int64_t pre = std::stoll(argv[7]);
    const size_t n = std::stoull(argv[8]);
    if (pre < 0 || n == 0 || n > 10000000 || p.frame.sync_repetitions == 0)
        throw std::runtime_error("Invalid window or preamble size");
    std::unique_ptr<runtime::rx::RxBurstProcessor> processor;
    std::unique_ptr<dsp::RationalResampler65_48Core> legacy;
    std::vector<std::complex<float>> y;
    double delay = 0;
    if (x420) {
        if (sfd_probe)
            throw std::runtime_error("1250 MS/s supports full-window decode, use acquire or locked");
        const std::string profile = argv[4];
        const auto paths = runtime::try_resolve_rx_resampler_1250_taps(
            profile == "-" ? "eq16" : profile);
        if (!paths)
            throw std::runtime_error(paths.error().message);
        processor = std::make_unique<runtime::rx::RxBurstProcessor>(
            load<float>(paths.value().stage1), load<float>(paths.value().stage2), tmpl, n);
    } else {
        const auto taps = load<float>(argv[4]);
        legacy = std::make_unique<dsp::RationalResampler65_48Core>(taps);
        legacy->set_fixed_phase_schedule(true);
        y.resize(legacy->expected_output_length(n));
        delay = 0.5 * (static_cast<double>(taps.size()) - 1);
    }
    std::vector<std::complex<int16_t>> x(n);
    openuwb::hrp::rx::DemodScratch scratch;
    int64_t seed;
    size_t id = 0;
    while (starts >> seed) {
        const int64_t a = seed - pre;
        if (a < 0) {
            std::cout << "{\"id\":" << id++ << ",\"seed\":" << seed
                      << ",\"input_error\":\"window_before_file\"}" << std::endl;
            continue;
        }
        iq.clear();
        iq.seekg(a * 4);
        if (!iq.read(reinterpret_cast<char*>(x.data()), n * 4)) {
            std::cout << "{\"id\":" << id++ << ",\"seed\":" << seed
                      << ",\"input_error\":\"incomplete_window\"}" << std::endl;
            continue;
        }
        const size_t made = legacy
            ? dsp::resample_sc16_window(*legacy, x.data(), n, 1.f / 32768, y) : 0;
        const int64_t work_seed = std::llround(processor
            ? processor->work_from_native(pre) : pre * 65.0 / 48.0);
        if (sfd_probe) {
            // Inject a timing hypothesis to measure SFD false alarms explicitly.
            openuwb::hrp::rx::TimingResult timing;
            timing.preamble_start_sample = std::llround((65.0 * pre + delay) / 48.0);
            timing.detected_peaks = 1;
            timing.measured_period = openuwb::hrp::kHrpSamplesPerSymbol;
            openuwb::hrp::rx::SfdResult sfd;
            openuwb::hrp::rx::locate_sfd(y.data(), made, p, timing,
                                  openuwb::hrp::GetSfdSequence(p.frame.sfd_mode.c_str()), tmpl, sfd, scratch);
            std::cout << "{\"id\":" << id++ << ",\"seed\":" << seed
                      << ",\"sfd_ok\":" << sfd.ok
                      << ",\"sfd_start\":" << sfd.sfd_start_sample
                      << ",\"sfd_metric\":" << sfd.metric << "}\n";
            continue;
        }
        runtime::rx::PacketRequest request;
        request.id = id;
        request.seed = seed;
        request.window_start = a;
        request.predicted_rel_work = work_seed;
        const auto r = processor
            ? processor->process(request, x.data(), n, p, false).decoded
            : hrp::rx::demodulate_burst(y.data(), made, p, id, work_seed, 0, tmpl, scratch);
        std::cout << std::setprecision(12)
                  << "{\"id\":" << id++ << ",\"seed\":" << seed
                  << ",\"status\":" << int(r.status)
                  << ",\"timing_ok\":" << r.timing.ok
                  << ",\"timing_metric\":" << r.timing.metric
                  << ",\"peaks\":" << r.timing.detected_peaks
                  << ",\"peaks_folded\":" << r.timing.sync_peaks_folded
                  << ",\"cir_grid_repetitions\":" << r.timing.cir_grid_repetitions
                  << ",\"cfo_hz\":" << r.cfo.cfo_hz
                  << ",\"cfo_points\":" << r.cfo.peaks_used
                  << ",\"sfd_ok\":" << r.sfd.ok
                  << ",\"phr_ok\":" << r.phr.ok
                  << ",\"length\":" << r.phr.psdu_length
                  << ",\"fcs\":" << r.payload.fcs_pass
                  << ",\"demod_us\":" << r.stage_total_us;
        if (par_experiment)
            std::cout << ",\"preamble_start\":" << r.timing.preamble_start_sample
                      << ",\"sfd_start\":" << r.sfd.sfd_start_sample
                      << ",\"timing_us\":" << r.stage_timing_us
                      << ",\"sfd_us\":" << r.stage_sfd_us
                      << ",\"sfd_metric\":" << r.sfd.metric;
        std::cout << ",\"hex\":\"";
        for (const auto b : r.payload.bytes)
            std::cout << std::hex << std::setw(2) << std::setfill('0') << int(b);
        std::cout << std::dec << "\"}" << std::endl;
    }
    if (!starts.eof()) throw std::runtime_error("Starts file must contain integer sample positions");
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 2;
}
