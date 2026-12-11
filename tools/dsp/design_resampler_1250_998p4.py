#!/usr/bin/env python3
"""Design and measure the quantized X420 offline RX resampling filters."""
import hashlib
from itertools import product
import json
from pathlib import Path

import numpy as np
import scipy
from scipy.signal import firwin, freqz, remez, upfirdn


ROOT = Path(__file__).resolve().parents[2]
ASSETS = ROOT / "data/resampler_1250_998p4"


def quantize(taps, interp):
    taps = (taps + taps[::-1]) / 2
    return np.asarray(taps * (interp / taps.sum()), dtype="<f4")


def db(value):
    return 20 * np.log10(np.maximum(np.abs(value), 1e-15))


def response(taps, interp, fs):
    f = np.linspace(0, fs / 2, 131073)
    g = np.fft.rfft(taps.astype(float), n=262144)
    extra = np.array([250, 320, 425, 750])
    f = np.r_[f, extra]
    g = np.r_[g, freqz(taps.astype(float), worN=extra, fs=fs)[1]]
    order = np.argsort(f)
    return f[order], db(g[order] / interp)


def edge(f, g):
    crossing = np.flatnonzero(g <= -3)
    return float(f[crossing[0]]) if len(crossing) else float(f[-1])


def stage1(profile):
    for h in range(6, 25):
        image_weights = (10, 20, 40, 80, 160)
        if profile == "wide":
            candidates = (([0, 250, 750, 2500], [1, 0], [1, w]) for w in image_weights)
        else:
            candidates = (([0, 250, 425, stop, 750, 2500], [1, 0, 0], [1, oob, image])
                          for stop, oob, image in product((475, 550, 625, 700),
                                                         (0.15, 0.2, 0.4, 0.8, 1.5),
                                                         image_weights))
        for bands, desired, weights in candidates:
            try:
                taps = quantize(remez(4 * h - 1, bands, desired, weight=weights, fs=5000), 4)
            except ValueError:
                continue
            f, g = response(taps, 4, 5000)
            if np.ptp(g[f <= 250]) > 0.10 or np.max(g[f >= 750]) > -70:
                continue
            if profile == "eq16" and (edge(f, g) < 320 or np.max(g[(f >= 425) & (f < 750)]) > -35):
                continue
            yield taps, {"bands_mhz": bands, "weights": weights}


def stage2():
    # At 500 MHz, the shorter kernel leaves too much of the image at
    # f - 1000 MHz for transition-band tones near 365 MHz.
    cutoff = 485
    for h in range(6, 17):
        for beta in (6.5, 6.8, 7.0, 7.2, 7.5, 8.0):
            taps = quantize(firwin(624 * h - 1, cutoff, fs=624000, window=("kaiser", beta)), 624)
            f, g = response(taps, 624, 624000)
            if np.ptp(g[f <= 250]) <= 0.05 and np.max(g[f >= 750]) <= -70:
                return taps, {"cutoff_mhz": cutoff, "kaiser_beta": beta}
    raise RuntimeError("No feasible stage 2 filter")


def check_reference(taps, interp, decim):
    rng = np.random.default_rng(1250)
    x = rng.normal(size=149) + 1j * rng.normal(size=149)
    expected = upfirdn(taps.astype(float), x, interp, decim)
    result = []
    for m in range(len(expected)):
        index, phase = divmod(m * decim, interp)
        result.append(sum(float(t) * x[index - k]
                          for k, t in enumerate(taps[phase::interp])
                          if 0 <= index - k < len(x)))
    np.testing.assert_allclose(result, expected, atol=1e-12, rtol=0)


def sweep(stages, native_rate):
    # Over one period of the phase schedule, remove the input carrier.
    # The FFT bins are then exactly the possible modulation sidebands.
    period = 2496 if len(stages) == 2 else 65
    n = 3125 if len(stages) == 2 else 48
    warmup = 2
    work_rate = 998.4
    out_index = np.arange(warmup * period, (warmup + 1) * period)
    native_index = np.arange((warmup + 2) * n)
    offsets = np.fft.fftfreq(period, d=1 / work_rate)
    extras = [v for v in (-625, -499.2, -425, -250, 250, 425, 499.2, 625)
              if abs(v) <= native_rate / 2]
    frequencies = np.unique(np.r_[np.arange(np.ceil(-native_rate / 2), native_rate / 2),
                                  -native_rate / 2, native_rate / 2, extras])
    target = []
    inband_spur = outband_spur = -300.0
    inband_carrier_spur = outband_carrier_spur = -300.0
    for f in frequencies:
        signal = np.exp(2j * np.pi * (f / native_rate) * native_index)
        for taps, l, m in stages:
            signal = upfirdn(taps.astype(float), signal, l, m)
        spectrum = db(np.fft.fft(signal[out_index] *
                      np.exp(-2j * np.pi * (f / work_rate) * out_index)) / period)
        folded = np.abs((f + offsets + work_rate / 2) % work_rate - work_rate / 2)
        target.append(spectrum[0])
        if abs(f) <= work_rate / 2:
            spectrum[0] = -300
        inband_peak = float(np.max(spectrum[folded <= 250]))
        outband_peak = float(np.max(spectrum[folded > 250]))
        inband_spur = max(inband_spur, inband_peak)
        outband_spur = max(outband_spur, outband_peak)
        if abs(f) <= 250:
            inband_carrier_spur = max(inband_carrier_spur, inband_peak - target[-1])
            outband_carrier_spur = max(outband_carrier_spur, outband_peak - target[-1])
    target = np.array(target)
    f = np.abs(frequencies)
    oob = (f >= 425) & (f <= work_rate / 2)
    return {
        "passband_ripple_db": float(np.ptp(target[f <= 250])),
        "target_oob_db": float(np.max(target[oob])) if np.any(oob) else None,
        "inband_spur_db_relative_input": inband_spur,
        "outband_spur_db_relative_input": outband_spur,
        "inband_spur_dbc_for_passband_tones": inband_carrier_spur,
        "outband_spur_dbc_for_passband_tones": outband_carrier_spur,
        "minus3_mhz": edge(frequencies[frequencies >= 0], target[frequencies >= 0]),
    }


def main():
    second, params = stage2()
    check_reference(second, 624, 625)
    selected = {}
    for profile in ("eq16", "wide"):
        for first, design in stage1(profile):
            metrics = sweep([(first, 4, 5), (second, 624, 625)], 1250)
            if (metrics["passband_ripple_db"] > 0.15 or
                    metrics["inband_spur_db_relative_input"] > -70 or
                    metrics["inband_spur_dbc_for_passband_tones"] > -70):
                continue
            if profile == "eq16" and (metrics["target_oob_db"] > -35 or
                                     metrics["outband_spur_db_relative_input"] > -35 or
                                     metrics["outband_spur_dbc_for_passband_tones"] > -35 or
                                     metrics["minus3_mhz"] < 320):
                continue
            check_reference(first, 4, 5)
            selected[profile] = (first, design, metrics)
            break
        else:
            raise RuntimeError(f"No feasible cascade for {profile}")

    manifest = {
        "command": "python3 tools/dsp/design_resampler_1250_998p4.py",
        "numpy": np.__version__, "scipy": scipy.__version__,
        "sweep_reference": "dB relative to unit-amplitude input tone, including folded main line outside output Nyquist",
        "profiles": {profile: entry[2] for profile, entry in selected.items()},
        "reference_65_48": sweep([(np.fromfile(ROOT / "data/resampler_65_48/taps_realtime_eq16.txt",
                                              dtype="<f4"), 65, 48)], 737.28),
        "files": {},
    }
    entries = [(f"stage1_4_5_{profile}.f32", entry[0], 4, entry[1])
               for profile, entry in selected.items()]
    entries.append(("stage2_624_625.f32", second, 624, params))
    ASSETS.mkdir(parents=True, exist_ok=True)
    for name, taps, interp, design in entries:
        assert np.array_equal(taps, taps[::-1])
        assert abs(taps.sum(dtype=float) / interp - 1) <= 1e-6
        data = taps.tobytes()
        (ASSETS / name).write_bytes(data)
        manifest["files"][name] = {"L": interp, "H": (len(taps) + 1) // interp,
                                   "T": len(taps), "design": design,
                                   "sha256": hashlib.sha256(data).hexdigest()}
    serialized = json.dumps(manifest, indent=2, allow_nan=False)
    (ASSETS / "manifest.json").write_text(serialized + "\n")
    print(serialized)


if __name__ == "__main__":
    main()
