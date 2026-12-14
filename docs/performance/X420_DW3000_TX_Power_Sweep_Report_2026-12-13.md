# X420 Real-Time Demodulation of DW3000 Across TX Power Attenuation Levels

- **Date**: 2026-12-13
- **Dataset Directory**: `/media/junqima/data2/openUWB_experiments/2026-12-13_x420_dw3000_attn_sweep_2p3m`
- **Raw Artifacts**: `README.md`, `RESULTS.md`, `summary.csv`, `attenuation_calibration.csv` in the dataset directory above.

## 1. Experiment Setup & Methodology

- **Topology**: Qorvo DW3000 placed directly in front of the USRP X420 at a line-of-sight distance of **2.3 m**.
- **Transmitter (DW3000)**: Channel 5 (`6489.6 MHz`), Preamble Code `10`, Preamble length `256` symbols, SFD `4z`, PHR/Payload rate `6.8 Mbps`, Payload length `128 bytes`, packet period `2 ms` (~2500 expected packets per 5 s run).
- **Receiver (USRP X420, fixed across all runs)**: `ch1` / `RX1`, center frequency `6489.6 MHz`, RX gain `38 dB`, analog bandwidth `1000 MHz`, native sample rate `1250 MS/s`; running `openuwb_rx` with `--taps wide --tone off --period-ms 2 --workers 2 --seconds 5`.
- **Per-Point Captures**:
  1. **5 s real-time demodulation** (`openuwb_rx`): logged to `live_rx.log` (`LOCK_STATS`, `RX_TRANSPORT`, `TIMED_LIVE`, `FINAL`, and per-batch `snr_*`).
  2. **50 ms offline SC16 IQ** (`openuwb_capture --settle-ms 2 --ms 50 --no-detect`): `iq_50ms.sc16`, exact `250,000,000 B` (`62,500,000` samples).
  3. **1 s offline IQ at critical points** (`run_capture_1s.sh`): captured for target 26, 27, and 28 dB (`att{26,27,28}dB_iq1s/iq_1000ms.sc16`), exact `5,000,000,000 B` (`1,250,000,000` samples) each, all with `overflows=0`.
- **TX Power Sweep**: Manually swept DW3000 TX power spectral density from **−31 dBm/MHz** (0 dB attenuation) down to **−61 dBm/MHz** (30 dB attenuation) in 3 dB coarse steps (11 points), plus 1 dB fine steps around the sensitivity cliff (22, 23, 25, 26, and 28 dB; 16 active points total). LUT actual attenuation deviation across all burned codes is $|\text{dev}| \le 0.4\text{ dB}$ ($\le 0.3\text{ dB}$ in the 21–28 dB region).
- **SNR Metric Definition**: `snr_mean` in the tables below is reported by `openuwb_rx` (`FINAL` line) as the working-domain per-packet SNR estimate averaged over **FCS+CRC-passing packets only** (not an independent in-band SNR). Low-success points suffer from survivor bias; points with zero passing packets report `nan`.

## 2. Attenuation Sweep Results

> Note: Across 0–22 dB, `completed=2486~2489` and `fcs_ok = completed - 1`; the single-packet difference is `INCOMPLETE_WINDOW=1` at the end of the 5 s capture, with `decode_failed=0` (**100%** full-frame demodulation rate).

| Nominal TX PSD | Target / LUT Attenuation | `lock_fcs` | `detected` (`completed`) | `fcs_ok` | FCS Rate (of detected) | FCS Rate (of ~2500) | Measured `snr_mean` (dB) | `decode_failed` | `lock_entries` / `reacquire` | Final State | Notes |
|---:|---:|:---:|---:|---:|---:|---:|---:|---:|---:|:---:|---|
| −31 dBm/MHz | 0 dB (0.0 dB) | `on` | 2488 | 2487 | 100.0% | 99.5% | +8.7 | 0 | 1 / 0 | `locked` | 1 trailing incomplete window |
| −34 dBm/MHz | 3 dB (3.1 dB) | `on` | 2488 | 2487 | 100.0% | 99.5% | +5.7 | 0 | 1 / 0 | `locked` | Same as above |
| −37 dBm/MHz | 6 dB (6.1 dB) | `on` | 2487 | 2486 | 100.0% | 99.4% | +3.2 | 0 | 1 / 0 | `locked` | Same as above |
| −40 dBm/MHz | 9 dB (9.0 dB) | `on` | 2488 | 2487 | 100.0% | 99.5% | −1.0 | 0 | 1 / 0 | `locked` | Superseded first attempt kept in `att09dB_first_attempt_superseded/` |
| −43 dBm/MHz | 12 dB (12.1 dB) | `on` | 2488 | 2487 | 100.0% | 99.5% | −4.4 | 0 | 1 / 0 | `locked` | |
| −46 dBm/MHz | 15 dB (15.0 dB) | `on` | 2460 | 2459 | 100.0% | 98.4% | −6.7 | 0 | 2 / 0 | `locked` | 3 initial `gaps` then re-locked; zero failures after lock |
| −49 dBm/MHz | 18 dB (18.2 dB) | `on` | 2489 | 2488 | 100.0% | 99.5% | −11.1 | 0 | 1 / 0 | `locked` | Higher per-packet estimator variance (batch min down to −35 dB) |
| −52 dBm/MHz | 21 dB (21.3 dB) | `on` | 2489 | 2488 | 100.0% | 99.5% | −14.4 | 0 | 1 / 0 | `locked` | |
| −53 dBm/MHz | 22 dB (22.0 dB) | `on` | 2486 | 2485 | 100.0% | 99.4% | −14.3 | 0 | 1 / 0 | `locked` | **Last 100% full-frame demodulation point** |
| −54 dBm/MHz | 23 dB (23.3 dB) | `on` | 2488 | 2479 | 99.6% | 99.2% | −16.1 | 8 | 1 / 0 | `locked` | **First real decode failures** (`identity_rejects=8`) |
| −55 dBm/MHz | 24 dB (24.3 dB) | `on` | 2488 | 2474 | 99.4% | 99.0% | −16.5 | 11 | 1 / 0 | `locked` | `identity_rejects=12`, `not_detected=1` |
| −56 dBm/MHz | 25 dB (24.8 dB) | `on` | 2488 | 2400 | 96.5% | 96.0% | −17.1 | 86 | 1 / 0 | `locked` | Lock maintained (`reacquire=0`); failures rise to 86 |
| −57 dBm/MHz | 26 dB (26.1 dB) | `off` | 1997 | 374 | 18.7% | 15.0% | −18.8 (biased) | 830 | 3 / 9 | `verify` | `gaps=3`, `not_detected=124`; see `--lock-fcs on` comparison below |
| −58 dBm/MHz | 27 dB (27.2 dB) | `off` | 2464 | 466 | 18.9% | 18.6% | −18.6 (biased) | 997 | 2 / 1 | `locked` | `not_detected=108`; see `--lock-fcs on` comparison below |
| −59 dBm/MHz | 28 dB (27.7 dB) | `off` | 632 | 0 | 0.0% | 0.0% | `nan` | 409 | 3 / 41 | `reacquire` | Tested in `off` mode only; grid lock also collapses (`not_detected=97`) |
| −61 dBm/MHz | 30 dB (30.4 dB) | `on` | 89 | 0 | 0.0% | 0.0% | `nan` | 39 | 0 / 0 | `acquire` | Never entered lock (`not_detected=46`) |

### `--lock-fcs on` (Default) vs. `--lock-fcs off` at the Critical Cliff

At 26 dB (actual 26.1 dB) and 27 dB (actual 27.2 dB), `--lock-fcs on` vs. `--lock-fcs off` were compared directly (`on` runs preserved in `att26dB_lockfcson_superseded/` and `att27dB_lockfcson_superseded/`):

| Point (LUT Actual) | Mode | `detected` (`completed`) | `fcs_ok` | FCS Rate (of detected) | FCS Rate (of ~2500) | `reacquire` | `decode_failed` | Final State |
|---|---|---:|---:|---:|---:|---:|---:|---|
| 26 dB (26.1 dB) | `--lock-fcs on` | 732 | 124 | 16.9% | 5.0% | 34 | 552 | `reacquire` |
| 26 dB (26.1 dB) | `--lock-fcs off` | 1997 | 374 | 18.7% | 15.0% | 9 | 830 | `verify` |
| 27 dB (27.2 dB) | `--lock-fcs on` | 666 | 77 | 11.6% | 3.1% | 29 | 545 | `verify` |
| 27 dB (27.2 dB) | `--lock-fcs off` | 2464 | 466 | 18.9% | 18.6% | 1 | 997 | `locked` |

## 3. Key Findings & Failure Mechanism Separation

1. **Full-Frame Demodulation Threshold (1 dB Resolution)**:
   - **100% success ceiling**: Zero decode failures (`decode_failed=0`) up to **22.0 dB actual attenuation** (nominal **−53 dBm/MHz**).
   - **Degradation onset**: First failures appear at **23.3 dB actual** (nominal **−54 dBm/MHz**, 99.6% FCS rate, 8 failures), while **24.8 dB actual** (nominal **−56 dBm/MHz**) still holds lock cleanly with **96.5%** FCS success.
2. **Two Distinct Failure Mechanisms (Lock Avalanche vs. Physical Demodulation Cliff)**:
   - **Lock avalanche (24.8 → 26.1 dB actual)**: With default `--lock-fcs on`, consecutive FCS failures at 26.1 dB trigger repeated lock drops and reacquisition (`reacquire=34`), collapsing submitted candidates to 732. Switching to `--lock-fcs off` (grid-residual tracking) restores candidate tracking to 1997 (26.1 dB) and 2464 (27.2 dB), but per-candidate physical demodulation remains **18.7% / 18.9%** (`decode_failed` = 830 / 997), showing `--lock-fcs off` recovers timing lock rather than payload SNR margin.
   - **Physical demodulation cliff (27.2 → 27.7 dB actual)**: Increasing actual attenuation by only 0.5 dB from 27.2 to 27.7 dB drops `--lock-fcs off` success from 18.9% to **0/632** and breaks grid lock (`reacquire=41`). Conversely, the 1.1 dB step from 26.1 to 27.2 dB yields flat per-candidate success (18.7% vs. 18.9%), which cannot be explained by LUT calibration error ($\le 0.3\text{ dB}$) and requires per-packet offline IQ power analysis to distinguish multipath vs. estimator effects.
3. **Minimum Working-Domain SNR**:
   - In the deep low-SNR regime, the online `snr_mean` estimator saturates/biases (moving only from −14.4 to −14.3 dB between 21.3 and 22.0 dB, and exhibiting survivor bias at 26–27 dB).
   - In working-domain terms, minimum reliable demodulation SNR is on the order of **−14 dB to −17 dB** (spanning 100% at −14.3 dB / 22.0 dB to 96.5% at −17.1 dB / 24.8 dB).
4. **Transport & Hardware Stability**:
   - All 16 5 s live runs, 50 ms IQ captures, and 1 s IQ captures recorded `raw_drop_samples=0`, `source_errors=0`, `capture_overflows=0`, `rx_overflow=0`, and `late_commands=0` (with only 3 initial/mid-run `gaps` each at 15 dB and 26 dB).

## 4. Follow-Up Offline Analysis

- `tools/rx/measure_rx_snr.py` hardcodes `737.28 MS/s` and cannot be applied directly to these `1250 MS/s` captures. Computing independent in-band SNR and per-packet power on the `22/23/25/26/27/28 dB` IQ captures (including `att{26,27,28}dB_iq1s/iq_1000ms.sc16`) requires adapting the sample rate/band or resampling first (note: wideband mean power `~1.083e-2` is dominated by the RX noise floor due to low packet duty cycle).
