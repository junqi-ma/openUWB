## Summary

Describe the motivation and scope of this PR.

## Domain(s) Affected

- [ ] `support` / `dsp` / `phy_hrp`
- [ ] `sic` / `sensing`
- [ ] `radio` / `tx_runtime` / `runtime`
- [ ] `apps` / `tests` / `tools` / `docs` / `cmake`

## Verification

- [ ] Built and tested with `ci-no-uhd` preset (`ctest --preset pr` — tier:unit+tier:integration)
- [ ] Verified `debug-scalar` or `asan` (for DSP/runtime/memory changes)
- [ ] Preserved unidirectional domain layering and did not add `-march=native`
- [ ] Verification scope clearly stated:
  - [ ] Software / offline replay / loopback only
  - [ ] Live SDR / commercial UWB hardware tested (specify setup below)

**Commands & Results:**
```sh
# Paste commands and summary output here
```
