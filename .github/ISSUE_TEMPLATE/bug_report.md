---
name: Bug report
about: Create a report to help us improve OpenUWB
title: "[Bug] "
labels: bug
assignees: ''
---

**Describe the bug**
A clear and concise description of what the bug is.

**To Reproduce**
Steps to reproduce the behavior:
1. CMake preset / flags used (e.g., `ci-no-uhd`, `release-full`, `debug-scalar`)
2. Exact command run (including `env -u LD_LIBRARY_PATH ...`)
3. Input fixture or hardware setup (if applicable)
4. Observed error output

**Expected behavior**
A clear and concise description of what you expected to happen.

**Environment**
- OS & Compiler (e.g., Ubuntu 22.04, GCC 11.4)
- CPU ISA (AVX2 / AVX-512 / other)
- UHD version & SDR hardware (or `ci-no-uhd` offline replay)
- Git commit hash (`git rev-parse --short HEAD`)
