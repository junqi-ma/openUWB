/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once
// Native libraries are static. Keep symbol visibility explicit on ELF/Mach-O.
#if defined(_MSC_VER) || defined(__CYGWIN__)
#    define UWB_API
#elif defined(__GNUC__) || defined(__clang__)
#    define UWB_API __attribute__((visibility("default")))
#else
#    define UWB_API
#endif

