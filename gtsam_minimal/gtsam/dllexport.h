/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file     dllexport.h
 * @brief    Symbol visibility macros for the minimal GTSAM subset.
 *
 * Upstream generates this from cmake/dllexport.h.in. The subset is built as a
 * static library, so the Windows dllimport/dllexport branches never apply and
 * the macros collapse to the plain non-shared forms.
 */

#pragma once

#ifdef _WIN32
#  define GTSAM_EXPORT
#  define GTSAM_EXTERN_EXPORT extern
#elif defined(__APPLE__)
#  define GTSAM_EXPORT __attribute__((visibility("default")))
#  define GTSAM_EXTERN_EXPORT extern
#else
#  define GTSAM_EXPORT
#  define GTSAM_EXTERN_EXPORT extern
#endif

// Keep implementation-detail symbols private to the library.
#if !defined(_WIN32) && (defined(__GNUC__) || defined(__clang__))
#  define GTSAM_LOCAL __attribute__((visibility("hidden")))
#else
#  define GTSAM_LOCAL
#endif
