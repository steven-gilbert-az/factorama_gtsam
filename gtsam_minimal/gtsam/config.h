/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    config.h
 * @brief   Build settings for the minimal GTSAM subset shipped with Factorama.
 *
 * Upstream GTSAM generates this file from config.h.in at CMake configure time.
 * Here it is written by hand and deliberately frozen: the minimal subset exists
 * to build the nonlinear optimizers with no Boost and no optional dependencies,
 * so the settings below are not meant to be reconfigured.
 *
 * Every macro upstream defines for a module that this subset does not ship
 * (geometry, navigation, discrete, hybrid, sfm, slam) is intentionally absent
 * rather than defined-and-unused. If a retained file turns out to need one, add
 * it back individually with a comment saying which file forced it.
 */

#pragma once

// Library version. Mirrors the upstream release this subset was taken from.
#define GTSAM_VERSION_MAJOR 4
#define GTSAM_VERSION_MINOR 3
#define GTSAM_VERSION_PATCH 0
#define GTSAM_VERSION_NUMERIC 40300
#define GTSAM_VERSION_STRING "4.3a2"

// --- Boost ------------------------------------------------------------------
// The entire point of this subset. 0 disables serialization support across
// base/, inference/, linear/, nonlinear/ and symbolic/; 0 swaps timing.h onto
// <chrono> and turns the GTSAM_CONCEPT_* macros into no-ops.
#define GTSAM_ENABLE_BOOST_SERIALIZATION 0
#define GTSAM_USE_BOOST_FEATURES 0

// --- Threading --------------------------------------------------------------
// No Intel TBB. Leaving GTSAM_USE_TBB undefined selects the serial code paths
// in treeTraversal, ClusterTree, VectorValues and HessianFactor.
/* #undef GTSAM_USE_TBB */
/* #undef TBB_GREATER_EQUAL_2020 */
/* #undef GTSAM_TBB_BOUNDED_MEMORY_GROWTH_FLAG */

// --- Allocator --------------------------------------------------------------
// Plain std::allocator. The other two options pull in Boost.Pool or TBB.
/* #undef GTSAM_ALLOCATOR_BOOSTPOOL */
/* #undef GTSAM_ALLOCATOR_TBB */
#define GTSAM_ALLOCATOR_STL

// --- Eigen ------------------------------------------------------------------
// Use the Eigen already installed on the system rather than a bundled copy.
// Two copies of Eigen in one program is a well-known source of hard crashes,
// and Factorama already requires Eigen 3.4.
#define GTSAM_USE_SYSTEM_EIGEN
#define GTSAM_EIGEN_VERSION_WORLD 3
#define GTSAM_EIGEN_VERSION_MAJOR 4
/* #undef GTSAM_EIGEN_VERSION_MINOR */
/* #undef GTSAM_USE_EIGEN_MKL */
/* #undef EIGEN_USE_MKL_ALL */
/* #undef GTSAM_USE_EIGEN_MKL_OPENMP */

// --- Variable ordering ------------------------------------------------------
// COLAMD is mandatory: GaussianFactorGraph's DefaultOrderingFunc is
// Ordering::Colamd, which is the path LevenbergMarquardtOptimizer takes.
// METIS-based nested dissection is opt-in upstream and is not shipped here.
/* #undef GTSAM_SUPPORT_NESTED_DISSECTION */
/* #undef GTSAM_USE_SYSTEM_METIS */

// --- Deprecated API ---------------------------------------------------------
// Leaving this undefined compiles out every API upstream deprecated in 4.3,
// which removes code this subset has no use for.
/* #undef GTSAM_ALLOW_DEPRECATED_SINCE_V43 */

// --- Not shipped ------------------------------------------------------------
// No MOSEK SDP solver (certifiable/ is not part of this subset).
/* #undef GTSAM_USE_MOSEK */
