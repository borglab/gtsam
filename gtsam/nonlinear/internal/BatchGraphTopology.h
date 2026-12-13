/* GTSAM Copyright 2026, Georgia Tech Research Corporation. See LICENSE. */
#pragma once

#include <gtsam/linear/KeyInfo.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <stdexcept>
#include <string>

namespace gtsam::internal {

/// Structural metadata for one nonlinear factor slot. Activity is numerical.
struct BatchFactorShape {
  bool present;
  size_t keys;
  size_t rows;
  bool sendable;
};

/// A batch needs a declared dimension even for factors inactive at a solution.
inline size_t batchResidualDimension(const NonlinearFactor& factor,
                                     size_t slot) {
  try {
    return factor.dim();
  } catch (const std::runtime_error& e) {
    throw std::invalid_argument(
        "factor[" + std::to_string(slot) +
        "]: cannot determine residual dimension: " + e.what());
  }
}

/// Compare metadata using the reference's ordered keys or sparse write plan.
template <typename KeyAt>
void validateBatchFactor(size_t slot, const NonlinearFactor* actual,
                         const BatchFactorShape& expected, KeyAt keyAt) {
  auto mismatch = [slot](const std::string& detail) {
    throw std::invalid_argument("factor[" + std::to_string(slot) +
                                "]: " + detail);
  };
  if ((actual != nullptr) != expected.present) {
    mismatch(actual ? "expected empty slot, got a factor"
                    : "expected a factor, got empty slot");
  }
  if (!actual) return;
  const auto& keys = actual->keys();
  if (keys.size() != expected.keys) {
    mismatch("expected " + std::to_string(expected.keys) + " keys, got " +
             std::to_string(keys.size()));
  }
  for (size_t k = 0; k < keys.size(); ++k) {
    if (keys[k] != keyAt(k)) {
      mismatch("key[" + std::to_string(k) + "]: expected " +
               DefaultKeyFormatter(keyAt(k)) + ", got " +
               DefaultKeyFormatter(keys[k]));
    }
  }
  const size_t rows = batchResidualDimension(*actual, slot);
  if (rows != expected.rows) {
    mismatch("expected " + std::to_string(expected.rows) +
             " residual rows, got " + std::to_string(rows));
  }
  if (actual->sendable() != expected.sendable) {
    mismatch(expected.sendable
                 ? "expected sendable factor, got caller-thread factor"
                 : "expected caller-thread factor, got sendable factor");
  }
}

/// Compare keys and tangent dimensions in a single ordered pass.
inline void validateBatchValues(const KeyInfo& columns, const Values& values) {
  auto column = columns.begin();
  for (const auto entry : values) {
    if (column == columns.end()) {
      throw std::invalid_argument("unexpected key " +
                                  DefaultKeyFormatter(entry.key));
    }
    if (entry.key != column->first) {
      throw std::invalid_argument("expected key " +
                                  DefaultKeyFormatter(column->first) +
                                  ", got " + DefaultKeyFormatter(entry.key));
    }
    const size_t dim = entry.value.dim();
    if (dim != column->second.dim) {
      throw std::invalid_argument(
          "key " + DefaultKeyFormatter(entry.key) + ": expected dimension " +
          std::to_string(column->second.dim) + ", got " + std::to_string(dim));
    }
    ++column;
  }
  if (column != columns.end()) {
    throw std::invalid_argument("missing key " +
                                DefaultKeyFormatter(column->first));
  }
}

/// Check slot count before indexing a graph with the reference layout.
inline void validateBatchFactorCount(size_t expected, size_t actual) {
  if (actual != expected) {
    throw std::invalid_argument("expected " + std::to_string(expected) +
                                " factor slots, got " + std::to_string(actual));
  }
}

}  // namespace gtsam::internal
