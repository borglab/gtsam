/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * See LICENSE for the license information
 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>

#include <cmath>

using namespace gtsam;

namespace {
const auto unit = noiseModel::Unit::Create(1);

// Instrument actual calls rather than factorsRecalculated, which reports
// factors included in reelimination (not calls to linearize).
class CountingPrior : public PriorFactor<double> {
 public:
  CountingPrior(Key key, double prior, const SharedNoiseModel& model = unit)
      : PriorFactor<double>(key, prior, model) {}

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    ++calls;
    return PriorFactor<double>::linearize(values);
  }

  mutable size_t calls = 0;
};

class InspectableISAM2 : public ISAM2 {
 public:
  using ISAM2::ISAM2;
  const GaussianFactorGraph& cached() const { return linearFactors_; }
};

ISAM2UpdateParams batch(std::initializer_list<Key> keys) {
  ISAM2UpdateParams update;
  update.extraReelimKeys = FastList<Key>(keys.begin(), keys.end());
  return update;
}

// A deliberately mutable factor, modeling the documented smart-factor API.
class GrowingSum : public NoiseModelFactor {
 public:
  GrowingSum(Key key, double measurement)
      : NoiseModelFactor(unit, KeyVector{key}), measurement_(measurement) {}

  void add(Key key) { keys().push_back(key); }

  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override {
    double sum = -measurement_;
    for (size_t i = 0; i < keys().size(); ++i) {
      sum += values.at<double>(keys()[i]);
      if (H) H->at(i) = Matrix::Ones(1, 1);
    }
    return Vector1(sum);
  }

  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    ++calls;
    return NoiseModelFactor::linearize(values);
  }

  mutable size_t calls = 0;
 private:
  double measurement_;
};

class SelectivePrior : public CountingPrior {
 public:
  using CountingPrior::CountingPrior;
  bool active(const Values& values) const override {
    return values.at<double>(key()) > 0.5;
  }
};

// Build one step of the nonlinear Pose3 graph used for cache parity checks.
void addPose3TestFactors(Key k, NonlinearFactorGraph* graph, Values* values) {
  const auto model = noiseModel::Isotropic::Sigma(6, 0.1);
  const double t = static_cast<double>(k);
  const Pose3 pose(Rot3::Ypr(0.02 * t, 0.01 * t, -0.02 * t),
                   Point3(t, 0.2 * t, 0.1 * t));
  values->insert(k, pose.retract(Vector6::Constant(0.03)));
  if (k == 0) {
    graph->addPrior(k, pose, model);
  } else {
    graph->emplace_shared<BetweenFactor<Pose3>>(
        k - 1, k, Pose3(Rot3::Ypr(0.02, 0.01, -0.02), Point3(1, 0.2, 0.1)),
        model);
    if (k > 3) graph->emplace_shared<BetweenFactor<Pose3>>(0, k, pose, model);
  }
}
}  // namespace

// Reuse unchanged linear factors only when caching is enabled.
TEST(ISAM2, BatchRetainsUnchangedLinearization) {
  for (const bool useCache : {false, true}) {
    ISAM2Params params;
    params.cacheLinearizedFactors = useCache;
    params.enableRelinearization = false;
    InspectableISAM2 isam(params);
    NonlinearFactorGraph factors;
    Values initial;
    std::vector<std::shared_ptr<CountingPrior>> priors;
    for (Key k = 0; k < 4; ++k) {
      priors.push_back(
          std::make_shared<CountingPrior>(k, static_cast<double>(k)));
      factors.add(priors.back());
      initial.insert(k, static_cast<double>(k) + 0.25);
    }
    isam.update(factors, initial);
    const auto before = isam.cached()[0];
    const size_t calls = priors[0]->calls;
    const auto result = isam.update({}, {}, batch({0, 1, 2, 3}));
    EXPECT(result.batchReorderTriggered);
    EXPECT_LONGS_EQUAL(calls + (useCache ? 0 : 1), priors[0]->calls);
    EXPECT((before == isam.cached()[0]) == useCache);
    for (Key k = 0; k < 4; ++k)
      EXPECT_DOUBLES_EQUAL(static_cast<double>(k),
                           isam.calculateEstimate<double>(k), 1e-9);
  }
}

// Refresh stale factors and avoid relinearizing newly added factors twice.
TEST(ISAM2, BatchRefreshesRelinearizedAndUsesNewFactors) {
  ISAM2Params params;
  params.enableRelinearization = false;
  params.relinearizeThreshold = 0.1;
  InspectableISAM2 isam(params);
  NonlinearFactorGraph factors;
  Values initial;
  auto moving = std::make_shared<CountingPrior>(0, 1.0);
  auto stationary = std::make_shared<CountingPrior>(1, 0.01);
  factors.add(moving);
  factors.add(stationary);
  initial.insert(0, 0.0);
  initial.insert(1, 0.0);
  isam.update(factors, initial);
  isam.calculateEstimate();
  const size_t oldMoving = moving->calls, oldStationary = stationary->calls;
  auto added = std::make_shared<CountingPrior>(0, 1.5);
  NonlinearFactorGraph newFactors;
  newFactors.add(added);
  auto update = batch({0, 1});
  update.force_relinearize = true;
  const auto result = isam.update(newFactors, {}, update);
  EXPECT(result.batchReorderTriggered);
  EXPECT_LONGS_EQUAL(oldMoving + 1, moving->calls);
  EXPECT_LONGS_EQUAL(oldStationary, stationary->calls);
  EXPECT_LONGS_EQUAL(1, added->calls);
  EXPECT_DOUBLES_EQUAL(1.0, isam.getLinearizationPoint().at<double>(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(0.0, isam.getLinearizationPoint().at<double>(1), 1e-9);
  EXPECT_DOUBLES_EQUAL(1.25, isam.calculateEstimate<double>(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(0.01, isam.calculateEstimate<double>(1), 1e-9);
}

// Clear removed cache entries and linearize new factors in reused slots.
TEST(ISAM2, BatchRemovedAndReusedSlot) {
  for (bool reuse : {false, true}) {
    ISAM2Params params;
    params.enableRelinearization = false;
    params.findUnusedFactorSlots = reuse;
    InspectableISAM2 isam(params);
    NonlinearFactorGraph factors;
    Values initial;
    auto kept = std::make_shared<CountingPrior>(0, 0.);
    factors.add(kept);
    factors.addPrior(1, 0.0, unit);
    factors.addPrior(0, 1.0, unit);
    initial.insert(0, 0.0);
    initial.insert(1, 0.0);
    auto added = isam.update(factors, initial);
    const auto removedIndex = added.newFactorsIndices.at(2);
    auto remove = batch({0, 1});
    remove.removeFactorIndices = {removedIndex};
    EXPECT(isam.update({}, {}, remove).batchReorderTriggered);
    EXPECT(!isam.cached()[removedIndex]);
    const size_t calls = kept->calls;
    auto fresh = std::make_shared<CountingPrior>(0, 2.0);
    NonlinearFactorGraph newFactors;
    newFactors.add(fresh);
    auto result = isam.update(newFactors, {}, batch({0, 1}));
    EXPECT(result.batchReorderTriggered);
    EXPECT_LONGS_EQUAL(calls, kept->calls);
    EXPECT_LONGS_EQUAL(1, fresh->calls);
    EXPECT((result.newFactorsIndices.front() == removedIndex) == reuse);
    EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(0), 1e-9);
  }
}

// Refresh the cache when an existing smart factor gains a key.
TEST(ISAM2, BatchGrowingSmartFactorInvalidatesCache) {
  ISAM2Params params;
  params.enableRelinearization = false;
  InspectableISAM2 isam(params);
  NonlinearFactorGraph factors;
  Values initial;
  auto growing = std::make_shared<GrowingSum>(0, 3.0);
  factors.add(growing);
  factors.addPrior(0, 0.0, unit);
  factors.addPrior(1, 0.0, unit);
  initial.insert(0, 0.0);
  initial.insert(1, 0.0);
  auto added = isam.update(factors, initial);
  const auto index = added.newFactorsIndices.front();
  const size_t before = growing->calls;
  growing->add(1);
  auto update = batch({0, 1});
  update.newAffectedKeys = FastMap<FactorIndex, KeySet>();
  (*update.newAffectedKeys)[index].insert(1);
  auto result = isam.update({}, {}, update);
  EXPECT(result.batchReorderTriggered);
  EXPECT_LONGS_EQUAL(before + 1, growing->calls);
  EXPECT_LONGS_EQUAL(2, isam.cached()[index]->size());
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(1), 1e-9);
}

// An augmented smart factor may first be handled by an incremental update.
// Its cached linearization must remain valid in a subsequent batch reorder.
TEST(ISAM2, IncrementalSmartFactorThenBatchReorder) {
  ISAM2Params params;
  params.enableRelinearization = false;
  InspectableISAM2 isam(params);
  NonlinearFactorGraph factors;
  Values initial;
  auto growing = std::make_shared<GrowingSum>(0, 3.0);
  factors.add(growing);
  KeyVector keys;
  // Independent priors keep the augmentation below the batch threshold.
  for (Key k = 0; k < 10; ++k) {
    factors.addPrior(k, 0.0, unit);
    initial.insert(k, 0.0);
    keys.push_back(k);
  }
  const auto index = isam.update(factors, initial).newFactorsIndices.front();
  const size_t before = growing->calls;
  growing->add(1);
  ISAM2UpdateParams update;
  update.newAffectedKeys = FastMap<FactorIndex, KeySet>();
  (*update.newAffectedKeys)[index].insert(1);
  EXPECT(!isam.update({}, {}, update).batchReorderTriggered);
  EXPECT_LONGS_EQUAL(before + 1, growing->calls);
  EXPECT(isam.cached()[index]->keys() == growing->keys());
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(1), 1e-9);

  const auto cached = isam.cached()[index];
  update = ISAM2UpdateParams();
  update.extraReelimKeys = FastList<Key>(keys.begin(), keys.end());
  EXPECT(isam.update({}, {}, update).batchReorderTriggered);
  EXPECT_LONGS_EQUAL(before + 1, growing->calls);
  EXPECT(isam.cached()[index] == cached);
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(0), 1e-9);
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(1), 1e-9);
}

// Fixed linearization points do not imply fixed robust weights.
TEST(ISAM2, BatchReweightsRobustFactorAfterMarginalization) {
  ISAM2Params params;
  params.enableRelinearization = false;
  const auto huber = noiseModel::Robust::Create(
      noiseModel::mEstimator::Huber::Create(1.345), unit);
  const auto strong = noiseModel::Isotropic::Sigma(1, 0.1);
  InspectableISAM2 cached(params);
  params.cacheLinearizedFactors = false;
  InspectableISAM2 uncached(params);

  NonlinearFactorGraph graph;
  graph.addPrior(0, 0.0, unit);
  graph.emplace_shared<BetweenFactor<double>>(0, 1, 0.0, unit);
  graph.addPrior(1, 0.0, huber);
  Values values;
  values.insert(0, 0.0);
  values.insert(1, 0.0);
  ISAM2UpdateParams update;
  update.constrainedKeys = FastMap<Key, int>();
  (*update.constrainedKeys)[0] = 0;
  (*update.constrainedKeys)[1] = 1;
  const auto index = cached.update(graph, values, update).newFactorsIndices.at(2);
  uncached.update(graph, values, update);
  cached.marginalizeLeaves(FastList<Key>{0});
  uncached.marginalizeLeaves(FastList<Key>{0});
  EXPECT(cached.getFixedVariables().exists(1));
  EXPECT(uncached.getFixedVariables().exists(1));

  NonlinearFactorGraph shift;
  shift.addPrior(1, 8.0, strong);
  EXPECT(cached.update(shift, {}, batch({1})).batchReorderTriggered);
  EXPECT(uncached.update(shift, {}, batch({1})).batchReorderTriggered);
  EXPECT(cached.calculateEstimate<double>(1) > 1.345);
  uncached.calculateEstimate();
  const auto old = cached.cached()[index];
  const double oldA = old->jacobian().first(0, 0);
  for (int i = 0; i < 3; ++i) {
    EXPECT(cached.update({}, {}, batch({1})).batchReorderTriggered);
    EXPECT(uncached.update({}, {}, batch({1})).batchReorderTriggered);
    EXPECT(assert_equal(uncached.calculateEstimate(), cached.calculateEstimate(),
                        1e-8));
    EXPECT(assert_equal(uncached.marginalCovariance(1),
                        cached.marginalCovariance(1), 1e-8));
    EXPECT(cached.cached()[index]->equals(*uncached.cached()[index], 1e-8));
    EXPECT(cached.cached()[index] != old);
  }
  // The robust row is downweighted after the estimate moves away from zero.
  EXPECT(std::abs(cached.cached()[index]->jacobian().first(0, 0)) <
         std::abs(oldA));
}

// Reevaluate an inactive factor when its linearization point changes.
TEST(ISAM2, BatchInactiveFactorBecomesActive) {
  ISAM2Params params;
  params.enableRelinearization = false;
  params.relinearizeThreshold = 0.1;
  InspectableISAM2 isam(params);
  NonlinearFactorGraph factors;
  Values initial;
  auto selective = std::make_shared<SelectivePrior>(0, 2.0);
  factors.add(selective);
  factors.addPrior(0, 1.0, unit);
  factors.addPrior(1, 0.0, unit);
  initial.insert(0, 0.0);
  initial.insert(1, 0.0);
  auto added = isam.update(factors, initial);
  const auto index = added.newFactorsIndices.front();
  EXPECT(!isam.cached()[index]);
  EXPECT_DOUBLES_EQUAL(1.0, isam.calculateEstimate<double>(0), 1e-9);
  auto update = batch({0, 1});
  update.force_relinearize = true;
  EXPECT(isam.update({}, {}, update).batchReorderTriggered);
  EXPECT(isam.cached()[index] != nullptr);
  EXPECT_DOUBLES_EQUAL(1.5, isam.calculateEstimate<double>(0), 1e-9);
}

// Compare actual linearizations/estimates with cache disabled on nonlinear
// Pose3 factors, for both elimination implementations.
TEST(ISAM2, BatchCachedAndUncachedPose3Parity) {
  for (auto factorization : {ISAM2Params::CHOLESKY, ISAM2Params::QR}) {
    ISAM2Params p;
    p.factorization = factorization;
    p.relinearizeSkip = 1;
    p.relinearizeThreshold = 0.01;
    InspectableISAM2 cached(p);
    p.cacheLinearizedFactors = false;
    InspectableISAM2 uncached(p);
    KeyVector keys;
    for (Key k = 0; k < 9; ++k) {
      NonlinearFactorGraph graph;
      Values v;
      addPose3TestFactors(k, &graph, &v);
      keys.push_back(k);
      ISAM2UpdateParams update;
      update.extraReelimKeys = FastList<Key>(keys.begin(), keys.end());
      cached.update(graph, v, update);
      uncached.update(graph, v, update);
      for (int j = 0; j < 3; ++j) {
        const auto a = cached.update({}, {}, update);
        const auto b = uncached.update({}, {}, update);
        EXPECT(a.batchReorderTriggered && b.batchReorderTriggered);
        EXPECT(assert_equal(uncached.calculateEstimate(),
                            cached.calculateEstimate(), 1e-8));
        EXPECT(assert_equal(uncached.getLinearizationPoint(),
                            cached.getLinearizationPoint(), 1e-8));
        for (Key key : keys) {
          EXPECT(assert_equal(uncached.marginalCovariance(key),
                              cached.marginalCovariance(key), 1e-8));
        }
      }
    }
  }
}

int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
