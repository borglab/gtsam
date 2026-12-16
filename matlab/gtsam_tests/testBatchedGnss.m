% MATLAB measurement vectors can be passed to either form of each factor.
function testBatchedGnss
origin = zeros(3, 1);
satellite = [0; 0; 10];
huber = gtsam.noiseModel.mEstimator.Huber(1.345);
key = gtsam.symbol('x', uint64(2^40 + 17));

% Observations are in meters and the ambiguity is in cycles.
noise = gtsam.noiseModel.Isotropic.Sigma(1, 0.1);
pose = gtsam.Pose3();
phase = gtsam.CarrierPhaseFactor(0, 1, 2, 10, satellite, 0, 0.25, noise);
phaseArm = gtsam.CarrierPhaseFactorArm(0, 1, 2, 10, satellite, origin, 0, 0.25, noise);
phaseLocal = gtsam.CarrierPhaseFactorArm(0, 1, 2, 10, satellite, origin, pose, 0, 0.25, noise);
assert(phase.evaluateError(origin, 0, 3) == 0.75);
assert(phaseArm.evaluateError(pose, 0, 3) == 0.75);
assert(phaseLocal.evaluateError(pose, 0, 3) == 0.75);

% Scalar clocks and ambiguities must stay doubles. Fixed-size linearizations
% share the JacobianFactor interface regardless of the number of keys.
state = gtsam.Values;
state.insertPoint3(0, origin);
state.insertDouble(1, 0);
state.insertDouble(2, 3);
assert(state.atDouble(2) == 3);
linear = phase.linearize(state);
assert(isa(linear, 'gtsam.JacobianFactor'));
J = linear.augmentedJacobian();
assert(norm(J(end-1:end) - [2.5, -7.5]) < 1e-12);

state.insertDouble(3, 1);
state.insertDouble(4, 1);
code = gtsam.UndifferencedPseudorangeFactor(0, 1, 2, 3, 10, satellite, 2, 1, 0, noise);
carrier = gtsam.UndifferencedCarrierPhaseFactor(0, 1, 2, 3, 4, 10, satellite, 2, 1, 0.25, 0, noise);
for item = {code, carrier}
    factor = item{1};
    graph = gtsam.NonlinearFactorGraph;
    graph.add(factor);
    linear = factor.linearize(state);
    expected = graph.linearize(state);
    retrieved = expected.at(0);
    J = linear.augmentedJacobian();
    assert(norm(J - expected.augmentedJacobian()) < 1e-12);
    assert(norm(J - retrieved.augmentedJacobian()) < 1e-12);
end

code = gtsam.gnss.Pseudorange(satellite);
phase = gtsam.gnss.CarrierPhase(satellite, 0, 0.25);
rate = gtsam.gnss.RangeRate(satellite, origin, 0, origin);
model = gtsam.gnss.SingleDifference(satellite, satellite, origin);
models = {code, phase, rate, model, ...
    gtsam.gnss.UndifferencedPseudorange(code, 2, 1), ...
    gtsam.gnss.UndifferencedCarrierPhase(phase, 2, 1), ...
    gtsam.gnss.DifferentialPseudorange(code), ...
    gtsam.gnss.ClockDifferenceRangeRate(rate, 0.5), ...
    gtsam.gnss.BetweenSatellitesRangeRate(rate, rate), ...
    gtsam.gnss.CycleAmbiguitySingleDifference(model, 0.25)};
for k = 1:numel(models)
    name = strrep(class(models{k}), 'gtsam.gnss.', 'gtsam.gnss.Observation');
    row = feval(name, models{k}, 9, 0.5);
    assert(isa(row.model, class(models{k})));
    assert(row.measured == 9 && row.sigma == 0.5);
end

ranges = std.vectorObservationPseudorange;
ranges.push_back(gtsam.gnss.ObservationPseudorange(code, 9));
ranges.push_back(gtsam.gnss.ObservationPseudorange(code, 12));
assert(ranges.at(0).measured == 9);
rangeFactor = gtsam.PseudorangeFactor(key, 2, ranges, huber);
assert(rangeFactor.keys().front() == key);
rangeArm = gtsam.PseudorangeFactorArm(1, 2, origin, ranges);
clear ranges
assert(isequal(rangeFactor.evaluateError(origin, 0), [1; -2]));
assert(isequal(rangeArm.evaluateError(gtsam.Pose3(), 0), [1; -2]));

% Reference and targets share a base station but have distinct uncertainties.
ref = gtsam.gnss.ObservationSingleDifference(model, 0, 0.5);
targets = std.vectorObservationSingleDifference;
targets.push_back(gtsam.gnss.ObservationSingleDifference(model, 1));
targets.push_back(gtsam.gnss.ObservationSingleDifference(model, -2, 2));
assert(targets.at(1).sigma == 2);
dd = gtsam.DoubleDifferencePseudorangeFactor(key, ref, targets);
arm = gtsam.DoubleDifferencePseudorangeFactorArm(key, origin, ref, targets, huber);
local = gtsam.DoubleDifferencePseudorangeFactorArm(key, origin, gtsam.Pose3(), ref);
local.add(targets.at(0));
local.add(targets.at(1));
clear targets ref
assert(dd.keys().front() == key && dd.dim() == 2 && dd.size() == 1);
assert(isequal(dd.evaluateError(origin), [1; -2]));
assert(isequal(arm.evaluateError(gtsam.Pose3()), [1; -2]));
assert(isequal(local.evaluateError(gtsam.Pose3()), [1; -2]));
values = gtsam.Values;
values.insert(key, origin);
residual = [1; -2];
covariance = [1.25 0.25; 0.25 4.25];
assert(abs(dd.error(values) - 0.5 * residual' * (covariance \ residual)) < 1e-12);

rates = std.vectorObservationRangeRate;
rates.push_back(gtsam.gnss.doppler(2, 0.5, satellite, origin, origin));
rateFactor = gtsam.DopplerFactor(1, 2, 3, 1, rates);
rateArm = gtsam.DopplerFactorArm(0, 1, 2, 3, origin, origin, 1, rates, huber);
assert(rateFactor.size() == 3 && rateFactor.dim() == 1);
assert(rateFactor.evaluateError(origin, 0, 0) == 1);
assert(rateArm.evaluateError(gtsam.Pose3(), origin, 0, 0) == 1);

reference = gtsam.gnss.doppler(1, 0.5, satellite, origin, origin);
pairs = std.vectorObservationBetweenSatellitesRangeRate;
pairs.push_back(gtsam.gnss.betweenSatellites(rates.at(0), reference));
sd = gtsam.SingleDifferenceDopplerFactor(key, pairs);
assert(sd.evaluateError(origin) == 0.5);
end
