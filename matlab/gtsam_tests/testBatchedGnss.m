% MATLAB measurement vectors can be passed to either form of each factor.
function testBatchedGnss
origin = zeros(3, 1);
satellite = [0; 0; 10];
huber = gtsam.noiseModel.mEstimator.Huber(1.345);
key = gtsam.symbol('x', uint64(2^40 + 17));

% Observations are in meters and the ambiguity is in cycles.
noise = gtsam.noiseModel.Isotropic.Sigma(1, 0.1);
pose = gtsam.Pose3();
ecefArm = gtsam.gnss.LeverArm(origin);
localArm = gtsam.gnss.LeverArm(origin, pose);
phase = gtsam.CarrierPhaseFactor(0, 1, 2, 10, satellite, 0, 0.25, noise);
phaseArm = gtsam.CarrierPhaseFactorArm(0, 1, 2, 10, satellite, ecefArm, 0, 0.25, noise);
phaseLocal = gtsam.CarrierPhaseFactorArm(0, 1, 2, 10, satellite, localArm, 0, 0.25, noise);
assert(isempty(phaseArm.arm().ecef_T_nav));
assert(phaseLocal.arm().ecef_T_nav.equals(pose, 1e-12));
assert(phase.evaluateError(origin, 0, 3) == 0.75);
assert(phaseArm.evaluateError(pose, 0, 3) == 0.75);
assert(phaseLocal.evaluateError(pose, 0, 3) == 0.75);

% One antenna configuration can be reused across code and phase models.
codeArm = gtsam.UndifferencedPseudorangeFactorArm( ...
    0, 1, 2, 3, 10, satellite, localArm, 2, 1, 0, noise);
carrierArm = gtsam.UndifferencedCarrierPhaseFactorArm( ...
    0, 1, 2, 3, 4, 10, satellite, codeArm.arm(), 2, 1, 0.25, 0, noise);
corrected = gtsam.DifferentialPseudorangeFactorArm( ...
    0, 1, 2, 10, satellite, ecefArm, 0, noise);
assert(codeArm.evaluateError(pose, 0, 0, 0) == 0);
assert(carrierArm.evaluateError(pose, 0, 0, 0, 3) == 0.75);
assert(corrected.evaluateError(pose, 0, 1) == -1);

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

% Each flat observation appends the measured value and optional sigma.
cases = {
    'Pseudorange', {satellite, 0}
    'CarrierPhase', {satellite, 0, 0.25}
    'RangeRate', {satellite, origin, 0, origin}
    'SingleDifference', {satellite, satellite, origin}
    'UndifferencedPseudorange', {satellite, 0, 2, 1}
    'UndifferencedCarrierPhase', {satellite, 0, 0.25, 2, 1}
    'DifferentialPseudorange', {satellite, 0}
    'ClockDifferenceRangeRate', {satellite, origin, 0, origin, 0.5}
    'InterSatRangeRate', {satellite, origin, 0, satellite, origin, 0, origin}
    'CycleAmbiguitySingleDifference', {satellite, satellite, origin, 0.25}
};
for k = 1:size(cases, 1)
    inputs = cases{k, 2};
    model = feval(['gtsam.gnss.' cases{k, 1}], inputs{:});
    name = ['gtsam.gnss.Observation' cases{k, 1}];
    row = feval(name, inputs{:}, 9, 0.5);
    assert(isa(row.model, class(model)));
    assert(row.measured == 9 && row.sigma == 0.5);
    unit = feval(name, inputs{:}, 9);
    assert(unit.sigma == 1);
end

ranges = std.vectorObservationPseudorange;
ranges.push_back(gtsam.gnss.ObservationPseudorange(satellite, 0, 9));
ranges.push_back(gtsam.gnss.ObservationPseudorange(satellite, 0, 12));
assert(ranges.at(0).measured == 9);
rangeFactor = gtsam.PseudorangeFactor(key, 2, ranges, huber);
assert(rangeFactor.keys().front() == key);
rangeArm = gtsam.PseudorangeFactorArm(1, 2, ecefArm, ranges);
oneRange = gtsam.PseudorangeFactorArm(1, 2, 9, satellite, rangeArm.arm(), 0, noise);
assert(oneRange.evaluateError(pose, 0) == 1);
clear ranges
assert(isequal(rangeFactor.evaluateError(origin, 0), [1; -2]));
assert(isequal(rangeArm.evaluateError(gtsam.Pose3(), 0), [1; -2]));

% Reference and targets share a base station but have distinct uncertainties.
ref = gtsam.gnss.ObservationSingleDifference(satellite, satellite, origin, 0, 0.5);
targets = std.vectorObservationSingleDifference;
targets.push_back(gtsam.gnss.ObservationSingleDifference(satellite, satellite, origin, 1));
targets.push_back(gtsam.gnss.ObservationSingleDifference(satellite, satellite, origin, -2, 2));
assert(targets.at(1).sigma == 2);
dd = gtsam.DoubleDifferencePseudorangeFactor(key, ref, targets);
arm = gtsam.DoubleDifferencePseudorangeFactorArm(key, ecefArm, ref, targets, huber);
local = gtsam.DoubleDifferencePseudorangeFactorArm(key, localArm, ref);
local.add(targets.at(0));
local.add(targets.at(1));
clear targets ref
assert(isempty(arm.arm().ecef_T_nav));
assert(local.arm().ecef_T_nav.equals(pose, 1e-12));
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
rates.push_back(gtsam.gnss.ObservationRangeRate(satellite, origin, 0, origin, -1));
rateFactor = gtsam.DopplerFactor(1, 2, 3, 1, rates);
rateArm = gtsam.DopplerFactorArm(0, 1, 2, 3, ecefArm, 1, rates, huber);
oneRate = gtsam.DopplerFactorArm( ...
    0, 1, 2, 3, 2, 0.5, satellite, origin, origin, ecefArm, 1, 0, noise);
assert(oneRate.evaluateError(pose, origin, 0, 0) == 1);
assert(rateFactor.size() == 3 && rateFactor.dim() == 1);
assert(rateFactor.evaluateError(origin, 0, 0) == 1);
assert(rateArm.evaluateError(gtsam.Pose3(), origin, 0, 0) == 1);

% The same antenna motion in ECEF and a rotated navigation frame.
offset = [0; 1; 0];
omega = [1; 0; 0];
nav = gtsam.Pose3(gtsam.Rot3.Rx(0.4), [1; 2; 3]);
ecefRate = gtsam.DopplerFactorArm(0, 1, 2, 3, gtsam.gnss.LeverArm(offset, omega), 1, rates);
localRate = gtsam.DopplerFactorArm(0, 1, 2, 3, gtsam.gnss.LeverArm(offset, omega, nav), 1, rates);
assert(isempty(ecefRate.arm().ecef_T_nav));
assert(isequal(localRate.arm().b, offset));
assert(isequal(localRate.arm().leverVelocity, cross(omega, offset)));
v = [1; 0; 3];
residual = ecefRate.evaluateError(nav, nav.rotation().rotate(v), 0, 0);
assert(abs(localRate.evaluateError(pose, v, 0, 0) - residual) < 1e-12);
transform = localRate.arm().ecef_T_nav;
clear localRate
assert(transform.equals(nav, 1e-12));

% Both double differences use the same antenna and satellite positions.
target = [10; 0; 0];
ddCode = gtsam.DoubleDifferencePseudorangeFactorArm( ...
    0, 10, 10, 10, 10, satellite, target, satellite, target, ...
    origin, localArm, noise);
assert(ddCode.evaluateError(pose) == 0);
ddPhase = gtsam.DoubleDifferenceCarrierPhaseFactorArm( ...
    0, 1, 2, 10, 10, 10, 10, satellite, target, satellite, target, ...
    origin, 0.25, localArm, noise);
assert(ddPhase.evaluateError(pose, 3, 1) == 0.5);

% Target and reference have distinct lines of sight and wavelengths.
velocity = [1; 0; 3];
reference = gtsam.gnss.RangeRate(satellite, origin, 0, origin);
args = {target, origin, 0, origin};
pairModel = gtsam.gnss.InterSatRangeRate(reference, args{:});
measured = -0.5 * 2 - (-0.25 * 3);
pair = gtsam.gnss.ObservationInterSatRangeRate(reference, args{:}, measured);
assert(isa(pair.model, class(pairModel)) && pair.sigma == 1);
pairs = std.vectorObservationInterSatRangeRate;
pairs.push_back(pair);
pairs.push_back(gtsam.gnss.ObservationInterSatRangeRate( ...
    reference, args{:}, measured, 0.5));
pairs.push_back(gtsam.gnss.ObservationInterSatRangeRate( ...
    satellite, origin, 0, args{:}, measured));
sd = gtsam.SingleDifferenceDopplerFactor(key, pairs);
sdArm = gtsam.SingleDifferenceDopplerFactorArm(0, key, localArm, pairs);
assert(isequal(sdArm.evaluateError(pose, velocity), sd.evaluateError(velocity)));
assert(isequal(sd.evaluateError(velocity), -1.75 * ones(3, 1)));
inputs = {2, 3, 0.5, 0.25, satellite, origin, target, origin, origin};
scalar = gtsam.SingleDifferenceDopplerFactor(key, inputs{:}, 0, 0, noise);
arm = gtsam.SingleDifferenceDopplerFactorArm(0, key, inputs{:}, ...
    ecefArm, 0, 0, noise);
local = gtsam.SingleDifferenceDopplerFactorArm(0, key, inputs{:}, ...
    localArm, 0, 0, noise);
assert(scalar.evaluateError(velocity) == -1.75);
assert(arm.evaluateError(pose, velocity) == -1.75);
assert(local.evaluateError(pose, velocity) == -1.75);
end
