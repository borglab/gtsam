% MATLAB measurement vectors can be passed to either form of each factor.
function testBatchedGnss
origin = zeros(3, 1);
satellite = [0; 0; 10];
huber = gtsam.noiseModel.mEstimator.Huber(1.345);
key = gtsam.symbol('x', uint64(2^40 + 17));

% Observations are in meters and the ambiguity is in cycles.
pose = gtsam.Pose3();
ecefArm = gtsam.gnss.LeverArm(origin);
phaseObs = {gtsam.gnss.CarrierPhase(0.25, satellite, 0), 10, 0.1};
phase = gtsam.CarrierPhaseFactor(0, 1);
phase.add(2, phaseObs{:});
phaseArm = gtsam.CarrierPhaseFactorArm(0, 1, ecefArm);
phaseArm.add(2, phaseObs{:});
phaseLocal = gtsam.CarrierPhaseFactorArm(0, 1, ecefArm, pose);
phaseLocal.add(2, phaseObs{:});
assert(isempty(phaseArm.ecefTnav()));
assert(phaseLocal.ecefTnav().equals(pose, 1e-12));
state = gtsam.Values;
state.insertPoint3(0, origin);
state.insertDouble(1, 0);
state.insertDouble(2, 3);
poseState = gtsam.Values;
poseState.insert(0, pose);
poseState.insertDouble(1, 0);
poseState.insertDouble(2, 3);
assert(phase.unwhitenedError(state) == 0.75);
assert(phaseArm.unwhitenedError(poseState) == 0.75);
assert(phaseLocal.unwhitenedError(poseState) == 0.75);

% Joint rows share one satellite, with a 64-bit bias key on code alone.
joint = gtsam.GnssObservationFactor(0, 1, satellite);
joint.addPseudorange(1575.42e6, 10);
joint.addCarrierPhase(1227.60e6, 2, 10, 0.02);
expected = [0; 3 * 299792458 / 1227.60e6];
assert(norm(joint.unwhitenedError(state) - expected) < 1e-12);
jointArm = gtsam.GnssObservationFactorArm(0, 1, satellite, 0, ecefArm, pose);
jointArm.addPseudorange(1575.42e6, 3.5, 1, key);
jointArm.addCarrierPhase(1227.60e6, 2, 10, 0.02);
poseState.insertDouble(key, -6.5);
assert(norm(jointArm.unwhitenedError(poseState) - expected) < 1e-12);
assert(jointArm.observationKeys(0).at(0) == key);
assert(jointArm.observationKeys(1).at(0) == 2);
assert(jointArm.epoch().model(1).phase);
assert(jointArm.epoch().model(0).frequency == 1575.42e6);

% One antenna configuration can be reused across code and phase models.
codeArm = gtsam.UndifferencedPseudorangeFactorArm(0, 1, 2, ecefArm, pose);
codeArm.add(3, ...
    gtsam.gnss.AtmosphericPseudorange(gtsam.gnss.Pseudorange(satellite, 0), 2, 1), 10, 0.1);
carrierArm = gtsam.UndifferencedCarrierPhaseFactorArm(0, 1, 2, codeArm.arm(), pose);
carrierArm.add(3, 4, ...
    gtsam.gnss.AtmosphericCarrierPhase(gtsam.gnss.CarrierPhase(0.25, satellite, 0), 2, 1), 10, 0.1);
corrected = gtsam.DifferentialPseudorangeFactorArm(0, 1, ecefArm);
corrected.add(2, gtsam.gnss.Pseudorange(satellite, 0), 10, 0.1);
pppState = gtsam.Values;
pppState.insert(0, pose);
pppState.insertDouble(1, 0);
pppState.insertDouble(2, 0);
pppState.insertDouble(3, 0);
pppState.insertDouble(4, 3);
assert(codeArm.unwhitenedError(pppState) == 0);
assert(carrierArm.unwhitenedError(pppState) == 0.75);
pppState.erase(2);
pppState.insertDouble(2, 1);
assert(corrected.unwhitenedError(pppState) == -1);

% Scalar clocks and ambiguities must stay doubles. Linearizations
% share the JacobianFactor interface regardless of the number of keys.
assert(state.atDouble(2) == 3);
linear = phase.linearize(state);
assert(isa(linear, 'gtsam.JacobianFactor'));
J = linear.augmentedJacobian();
assert(norm(J(end-1:end) - [2.5, -7.5]) < 1e-12);

state.insertDouble(3, 1);
state.insertDouble(4, 1);
code = gtsam.UndifferencedPseudorangeFactor(0, 1, 2);
code.add(3, ...
    gtsam.gnss.AtmosphericPseudorange(gtsam.gnss.Pseudorange(satellite, 0), 2, 1), 10, 0.1);
carrier = gtsam.UndifferencedCarrierPhaseFactor(0, 1, 2);
carrier.add(3, 4, ...
    gtsam.gnss.AtmosphericCarrierPhase(gtsam.gnss.CarrierPhase(0.25, satellite, 0), 2, 1), 10, 0.1);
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

% Each observation appends the measured value and optional sigma.
rangeModel = gtsam.gnss.Pseudorange(satellite, 0);
phaseModel = gtsam.gnss.CarrierPhase(0.25, satellite, 0);

% Row keys are zero-based copies and preserve all bits of each symbol.
rows = gtsam.SatelliteDifferenceCarrierPhaseFactor(0);
rows.add(3, key, phaseModel, 10);
first = rows.observationKeys(0);
assert(rows.dim() == 0 && isa(first, 'gtsam.KeyVector'));
rows.add(5, 6, phaseModel, 11);
rows.add(3, key, phaseModel, 12);
assert(first.size() == 2 && first.at(0) == 3 && first.at(1) == key);
first.clear();
assert(rows.observationKeys(0).at(1) == key);
assert(rows.observationKeys(2).at(1) == key);
assert(carrierArm.observationKeys(0).at(0) == 3);
assert(carrierArm.observationKeys(0).at(1) == 4);
plain = gtsam.PseudorangeFactor(0, 1);
plain.add(rangeModel, 10);
assert(plain.observationKeys(0).empty());
rejected = false;
try
    invalid = plain.observationKeys(1); %#ok<NASGU>
catch exception
    rejected = contains(exception.message, 'GNSS observation index');
end
assert(rejected);

% Keyed batches use independent robust weights in residuals and linearization.
robustPhase = gtsam.CarrierPhaseFactor(0, 1, huber);
robustPhase.add(2, phaseModel, 8.75, 1);
robustPhase.add(3, phaseModel, 2.25, 1);
weights = sqrt(1.345 * [2; 8]);
assert(norm(robustPhase.whitenedError(state) - weights) < 1e-12);
robustJacobian = robustPhase.linearize(state).augmentedJacobian();
assert(norm(robustJacobian(:, end) + weights) < 1e-12);

rateModel = gtsam.gnss.RangeRate(satellite, origin, origin, 0);
cases = {
    'Pseudorange', {satellite, 0}
    'CarrierPhase', {0.25, satellite, 0}
    'RangeRate', {satellite, origin, origin, 0}
    'DifferencedPseudorange', {origin, satellite, satellite}
    'AtmosphericPseudorange', {rangeModel, 2, 1}
    'AtmosphericCarrierPhase', {phaseModel, 2, 1}
    'DifferencedCarrierPhase', {0.25, origin, satellite, satellite}
};
assert(isa(gtsam.gnss.AtmosphericPseudorange(rangeModel), 'gtsam.gnss.AtmosphericPseudorange'));
assert(isa(gtsam.gnss.AtmosphericCarrierPhase(phaseModel), 'gtsam.gnss.AtmosphericCarrierPhase'));
for k = 1:size(cases, 1)
    inputs = cases{k, 2};
    model = feval(['gtsam.gnss.' cases{k, 1}], inputs{:});
    assert(isa(model, ['gtsam.gnss.' cases{k, 1}]));
end

% Named constructors supply the wavelength of their signal.
lightSpeed = 299792458;
phaseL1 = gtsam.gnss.CarrierPhase.WithGpsL1(satellite);
phaseG1 = gtsam.gnss.CarrierPhase.WithGlonassG1(-7, satellite, 0);
differencedG2 = gtsam.gnss.DifferencedCarrierPhase.WithGlonassG2(6, origin, satellite, satellite);
assert(abs(phaseL1.wavelength - lightSpeed / 1575.42e6) < 1e-12);
assert(abs(phaseG1.wavelength - lightSpeed / 1598.0625e6) < 1e-12);
assert(abs(differencedG2.wavelength - lightSpeed / 1248.625e6) < 1e-12);
threw = false;
try
    gtsam.gnss.CarrierPhase.WithGlonassG1(7, satellite);
catch
    threw = true;
end
assert(threw);

rangeFactor = gtsam.PseudorangeFactor(key, 2, huber);
assert(rangeFactor.epoch().empty());
rangeFactor.add(rangeModel, 9);
rangeFactor.add(rangeModel, 12);
assert(rangeFactor.keys().front() == key);
epoch = rangeFactor.epoch();
assert(~epoch.empty() && epoch.size() == 2);
assert(isa(epoch.model(0), 'gtsam.gnss.Pseudorange'));
assert(epoch.measured(1) == 12 && epoch.sigma(0) == 1);
assert(isa(rangeFactor.robust(), 'gtsam.noiseModel.mEstimator.Huber'));
assert(abs(epoch.robust().weight(2) - 1.345 / 2) < 1e-12);
reweighted = rangeFactor.cloneWithNewNoiseModel(gtsam.noiseModel.Unit.Create(2));
assert(isempty(reweighted.robust()));
assert(isa(reweighted.epoch().robust(), 'gtsam.noiseModel.mEstimator.Huber'));
plainClone = rangeFactor.clone();
assert(plainClone.equals(rangeFactor, 1e-12));
for item = {plainClone, reweighted}
    clone = item{1};
    rejected = false;
    try
        clone.add(rangeModel, 10);
    catch exception
        rejected = contains(exception.message, 'Rebuild the batch');
    end
    assert(rejected && clone.epoch().size() == 2);
end
threw = false;
try
    epoch.model(2);
catch
    threw = true;
end
assert(threw);
rangeArm = gtsam.PseudorangeFactorArm(1, 2, ecefArm);
assert(isempty(rangeArm.robust()) && isempty(rangeArm.epoch().robust()));
rangeArm.add(rangeModel, 9);
rangeArm.add(rangeModel, 12);
oneRange = gtsam.PseudorangeFactorArm(1, 2, rangeArm.arm());
oneRange.add(rangeModel, 9, 0.1);
rangeState = gtsam.Values;
rangeState.insertPoint3(key, origin);
rangeState.insert(1, pose);
rangeState.insertDouble(2, 0);
assert(oneRange.unwhitenedError(rangeState) == 1);
assert(isequal(rangeFactor.unwhitenedError(rangeState), [1; -2]));
assert(isequal(rangeArm.unwhitenedError(rangeState), [1; -2]));
clear rangeFactor
assert(epoch.measured(0) == 9);
rangeArm.add(epoch.model(0), epoch.measured(0), epoch.sigma(0));
assert(isequal(rangeArm.unwhitenedError(rangeState), [1; -2; 1]));

% Reference and targets share a base station but have distinct uncertainties.
ddModel = gtsam.gnss.DifferencedPseudorange(origin, satellite, satellite);
ref = {ddModel, 0, 0.5};
target1 = {ddModel, 1};
target2 = {ddModel, -2, 2};
dd = gtsam.DoubleDifferencePseudorangeFactor(key);
arm = gtsam.DoubleDifferencePseudorangeFactorArm( ...
    key, ecefArm, huber);
local = gtsam.DoubleDifferencePseudorangeFactorArm(key, ecefArm, pose);
for factor = {dd, arm, local}
    factor{1}.add(ref{:});
    factor{1}.add(target1{:});
    factor{1}.add(target2{:});
end
assert(isempty(arm.ecefTnav()));
assert(local.ecefTnav().equals(pose, 1e-12));
assert(dd.keys().front() == key && dd.dim() == 2 && dd.size() == 1);
assert(dd.epoch().size() == 3 && dd.epoch().sigma(0) == 0.5);
values = gtsam.Values;
values.insertPoint3(key, origin);
ddPoseValues = gtsam.Values;
ddPoseValues.insert(key, pose);
assert(isequal(dd.unwhitenedError(values), [1; -2]));
assert(isequal(arm.unwhitenedError(ddPoseValues), [1; -2]));
assert(isequal(local.unwhitenedError(ddPoseValues), [1; -2]));
residual = [1; -2];
covariance = [1.25 0.25; 0.25 4.25];
assert(abs(dd.error(values) - 0.5 * residual' * (covariance \ residual)) < 1e-12);

rateObs = {rateModel, -1};
rateFactor = gtsam.DopplerFactor(1, 2, 3, 1);
rateFactor.add(rateObs{:});
rateArm = gtsam.DopplerFactorArm(0, 1, 2, 3, ecefArm, 1, huber);
rateArm.add(rateObs{:});
oneRate = gtsam.DopplerFactorArm(0, 1, 2, 3, ecefArm, 1);
oneRate.add(rateModel, -1, 0.1);
rateState = gtsam.Values;
rateState.insert(0, pose);
rateState.insertPoint3(1, origin);
rateState.insertDouble(2, 0);
rateState.insertDouble(3, 0);
assert(oneRate.unwhitenedError(rateState) == 1);
assert(rateFactor.size() == 3 && rateFactor.dim() == 1);
assert(rateFactor.unwhitenedError(rateState) == 1);
assert(rateArm.unwhitenedError(rateState) == 1);

% The same antenna motion in ECEF and a rotated navigation frame.
offset = [0; 1; 0];
omega = [1; 0; 0];
nav = gtsam.Pose3(gtsam.Rot3.Rx(0.4), [1; 2; 3]);
ecefRate = gtsam.DopplerFactorArm(0, 1, 2, 3, gtsam.gnss.LeverArm(offset, omega), 1);
ecefRate.add(rateObs{:});
localCode = gtsam.PseudorangeFactor(0, 1, nav);
assert(localCode.ecefTnav().equals(nav, 1e-12));
directRate = gtsam.DopplerFactor(0, 1, 2, 1, nav);
assert(directRate.ecefTnav().equals(nav, 1e-12));
localRate = gtsam.DopplerFactorArm(0, 1, 2, 3, gtsam.gnss.LeverArm(offset, omega), 1, nav);
localRate.add(rateObs{:});
assert(isempty(ecefRate.ecefTnav()));
assert(isequal(localRate.arm().b, offset));
assert(isequal(localRate.arm().leverVelocity, cross(omega, offset)));
v = [1; 0; 3];
ecefState = gtsam.Values;
ecefState.insert(0, nav);
ecefState.insertPoint3(1, nav.rotation().rotate(v));
ecefState.insertDouble(2, 0);
ecefState.insertDouble(3, 0);
localState = gtsam.Values;
localState.insert(0, pose);
localState.insertPoint3(1, v);
localState.insertDouble(2, 0);
localState.insertDouble(3, 0);
residual = ecefRate.unwhitenedError(ecefState);
assert(abs(localRate.unwhitenedError(localState) - residual) < 1e-12);
transform = localRate.ecefTnav();
clear localRate
assert(transform.equals(nav, 1e-12));

% Both double differences use the same antenna and satellite positions.
target = [10; 0; 0];
ddCode = gtsam.DoubleDifferencePseudorangeFactorArm(0, ecefArm, pose);
ddCode.add(gtsam.gnss.DifferencedPseudorange(origin, satellite, satellite), 0, 0);
ddCode.add(gtsam.gnss.DifferencedPseudorange(origin, target, target), 0, 0.1);
ddPhase = gtsam.DoubleDifferenceCarrierPhaseFactorArm(0, ecefArm, pose);
ddPhase.add(1, gtsam.gnss.DifferencedCarrierPhase(0.25, origin, satellite, satellite), 0, 0);
ddPhase.add(2, gtsam.gnss.DifferencedCarrierPhase(0.25, origin, target, target), 0, 0.1);
phaseState = gtsam.Values;
phaseState.insert(0, pose);
phaseState.insertDouble(1, 3);
phaseState.insertDouble(2, 1);
assert(ddCode.unwhitenedError(phaseState) == 0);
assert(ddPhase.unwhitenedError(phaseState) == 0.5);
phaseJacobian = ddPhase.linearize(phaseState).augmentedJacobian();
assert(norm(phaseJacobian(end-2:end) - [0.25, -0.25, -0.5] / 0.1) < 1e-10);

% Target and reference have distinct lines of sight and wavelengths.
velocity = [1; 0; 3];
reference = gtsam.gnss.RangeRate(satellite, origin, origin, 0);
targetRate = gtsam.gnss.RangeRate(target, origin, origin, 0);
sdState = gtsam.Values;
sdState.insert(0, pose);
sdState.insertPoint3(key, velocity);
sd = gtsam.SingleDifferenceDopplerFactor(key);
arm = gtsam.SingleDifferenceDopplerFactorArm(0, key, ecefArm);
local = gtsam.SingleDifferenceDopplerFactorArm(0, key, ecefArm, pose);
for factor = {sd, arm, local}
    factor{1}.add(reference, -0.5 * 2, 0.06);
    factor{1}.add(targetRate, -0.25 * 3, 0.08);
    assert(factor{1}.dim() == 1);
    assert(abs(factor{1}.error(sdState) - 0.5 * (1.75 / 0.1)^2) < 1e-9);
end
testDifferentialGnss(key, origin, satellite);
testCarrierPhaseAndPppBatch(key, origin, satellite);
end

% Exercise the batch constructors, add overloads and factor methods.
function testCarrierPhaseAndPppBatch(key, origin, satellite)
pose = gtsam.Pose3();
arm = gtsam.gnss.LeverArm(origin);
phaseModel = gtsam.gnss.CarrierPhase(0.25, satellite, 0);
phase = {phaseModel, 10, 0.5};
code = {gtsam.gnss.AtmosphericPseudorange(gtsam.gnss.Pseudorange(satellite, 0), 2, 1), 10, 0.5};
pppPhase = {gtsam.gnss.AtmosphericCarrierPhase(phaseModel, 2, 1), 10, 0.5};
ddModel = gtsam.gnss.DifferencedCarrierPhase(0.25, origin, satellite, satellite);
ref = {ddModel, 0, 0.5};
target = {ddModel, 0, 1};

values = gtsam.Values;
values.insertPoint3(key, origin);
values.insert(0, pose);
values.insertDouble(1, 3 / 299792458);
values.insertDouble(2, 0.5);
values.insertDouble(3, 0.5);
values.insertDouble(4, 4);
values.insertDouble(5, 1);
values.insertDouble(6, 9);
covariance = eye(2) + 0.25;
dd = [0.75; -1.25];
ddPhase1 = gtsam.DoubleDifferenceCarrierPhaseFactor(key);
ddPhase1.add(4, ref{:});
assert(ddPhase1.epoch().size() == 1 && ddPhase1.dim() == 0);
ddPhase2 = gtsam.DoubleDifferenceCarrierPhaseFactorArm(0, arm, pose);
ddPhase2.add(4, ref{:});
cases = {
    gtsam.CarrierPhaseFactor(key, 1), {4, phase{:}}, {5, phase{:}}, 0.5 * norm([4; 3.25] / 0.5)^2
    gtsam.CarrierPhaseFactorArm(0, 1, arm, pose), {4, phase{:}}, {5, phase{:}}, 0.5 * norm([4; 3.25] / 0.5)^2
    gtsam.UndifferencedPseudorangeFactor(key, 1, 2), {3, code{:}}, {3, code{:}}, (4.5 / 0.5)^2
    gtsam.UndifferencedPseudorangeFactorArm(0, 1, 2, arm, pose), {3, code{:}}, {3, code{:}}, (4.5 / 0.5)^2
    gtsam.UndifferencedCarrierPhaseFactor(key, 1, 2), {3, 4, pppPhase{:}}, {3, 5, pppPhase{:}}, 0.5 * norm([4.5; 3.75] / 0.5)^2
    gtsam.UndifferencedCarrierPhaseFactorArm(0, 1, 2, arm, pose), {3, 4, pppPhase{:}}, {3, 5, pppPhase{:}}, 0.5 * norm([4.5; 3.75] / 0.5)^2
    ddPhase1, {5, target{:}}, {6, target{:}}, 0.5 * dd' * (covariance \ dd)
    ddPhase2, {5, target{:}}, {6, target{:}}, 0.5 * dd' * (covariance \ dd)
};
for k = 1:size(cases, 1)
    factor = cases{k, 1};
    first = cases{k, 2};
    second = cases{k, 3};
    factor.add(first{:});
    factor.add(second{:});
    assert(factor.dim() == 2);
    assert(abs(factor.error(values) - cases{k, 4}) < 1e-10);
    jacobian = factor.linearize(values).augmentedJacobian();
    assert(size(jacobian, 1) == 2 && all(isfinite(jacobian), 'all'));
end

huber = gtsam.noiseModel.mEstimator.Huber(1.345);
robust = gtsam.DoubleDifferenceCarrierPhaseFactor( ...
    key, huber);
robust.add(4, ref{:});
robust.add(5, target{:});
robust.add(6, target{:});
distance = sqrt(dd' * (covariance \ dd));
assert(abs(robust.error(values) - 1.345 * (distance - 0.5 * 1.345)) < 1e-10);
gaussianJacobian = cases{7, 1}.linearize(values).augmentedJacobian();
robustJacobian = robust.linearize(values).augmentedJacobian();
assert(norm(robustJacobian - sqrt(1.345 / distance) * gaussianJacobian, 'fro') < 1e-12);
end

% Compare single and batched errors across all three elimination levels.
function testDifferentialGnss(key, origin, satellite)
pose = gtsam.Pose3();
arm = gtsam.gnss.LeverArm(origin);
singleObs = {gtsam.gnss.Pseudorange(satellite, 0), 6, 2};
single = gtsam.DifferentialPseudorangeFactor(key, 2);
single.add(3, singleObs{:});
singleArm = gtsam.DifferentialPseudorangeFactorArm(1, 2, arm, pose);
singleArm.add(3, singleObs{:});
assert(isa(single, 'gtsam.NoiseModelFactor') && isa(singleArm, 'gtsam.NoiseModelFactor'));
values = gtsam.Values;
values.insertPoint3(key, origin);
values.insert(1, pose);
values.insertDouble(2, 0);
values.insertDouble(3, 2);
values.insertDouble(4, 0);
assert(values.atDouble(3) == 2);
assert(single.unwhitenedError(values) == 2);
assert(singleArm.unwhitenedError(values) == 2);
assert(single.error(values) == 0.5 && singleArm.error(values) == 0.5);

values.insertDouble(8, 0);
% The two rows have residuals 1 and -3 m before clock elimination.
factors = {
    gtsam.DifferentialPseudorangeFactor(key, 2)
    gtsam.DifferentialPseudorangeFactorArm(1, 2, arm, pose)
    gtsam.DifferentialCarrierPhaseFactor(key, 2)
    gtsam.DifferentialCarrierPhaseFactorArm(1, 2, arm, pose)
    gtsam.ReceiverDifferencePseudorangeFactor(key, 2)
    gtsam.ReceiverDifferencePseudorangeFactorArm(1, 2, arm, pose)
    gtsam.ReceiverDifferenceCarrierPhaseFactor(key, 2)
    gtsam.ReceiverDifferenceCarrierPhaseFactorArm(1, 2, arm, pose)
    gtsam.SatelliteDifferencePseudorangeFactor(key)
    gtsam.SatelliteDifferencePseudorangeFactorArm(1, arm, pose)
    gtsam.SatelliteDifferenceCarrierPhaseFactor(key)
    gtsam.SatelliteDifferenceCarrierPhaseFactorArm(1, arm, pose)
    gtsam.DoubleDifferencePseudorangeFactor(key)
    gtsam.DoubleDifferencePseudorangeFactorArm(1, arm, pose)
    gtsam.DoubleDifferenceCarrierPhaseFactor(key)
    gtsam.DoubleDifferenceCarrierPhaseFactorArm(1, arm, pose)
};
for residual = [1, -3]
    ambiguityKey = 4 + 4 * (residual < 0);
    code = {gtsam.gnss.Pseudorange(satellite, 0), 8 - residual};
    phase = {gtsam.gnss.CarrierPhase(0.2, satellite, 0), 8 - residual};
    sdCode = {gtsam.gnss.DifferencedPseudorange(origin, satellite, satellite), -residual};
    sdPhase = {gtsam.gnss.DifferencedCarrierPhase(0.2, origin, satellite, satellite), -residual};
    for i = [1, 2, 9, 10]
        factors{i}.add(3, code{:});
    end
    for i = [3, 4, 11, 12]
        factors{i}.add(3, 4, phase{:});
    end
    for i = [5, 6, 13, 14]
        factors{i}.add(sdCode{:});
    end
    for i = [7, 8, 15, 16]
        factors{i}.add(ambiguityKey, sdPhase{:});
    end
end
% A clock bias of 3/c seconds shifts both code and phase by three meters.
valuesWithClock = gtsam.Values;
valuesWithClock.insertPoint3(key, origin);
valuesWithClock.insert(1, pose);
valuesWithClock.insertDouble(2, 3 / 299792458);
valuesWithClock.insertDouble(3, 2);
valuesWithClock.insertDouble(4, 0);
valuesWithClock.insertDouble(8, 0);
for i = 1:numel(factors)
    assert(factors{i}.dim() == 2 - (i > 8));
    assert(factors{i}.epoch().size() == 2 && isempty(factors{i}.robust()));
    expected = 5 - (i > 8);  % Differencing gives one residual of 4 with variance 2.
    assert(abs(factors{i}.error(values) - expected) < 1e-10);
    expectedWithClock = 8 - 4 * (i > 8);
    assert(abs(factors{i}.error(valuesWithClock) - expectedWithClock) < 1e-10);
    assert(~isempty(factors{i}.linearize(valuesWithClock)));
end

% Check the signed differences and linearization for both families.
valuesWithClock.insertDouble(5, 0);
valuesWithClock.insertDouble(6, 1.5);
valuesWithClock.insertDouble(7, -0.5);
dd = {gtsam.DoubleDifferencePseudorangeFactor(key), ...
      gtsam.DoubleDifferencePseudorangeFactorArm(1, arm, pose), ...
      gtsam.DoubleDifferenceCarrierPhaseFactor(key), ...
      gtsam.DoubleDifferenceCarrierPhaseFactorArm(1, arm, pose)};
satDd = {gtsam.SatelliteDifferencePseudorangeFactor(key), ...
         gtsam.SatelliteDifferencePseudorangeFactorArm(1, arm, pose), ...
         gtsam.SatelliteDifferenceCarrierPhaseFactor(key), ...
         gtsam.SatelliteDifferenceCarrierPhaseFactorArm(1, arm, pose)};
for j = 1:2
    code = {gtsam.gnss.DifferencedPseudorange(origin, satellite, satellite), j, j};
    phase = {gtsam.gnss.DifferencedCarrierPhase(0.2, origin, satellite, satellite), j, j};
    rawCode = {gtsam.gnss.Pseudorange(satellite, 0), 10 + j, j};
    rawPhase = {gtsam.gnss.CarrierPhase(0.2, satellite, 0), 10 + j, j};
    for i = 1:2
        dd{i}.add(code{:});
        dd{i+2}.add(j+3, phase{:});
        satDd{i}.add(j+5, rawCode{:});
        satDd{i+2}.add(j+5, j+3, rawPhase{:});
    end
end
for i = 1:4
    assert(dd{i}.dim() == 1 && satDd{i}.dim() == 1);
    assert(~isempty(dd{i}.linearize(valuesWithClock)));
    assert(~isempty(satDd{i}.linearize(valuesWithClock)));
end
end
