% Smoke test for TwoStateClockFactor and TwoStateClockFactorScalar bindings.
function testTwoStateClockFactor
dt = 2.0;
biasDensity = 1e-19;
driftDensity = 4e-19;
whiteFreq = 2.0 * biasDensity;
randomWalkFreq = driftDensity / (2.0 * pi * pi);

unitModel = gtsam.noiseModel.Unit.Create(2);
vecSupplied = gtsam.TwoStateClockFactor(0, 1, dt, unitModel);
scalarSupplied = gtsam.TwoStateClockFactorScalar(2, 3, 4, 5, dt, unitModel);
assert(abs(vecSupplied.dt() - dt) < 1e-15);
assert(abs(scalarSupplied.dt() - dt) < 1e-15);

prevState = [1e-6; 3e-9];
residual = [1e-9; -2e-9];
currState = [prevState(1) + dt * prevState(2) + residual(1); ...
             prevState(2) + residual(2)];
assert(norm(vecSupplied.evaluateError(prevState, currState) - residual) < 1e-20);
assert(norm(scalarSupplied.evaluateError( ...
    prevState(1), prevState(2), currState(1), currState(2)) - residual) < 1e-20);

vecSpectral = gtsam.TwoStateClockFactor(0, 1, dt, biasDensity, driftDensity);
vecAllan = gtsam.TwoStateClockFactor.FromAllan( ...
    0, 1, dt, whiteFreq, randomWalkFreq);
scalarSpectral = gtsam.TwoStateClockFactorScalar( ...
    2, 3, 4, 5, dt, biasDensity, driftDensity);
scalarAllan = gtsam.TwoStateClockFactorScalar.FromAllan( ...
    2, 3, 4, 5, dt, whiteFreq, randomWalkFreq);

values = gtsam.Values;
values.insert(0, prevState);
values.insert(1, currState);
values.insertDouble(2, prevState(1));
values.insertDouble(3, prevState(2));
values.insertDouble(4, currState(1));
values.insertDouble(5, currState(2));

expectedTwiceError = 170.0 / 7.0;
for item = {vecSpectral, vecAllan, scalarSpectral, scalarAllan}
    factor = item{1};
    assert(abs(2.0 * factor.error(values) - expectedTwiceError) < 1e-10);
end
end
