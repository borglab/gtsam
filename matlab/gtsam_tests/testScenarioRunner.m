% Verify angular acceleration and rotating-Earth IMU simulation in MATLAB.
function testScenarioRunner
import gtsam.*
position = [5; 0; 0];
zero = zeros(3, 1);
samples = NavStateSequence;
for t = [0, 0.4, 1]
    samples.emplace(t, NavState(Rot3.Yaw(t^2), position, zero));
end
scenario = ChebyshevScenario(samples);
params = PreintegrationParams.MakeSharedU(10);
params.setOmegaCoriolis([0; 0; 0.2]);
sensorRotation = Rot3.Yaw(pi/2);
params.setBodyPSensor(Pose3(sensorRotation, [1; 0; 0]));
bias = imuBias.ConstantBias();
runner = ScenarioRunner(scenario, params, 1/64, bias);
assert(norm(scenario.alpha_b(0) - [0; 0; 2]) < 1e-10);
assert(norm(runner.actualAngularVelocity(0) - [0; 0; 0.2]) < 1e-10);
assert(norm(runner.actualSpecificForce(0) - ...
    sensorRotation.unrotate([-0.24; 2; 10])) < 1e-10);

stationary = ConstantTwistScenario(zero, zero, Pose3(Rot3(), position));
expected = stationary.navState(1);
errors = zeros(1, 2);
steps = [8, 64];
for i = 1:2
    runner = ScenarioRunner(stationary, params, 1/steps(i), bias);
    predicted = runner.predict(runner.integrate(1, bias, false), bias);
    errors(i) = norm(expected.localCoordinates(predicted));
end
assert(errors(2) < max(errors(1)/4, 1e-9) && errors(2) < 5e-4);

% Exercise the constant-twist interpolation used by the two migrated
% camera/IMU examples, including a turn and a non-identity starting pose.
params = PreintegrationParams.MakeSharedU(9.8);
start = Pose3(Rot3.Yaw(0.3), [10; -2; 1000]);
for step = {Pose3(Rot3(), [10; 0; 0]), ...
            Pose3(Rot3.Yaw(-2*pi/180), [10; 0; 0]), ...
            Pose3(Rot3.Yaw(5*pi/180), [1; 0; 0])}
    twist = Pose3.Logmap(step{1});
    segment = ConstantTwistScenario(twist(1:3), twist(4:6), start);
    runner = ScenarioRunner(segment, params, 1/100, bias);
    assert(segment.pose(1).equals(start.compose(step{1}), 1e-9));
    predicted = runner.predict(runner.integrate(1, bias, false), bias);
    assert(predicted.equals(segment.navState(1), 1e-3));
end
fprintf('ScenarioRunner wrapper tests passed.\n');
end
