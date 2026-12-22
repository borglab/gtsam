% testChebyshevScenario.m
% Both sample containers describe the same motion at irregular times.
% Author: Frank Dellaert
function testChebyshevScenario
states = gtsam.NavStateSequence;
samples = std.vectorGal3;
for t = [0, 0.3, 2]
    rotation = gtsam.Rot3.Rz(t / 2);
    position = [0; 0; t^2];
    velocity = [0; 0; 2*t];
    states.emplace(t, gtsam.NavState(rotation, position, velocity));
    samples.push_back(gtsam.Gal3(rotation, position, velocity, t));
end
assert(states.size() == 3 && samples.size() == 3);
assert(norm(states.at(0.3).velocity() - samples.at(1).velocity()) < 1e-10);
curves = {gtsam.ChebyshevScenario(states), gtsam.ChebyshevScenario(samples)};
clear states samples
for i = 1:numel(curves)
    curve = curves{i};
    assert(curve.duration() == 2);
    assert(norm(curve.pose(0.5).translation() - [0; 0; 0.25]) < 1e-10);
    assert(norm(curve.velocity_n(0.5) - [0; 0; 1]) < 1e-10);
    assert(norm(curve.acceleration_n(0.5) - [0; 0; 2]) < 1e-10);
    assert(norm(curve.omega_b(0.5) - [0; 0; 0.5]) < 1e-10);
    assert(norm(curve.velocity_n(3) - [0; 0; 4]) < 1e-10);
end
end
