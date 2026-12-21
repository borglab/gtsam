% Verify the Chebyshev constructor and inherited Scenario methods.
function testChebyshevScenario
poses = gtsam.Pose3Vector;
for t = [0, 1, 2]
    poses.push_back(gtsam.Pose3(gtsam.Rot3.Rz(t / 2), [t^2; 0; 0]));
end
curve = gtsam.ChebyshevScenario(0, 2, poses);
clear poses
assert(curve.duration() == 2);
assert(norm(curve.pose(0.5).translation() - [0.25; 0; 0]) < 1e-10);
assert(norm(curve.velocity_n(0.5) - [1; 0; 0]) < 1e-10);
assert(norm(curve.acceleration_n(0.5) - [2; 0; 0]) < 1e-10);
assert(norm(curve.omega_b(0.5) - [0; 0; 0.5]) < 1e-10);
assert(norm(curve.velocity_n(3) - [4; 0; 0]) < 1e-10);
end
