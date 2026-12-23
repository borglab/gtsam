% Check GPS states and lock intervals across the shared MATLAB wrapper.
function testGnssScenarioRunner
gps = gtsam.GnssConstellation(42, 0);
gps.addGps();
gps.addGalileo(0.4, [0.1; 0.1; 0.1]);
% A scalar phase shifts all three planes by the same angle.
galileo = gtsam.GnssConstellation(42, 0);
galileo.addGalileo(0.4, 0.1);
for slot = [0, 8, 16]
    assert(isequal(gps.satellite(24 + slot, 0).position, ...
                   galileo.satellite(slot, 0).position));
end
frame = gtsam.Pose3(gtsam.Rot3(), [0; 0; 6356752]);
assert(gps.size() == 48);
assert(gps.elevation(frame, 1, 0) > 0);
params = gtsam.GnssSimulationParams();
params.sigmaCode = 0.3;
assert(params.sigmaReceiverCodeBias == 1);
assert(params.sigmaInterSystemBias == 2);
assert(params.ionosphereRandomWalk == 0.01);
params.ionosphereRandomWalk = 0;
params.sigmaReceiverCodeBias = 2;
atlanta = gtsam.GnssScenarioRunner.Atlanta(3, 10, 42, params);
origin = gtsam.gnss.ecefFromLla(33.7756, -84.3963, 290);
rotation = gtsam.gnss.enuRotationFromEcef(33.7756, -84.3963);
assert(norm(atlanta.enuFrame().translation() - origin) < 1e-8);
assert(atlanta.satelliteCount() == 7);
samples = atlanta.simulate(42);
rover = samples.receiver(1, 0).position;
local = gtsam.gnss.enuFromEcef(rover, origin, rotation);
assert(norm(local - [120; -42.5; 4]) < 1e-8);
assert(norm(gtsam.gnss.ecefFromEnu(local, origin, rotation) - rover) < 1e-8);
trajectory = [origin'; rover'];
enu = gtsam.gnss.enuFromEcef(trajectory, origin, rotation);
assert(norm(enu - [zeros(1, 3); local']) < 1e-8);
assert(norm(gtsam.gnss.ecefFromEnu(enu, origin, rotation) - trajectory) < 1e-8);

runner = gtsam.GnssScenarioRunner(gps, frame, 6, 0.2, params);
runner.addSatellite(1);
runner.addSatellite(25, gtsam.GnssBand.E5a);
runner.addSatellite(25, gtsam.GnssBand.E1);
motion = gtsam.ConstantTwistScenario([0; 0; 0.1], [1; 0; 0]);
r = runner.addAntenna(motion, [0; 1; 0]);
clear motion
runner.addSlip(r, 1, 2, -5);
runner.addDropout(r, 1, 3, 4);
runner.addDropout(r, 25, 3, 4, gtsam.GnssBand.E5a);
data = runner.simulate(7);
clear runner
assert(r == 1);
assert(norm(data.receiver(r, 0).position - [0; 1; 6356752]) < 1e-9);
assert(norm(data.receiver(r, 0).velocity - [0.9; 0; 0]) < 1e-9);
assert(norm(data.satellite(1, 2).position - gps.satellite(1, 0.4).position) < 1e-9);
assert(gps.system(25) == gtsam.GnssSystem.Galileo);
assert(gps.bandCount(25) == 5);
assert(gtsam.GnssConstellation.frequency(gtsam.GnssBand.E5a) == 1176.45e6);
assert(~data.hasObservation(r, 25, 3, gtsam.GnssBand.E5a));
assert(data.hasObservation(r, 25, 3, gtsam.GnssBand.E1));
assert(data.truth(r, 1, 0, gtsam.GnssBand.L1).interSystemBias == 0);
isb = data.truth(r, 25, 0, gtsam.GnssBand.E1).interSystemBias;
assert(isb ~= 0);
assert(data.truth(r, 25, 5, gtsam.GnssBand.E5a).interSystemBias == isb);
for band = [gtsam.GnssBand.L1, gtsam.GnssBand.L2, gtsam.GnssBand.L5]
    obs = data.observation(r, 1, 1, band);
    assert(obs.phase == data.observation(r, 1, 1, band).phase);
    assert(isfinite(obs.rangeRate));
    assert(~data.hasObservation(r, 1, 3, band));
    assert(data.hasObservation(0, 1, 3, band));
    before = data.truth(r, 1, 1, band);
    after = data.truth(r, 1, 2, band);
    assert(double(after.integerAmbiguity) - double(before.integerAmbiguity) == -5);
    assert(abs(after.ambiguity() - before.ambiguity() + 5) < 1e-10);
    assert(data.truth(r, 1, 5, band).arc == 2);
    assert(before.ionosphere == after.ionosphere);
    assert(before.ionosphere == data.truth(r, 1, 5, band).ionosphere);
    assert(before.receiverCodeBias == after.receiverCodeBias);
    assert(before.receiverCodeBias == data.truth(r, 1, 5, band).receiverCodeBias);
    if band == gtsam.GnssBand.L1
        assert(before.receiverCodeBias == 0);
    else
        assert(before.receiverCodeBias ~= 0);
    end
end

% Use the sampled code in a factor with a key beyond double precision.
key = gtsam.symbol('x', uint64(2^40 + 17));
sat = data.satellite(1, 1);
factor = gtsam.PseudorangeFactor(key, 0);
factor.add(gtsam.gnss.Pseudorange(sat.position, sat.clockBias), obs.code, params.sigmaCode);
values = gtsam.Values();
values.insertPoint3(key, data.receiver(r, 1).position);
values.insertDouble(0, data.receiver(r, 1).clockBias);
assert(isfinite(factor.error(values)));
end
