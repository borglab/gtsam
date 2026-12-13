% MATLAB measurement vectors can be passed to either form of each factor.
function testBatchedGnss
origin = zeros(3, 1);
satellite = [0; 0; 10];
huber = gtsam.noiseModel.mEstimator.Huber(1.345);
key = gtsam.symbol('x', uint64(2^40 + 17));

ranges = std.vectorPseudorangeMeasurement;
ranges.push_back(gtsam.PseudorangeMeasurement(9, satellite));
ranges.push_back(gtsam.PseudorangeMeasurement(12, satellite));
assert(ranges.at(0).equals(ranges.at(0), 1e-9));
rangeFactor = gtsam.PseudorangeFactor(key, 2, ranges, huber);
assert(rangeFactor.keys().front() == key);
rangeArm = gtsam.PseudorangeFactorArm(1, 2, origin, ranges);
clear ranges
assert(isequal(rangeFactor.evaluateError(origin, 0), [1; -2]));
assert(isequal(rangeArm.evaluateError(gtsam.Pose3(), 0), [1; -2]));

rates = std.vectorDopplerMeasurement;
rates.push_back(gtsam.DopplerMeasurement(2, 0.5, satellite, origin, origin));
rateFactor = gtsam.DopplerFactor(1, 2, 3, 1, rates);
rateArm = gtsam.DopplerFactorArm(0, 1, 2, 3, origin, origin, 1, rates, huber);
assert(rateFactor.size() == 3 && rateFactor.dim() == 1);
assert(rateFactor.evaluateError(origin, 0, 0) == 1);
assert(rateArm.evaluateError(gtsam.Pose3(), origin, 0, 0) == 1);

reference = gtsam.DopplerMeasurement(1, 0.5, satellite, origin, origin);
pairs = std.vectorSingleDifferenceDopplerMeasurement;
pairs.push_back(gtsam.SingleDifferenceDopplerMeasurement(rates.at(0), reference));
sd = gtsam.SingleDifferenceDopplerFactor(key, pairs);
assert(sd.evaluateError(origin) == 0.5);
end
