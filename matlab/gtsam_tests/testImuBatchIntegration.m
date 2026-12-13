% Batch IMU integration matches the per-sample loop for full real input and
% rejects sparse or complex input before integrating anything.
function testImuBatchIntegration
import gtsam.*
bias = imuBias.ConstantBias();
params = PreintegrationCombinedParams.MakeSharedU(9.81);
backends = {@PreintegratedImuMeasurements, ...
            @PreintegratedImuMeasurementsManifold, ...
            @PreintegratedImuMeasurementsTangent, ...
            @PreintegratedImuMeasurementsLieGroup, ...
            @PreintegratedImuMeasurementsG, ...
            @PreintegratedCombinedMeasurements, ...
            @PreintegratedCombinedMeasurementsManifold, ...
            @PreintegratedCombinedMeasurementsLieGroup, ...
            @PreintegratedCombinedMeasurementsG};
accelerations = [.7, .6, .8; -.2, -.1, -.3; 2, 2.1, 1.9];
angularVelocities = [.3, .2, .1; .2, .3, .4; -.4, -.3, -.2];
timeSteps = [.05, .04, .06];
% Each batch has one sparse or complex argument. sparse(3, 3) stores a single
% value, so reading it as a full 3 x 3 matrix would read past its storage.
invalid = {{sparse(3, 3), angularVelocities, timeSteps}, ...
           {accelerations, sparse(3, 3), timeSteps}, ...
           {accelerations, angularVelocities, sparse(timeSteps)}, ...
           {complex(accelerations), angularVelocities, timeSteps}, ...
           {accelerations, complex(angularVelocities), timeSteps}, ...
           {accelerations, angularVelocities, timeSteps + .01i}};
for i = 1:numel(backends)
    expected = backends{i}(params, bias);
    for j = 1:numel(timeSteps)
        expected.integrateMeasurement(accelerations(:, j), ...
                                      angularVelocities(:, j), timeSteps(j));
    end
    pim = backends{i}(params, bias);
    pim.integrateMeasurements(accelerations, angularVelocities, timeSteps);
    assert(pim.equals(expected, 1e-12));
    % Rejected batches leave the populated estimate unchanged.
    for k = 1:numel(invalid)
        args = invalid{k};
        assertThrows(@() pim.integrateMeasurements(args{:}));
        assert(pim.equals(expected, 1e-12));
    end
end
end

function assertThrows(operation)
% The wrapper must reject the input instead of converting it.
threw = false;
try
    operation();
catch
    threw = true;
end
assert(threw, 'Expected the sparse or complex batch to throw.');
end
