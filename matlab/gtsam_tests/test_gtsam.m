% Test runner script - runs each test 

%% geometry
display 'Starting: testCal3Unified'
testCal3Unified

display 'Starting: testPose2'
testPose2

display 'Starting: testPose3'
testPose3

%% linear
display 'Starting: testKalmanFilter'
testKalmanFilter

display 'Starting: testJacobianFactor'
testJacobianFactor

%% nonlinear
display 'Starting: testValues'
testValues

display 'Starting: testGradients'
testGradients

display 'Starting: testCustomFactor'
testCustomFactor

display 'Starting: testAugmentedLagrangianSolver'
testAugmentedLagrangianSolver

display 'Starting: testQpFormulations'
testQpFormulations

display 'Starting: testLpProblem'
testLpProblem

display 'Starting: testQcqpProblem'
testQcqpProblem

display 'Starting: testMosekSDP'
testMosekSDP

display 'Starting: testFixedLagSmootherRetention'
testFixedLagSmootherRetention

%% navigation
display 'Starting: testRotatingImuCovariance'
testRotatingImuCovariance

display 'Starting: testImuBatchIntegration'
testImuBatchIntegration

display 'Starting: testScenarioRunner'
testScenarioRunner

%% SLAM
display 'Starting: testPriorFactor'
testPriorFactor

%% examples
display 'Starting: testLocalizationExample'
testLocalizationExample

display 'Starting: testOdometryExample'
testOdometryExample

display 'Starting: testPlanarSLAMExample'
testPlanarSLAMExample

display 'Starting: testPose2SLAMExample'
testPose2SLAMExample

display 'Starting: testPose3SLAMExample'
testPose3SLAMExample

display 'Starting: testSFMExample'
testSFMExample

display 'Starting: testStereoVOExample'
testStereoVOExample

display 'Starting: testVisualISAMExample'
testVisualISAMExample

display 'Starting: testProperties'
testProperties

%% MATLAB specific
display 'Starting: testUtilities'
testUtilities

display 'Starting: testNumericalDerivative'
testNumericalDerivative

if(exist('testSerialization.m','file') && ...
   ismethod('gtsam.Pose2', 'string_serialize') && ...
   ismethod('gtsam.Values', 'string_serialize') && ...
   ismethod('gtsam.NonlinearFactorGraph', 'string_serialize'))
    display 'Starting: testSerialization'
    testSerialization
end

% end of tests
display 'Tests complete!'
