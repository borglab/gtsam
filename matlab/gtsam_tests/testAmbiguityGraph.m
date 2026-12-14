% MATLAB AmbiguityGraph construction, container proxies, high-valued keys,
% result lifetimes, and default/explicit LatticeReduction in both overloads.
function testAmbiguityGraph
kN0 = gtsam.symbol('n', uint64(2^40 + 1));
kN1 = gtsam.symbol('n', uint64(2^40 + 2));

edges = std.vectorAmbiguityEdge;
edges.push_back(gtsam.AmbiguityEdge(0, 0, 0, kN0));
edges.push_back(gtsam.AmbiguityEdge(0, 0, 0, kN1));
assert(edges.size() == 2);

ambGraph = gtsam.AmbiguityGraph(edges);
clear edges  % Verify AmbiguityGraph owns its edges independently.

% MATLAB displays an unsuppressed expression through the wrapped print method.
edge = ambGraph.edges().at(0);
assert(edge.key == kN0);
edgeText = evalc('disp(edge)');
assert(contains(edgeText, 'AmbiguityEdge'));
assert(contains(edgeText, sprintf('n%u', 2^40 + 1)));
assert(contains(evalc('disp(ambGraph)'), 'AmbiguityGraph'));

D = ambGraph.cycleBasis();
B = ambGraph.cutBasis();
assert(isequal(size(D), [1, 2]));
assert(isequal(size(B), [1, 2]));
assert(max(abs(D * B')) < 1e-12);

treeIdx = ambGraph.treeEdgeIndices();
assert(treeIdx.size() == 1);
cutFactors = ambGraph.cutSpaceFactors(1.0);
assert(cutFactors.size() == 1);

% Independent parallel ambiguities: N0 ~ N(0.1, 1.0), N1 ~ N(0.2, 4.0).
% Conditioning difference to 0 gives posterior mean 0.12 and variance 0.8.
graph = gtsam.NonlinearFactorGraph;
init = gtsam.Values;
init.insert(kN0, 0.1);
init.insert(kN1, 0.2);
graph.add(gtsam.PriorFactorVector(kN0, 0.1, gtsam.noiseModel.Isotropic.Sigma(1, 1.0)));
graph.add(gtsam.PriorFactorVector(kN1, 0.2, gtsam.noiseModel.Isotropic.Sigma(1, 2.0)));

optimizer = gtsam.GaussNewtonOptimizer(graph, init);
batchEst = optimizer.optimize();

isam = gtsam.ISAM2;
isam.update(graph, init);
isamEst = isam.calculateEstimate();

targetKeys = gtsam.KeyVector;
targetKeys.push_back(kN1);

% Default reduction in both batch and ISAM2 overloads.
resBatch = ambGraph.resolve(graph, batchEst, targetKeys);
resIsam = ambGraph.resolve(isam, isamEst, targetKeys);
assert(contains(evalc('disp(resBatch)'), 'GnssAmbiguityResult'));
assert(abs(resBatch.integerCycles(1) - 0.0) < 1e-12);
assert(abs(resBatch.targetState(1) - 0.12) < 1e-12);
assert(abs(resBatch.targetValues.atVector(kN1) - 0.12) < 1e-12);
assert(abs(resBatch.targetCovariance(1, 1) - 0.8) < 1e-12);
assert(isnan(resBatch.secondSquaredDistance));
assert(abs(resIsam.targetState(1) - 0.12) < 1e-12);
assert(abs(resIsam.targetCovariance(1, 1) - 0.8) < 1e-12);
assert(isnan(resIsam.secondSquaredDistance));

% Explicit computeSecondBest and LatticeReduction in both overloads.
resBatchKZ = ambGraph.resolve(graph, batchEst, targetKeys, true, gtsam.LatticeReduction.KZ);
resIsamLLL = ambGraph.resolve(isam, isamEst, targetKeys, true, gtsam.LatticeReduction.LLL);
assert(isfinite(resBatchKZ.secondSquaredDistance));
assert(resBatchKZ.secondSquaredDistance > resBatchKZ.squaredDistance);
assert(abs(resBatchKZ.targetState(1) - 0.12) < 1e-12);
assert(isfinite(resIsamLLL.secondSquaredDistance));
assert(abs(resIsamLLL.targetState(1) - 0.12) < 1e-12);

% GnssPartialAmbiguityParams LatticeReduction enum read/construct/assign and
% both resolvePartial overloads (batch and ISAM2).
parDefault = gtsam.GnssPartialAmbiguityParams();
assert(parDefault.minFixed == 4);
assert(parDefault.reduction == gtsam.LatticeReduction.MLAMBDA);

parParams = gtsam.GnssPartialAmbiguityParams(0.0, 0.0, 1, gtsam.LatticeReduction.LLL);
assert(parParams.reduction == gtsam.LatticeReduction.LLL);
parParams.reduction = gtsam.LatticeReduction.MLAMBDA;
assert(parParams.reduction == gtsam.LatticeReduction.MLAMBDA);

parBatch = ambGraph.resolvePartial(graph, batchEst, targetKeys, parParams);
parIsam = ambGraph.resolvePartial(isam, isamEst, targetKeys, parParams);
assert(parBatch.fixed);
assert(parBatch.numFixed == 1);
assert(parBatch.numTotal == 1);
assert(abs(parBatch.targetState(1) - 0.12) < 1e-12);
assert(abs(parBatch.targetCovariance(1, 1) - 0.8) < 1e-12);
assert(parIsam.fixed);
assert(parIsam.numFixed == 1);
assert(abs(parIsam.targetState(1) - 0.12) < 1e-12);
assert(abs(parIsam.targetCovariance(1, 1) - 0.8) < 1e-12);

% Verify result lifetime after clearing ambGraph and factor graph.
clear ambGraph graph isam
assert(abs(resBatchKZ.targetState(1) - 0.12) < 1e-12);
assert(abs(resIsamLLL.targetState(1) - 0.12) < 1e-12);
end
