% Regression coverage for the MATLAB CustomFactor bridge. This test checks the
% end-to-end path:
%   MATLAB callback registration -> native factor evaluation -> optimizer use
% and then verifies the registry is cleaned up when MATLAB objects are deleted.

global gtsamCustomFactorCalls;
global gtsamCustomFactorJacobianCalls;
global gtsamCustomFactorSawWrappedInputs;

gtsamCustomFactorCalls = 0;
gtsamCustomFactorJacobianCalls = 0;
gtsamCustomFactorSawWrappedInputs = false;

tol = 1e-9;
key = 42;
target = [3];
initial = gtsam.Values;
initial.insert(key, [0]);

baselineCallbacks = gtsam.customFactorRegistry('count');
model = gtsam.noiseModel.Unit.Create(1);
factor = gtsam.CustomFactor(model, key, @customFactorError);

gtsam.EXPECT('registry create', gtsam.customFactorRegistry('count') == baselineCallbacks + 1);

errorVector = factor.unwhitenedError(initial);
gtsam.EQUALITY('custom residual', [0] - target, errorVector, tol);

% Wrapped overloaded methods still need an explicit lambda in MATLAB.
expected_H = gtsam.numericalDerivative.numericalDerivative11( ...
    @(v) factor.unwhitenedError(v), initial);
actual_H = factor.linearize(initial).jacobian();
gtsam.EQUALITY('custom jacobian', expected_H, actual_H, 1e-5);

graph = gtsam.NonlinearFactorGraph;
graph.add(factor);
optimizer = gtsam.LevenbergMarquardtOptimizer(graph, initial);
result = optimizer.optimize();

gtsam.EQUALITY('custom factor optimize', target, result.atVector(key), 1e-6);
gtsam.EXPECT('callback invoked', gtsamCustomFactorCalls > 0);
gtsam.EXPECT('jacobians requested', gtsamCustomFactorJacobianCalls > 0);
gtsam.EXPECT('wrapped inputs', gtsamCustomFactorSawWrappedInputs);

delete(result);
delete(optimizer);
delete(graph);
delete(factor);
delete(initial);
clear result optimizer graph factor initial;

gtsam.EXPECT('registry cleanup', gtsam.customFactorRegistry('count') == baselineCallbacks);

factor = gtsam.CustomFactor(model, [key], @customFactorError);
gtsam.EXPECT('registry recreate', gtsam.customFactorRegistry('count') == baselineCallbacks + 1);
delete(factor);
clear factor;
gtsam.EXPECT('registry final cleanup', gtsam.customFactorRegistry('count') == baselineCallbacks);

% A graph that outlives its factor must not call a newer factor's callback.
values = gtsam.Values;
countValues = @(this, v) double(v.size());
factor = gtsam.CustomFactor(model, key, countValues);
graph = gtsam.NonlinearFactorGraph;
graph.add(factor);
delete(factor);
factor = gtsam.CustomFactor(model, key, countValues);
message = '';
try
    graph.error(values);
catch exception
    message = exception.message;
end
assert(contains(message, 'callback invocation failed'));
delete(graph);
delete(factor);
delete(values);
assert(gtsam.customFactorRegistry('count') == baselineCallbacks);

% The optional values scope selects which values reach the callback.
values = gtsam.Values;
values.insert(1, [1; 2]);
values.insert(2, [3]);
values.insert(3, [4]);
scopeCases = {{1}, 3; {1, 'all'}, 3; {1, 'factorKeys'}, 1; {1, "factorKeys"}, 1; ...
              {[2 1], 'factorKeys'}, 2; {[1 1], 'factorKeys'}, 1; ...
              {[], 'factorKeys'}, 0; {9}, 3};
for i = 1:size(scopeCases, 1)
    args = scopeCases{i, 1};
    factor = gtsam.CustomFactor(model, args{1}, countValues, args{2:end});
    assert(factor.unwhitenedError(values) == scopeCases{i, 2});
    delete(factor);
end

% Jacobian blocks follow the factor's key order, not the order in Values. The
% residual is one larger if the callback can see key 3.
linearError = @(this, v) deal(3*v.atVector(2) + [4 5]*v.atVector(1) + ...
                              double(v.exists(3)), {3, [4 5]});
for scope = {'all', 'factorKeys'; 24, 23}
    factor = gtsam.CustomFactor(model, [2 1], linearError, scope{1});
    [A, b] = factor.linearize(values).jacobian();
    assert(isequal(A, [3 4 5]) && b == -scope{2});
    delete(factor);
end

% With 'factorKeys', a missing key is reported.
factor = gtsam.CustomFactor(model, 9, countValues, 'factorKeys');
message = '';
try
    factor.unwhitenedError(values);
catch exception
    message = exception.message;
end
assert(contains(message, 'does not exist'));
delete(factor);

% Any other scope is rejected.
identifier = '';
try
    gtsam.CustomFactor(model, 1, countValues, 'other');
catch exception
    identifier = exception.identifier;
end
assert(strcmp(identifier, 'MATLAB:unrecognizedStringChoice'));

delete(values);
assert(gtsam.customFactorRegistry('count') == baselineCallbacks);
