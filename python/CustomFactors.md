# Python CustomFactor callbacks

Use [the CustomFactor guide](../gtsam/nonlinear/doc/CustomFactor.ipynb) to
define a residual and its Jacobians in Python. The
[1D sensor fusion example](gtsam/examples/nonlinear/CustomFactorExample.ipynb)
shows a complete graph and optimizer run.

## Treat callback Values as read-only and temporary

The `values` argument to a Python error callback or parameter VJP is a
**borrowed** `gtsam.Values`: GTSAM passes the actual C++ state being evaluated
without copying it. Python exposes the usual mutating methods, but calling
them would change the state that GTSAM and other factors are using. Read from
`values` only; write Jacobian blocks to `H` when requested.

Do not save the borrowed object in a global, closure, object attribute, or
background job. A Python reference does not extend the C++ state's lifetime.
Using that object after the callback returns can access freed memory and crash
the process. If a callback previously relied on an implicit copy, make the copy
explicit before mutating or retaining it. For example, while still in the
callback:

```python
position = values.atVector(key).copy()  # Keep just the data you need.
snapshot = gtsam.Values(values)         # Copy the whole state only if needed.
```

Assigning `snapshot = values` only creates another reference to the same
borrowed object. The [MATLAB guide](../matlab/README.md#matlab-customfactor-user-guide)
describes the same contract for MATLAB callbacks.
