# factor-graph-core

Pose-graph optimization with a certificate you can check, in zero
dependencies. The GTSAM/g2o idea — variables plus measurement factors,
minimize total chi-squared — reduced to the auditable core: 2-D poses,
prior and between factors, dense Gauss-Newton, and a returned
`Certificate { initial_chi2, final_chi2, iterations, gradient_norm,
converged }`. If the gradient norm at the answer is not near zero, the
crate says so instead of asking you to trust it.

Scope: 2-D pose-graph optimization (robotics). "Factor graph" here is the
GTSAM/g2o sense — variables and measurement factors over poses — not a
causal graph and not a probabilistic-graph-inference library.

Install: `cargo add factor-graph-core`. Library crate (no CLI binary).
API docs: <https://docs.rs/factor-graph-core>.

## Thesis

Estimation is crowded; *checkable claims about estimation* are not.
A factor graph optimizer that returns only poses asks for trust. One that
returns chi-squared before/after and the gradient norm at its answer can
be audited by a caller who never reads the solver.

## Quick start

```rust
use factor_graph_core::{Between, Graph, Pose2, Prior};
let mut g = Graph::new();
let a = g.add_pose(Pose2::new(0.0, 0.0, 0.0));
let b = g.add_pose(Pose2::new(0.9, 0.1, 0.0));
g.add_prior(Prior { pose: a, measured: Pose2::new(0.0, 0.0, 0.0), sigma: [0.01, 0.01, 0.01] });
g.add_between(Between { from: a, to: b, measured: Pose2::new(1.0, 0.0, 0.0), sigma: [0.1, 0.1, 0.1] });
let cert = g.optimize(50);
assert!(cert.final_chi2 < cert.initial_chi2);
```

## Theory in one paragraph

Each factor contributes a whitened residual `r = (predicted - measured) /
sigma` (angle differences wrapped to `(-pi, pi]`). The objective is
`chi2 = sum r^2`. Gauss-Newton linearizes `r(x + dx) ~ r + J dx` and
solves `(J^T J + 1e-9 I) dx = -J^T r` densely, iterating to a stationary
point. The Jacobian here is numeric (central differences): slower than
analytic, but the residual definition is the single source of truth, so
the certificate cannot drift from the model. A graph with only between
factors has gauge freedom (the whole trajectory can rigidly move);
add a prior to fix the frame, or read only relative poses.

## Measured worked example

`cargo run --example proving` — 20-pose ring of radius 5 m, odometry
biased +2 cm per step, one loop closure. Numbers measured on ProArt
(x86_64) and Thor (aarch64), identical to the printed precision; see
`docs/PROVING-GROUND.md` for the captured output. The honest loss: with
a gross outlier factor and no robust kernel, chi-squared stays large
(>100 in the test) and poses are pulled — that is documented behavior,
not hidden: the certificate exposes it, a Huber kernel is future work.

## When NOT to use this (near-miss routing)

- Full SLAM (landmarks, data association, 3-D, IMU preintegration):
  use a real system (GTSAM, g2o, basalt); this crate will not grow one.
- Thousands of poses: dense normal equations are cubic. You need a
  sparse solver; this crate's limit is hundreds of poses.
- Outlier-heavy measurements: no robust kernel yet. If you cannot
  pre-filter, do not use this and hope.
- General nonlinear least squares over arbitrary variables: this is
  poses-only by design; `mpc-certified` covers box-QP control,
  `sindy-core` covers dynamics identification.

## Goes with

`rational-rotations` (exact SO(2)/SO(3) when drift must be zero),
`sensor-geometry` (where the measurements come from),
`certified-spectral-gap` (how fast the graph's information mixes),
`obstruction-consensus` (disagreement as cohomology, the same loop
closure read topologically).

## Limitations

2-D only. Dense solver. Numeric Jacobian. No robust kernels, no
covariance output, no incremental smoothing (iSAM). Sigma must be
positive; zero sigma panics as a modeling error.

## Help improve

Highest-value contributions: analytic Jacobians with a parity test
against the numeric ones, a Huber/Cauchy robust kernel that keeps the
certificate honest (report down-weighted factors), sparse Cholesky
behind the same API, and 3-D poses on SO(3) with the same certificate
shape. Open an issue with a failing graph first — a graph this crate
optimizes wrongly is worth more than a feature request.

## References

Dellaert & Kaess, *Factor Graphs for Robot Perception* (2017);
Kümmerle et al., g2o (ICRA 2011); Grisetti et al., g2o tutorial.
License: MIT.
