# CONTRACT — factor-graph-core

- **Does:** 2-D pose-graph Gauss-Newton (prior + between factors) returning
  a convergence certificate (chi2 before/after, iterations, gradient norm).
- **Inputs:** poses with initial guesses; factors with positive sigma.
  Zero/negative sigma and out-of-range indices panic (modeling errors).
- **Outputs:** optimized poses in place; `Certificate`. `converged=false`
  or large `gradient_norm` means do not trust the poses.
- **Guarantees:** chi2 is exactly the sum of squared whitened residuals as
  defined in the README; angle residuals wrapped to (-pi, pi].
- **Non-guarantees:** no global optimum claim (nonconvex), no robustness
  to outliers, no covariance, dense cubic cost in pose count.
- **Determinism:** pure f64 arithmetic, no RNG, no threads; same input,
  same output on x86_64/aarch64 to printed precision.
- **Deps:** zero. `#![forbid(unsafe_code)]`.
