# Proving ground — factor-graph-core

Measured 2026-12-27 on ProArt (x86_64) and Thor (aarch64): test suite green and example output identical to printed precision on both.

Command: cargo run --example proving

```
poses=20
initial_chi2=65.9777
final_chi2=0.000000
iterations=2
gradient_norm=1.136e-12
converged=true
max_pose_error_m=0.1278
initial_guess_last_pose_error_m=0.3800
```

Losses and limits are stated in the README limitations section and pinned by tests where they are behaviors (outlier chi2, flat extrapolation, sample-based law checking, rho->1 sampling error, minimal ticks, XY-cut geometry assumptions).
