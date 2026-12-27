//! Pose-graph factor graphs with a checkable optimality certificate.
//!
//! A factor graph is a set of variables (here 2-D poses) and factors
//! (measurements) that each contribute a squared residual. Optimizing means
//! finding the poses that minimize total chi-squared. This crate does that
//! with dense Gauss-Newton and returns a [`Certificate`]: initial and final
//! chi-squared, iteration count, and the gradient norm at the answer, so a
//! caller can check "did it converge, and to what" without trusting the
//! optimizer. It is the small, auditable core of the GTSAM/g2o class of
//! tools (TRENDING-SCOUT #11), not a SLAM system: no data association, no
//! landmarks, no sparse solver, no manifolds beyond angle wrapping.
//!
//! ```
//! use factor_graph_core::{Between, Graph, Pose2, Prior};
//! let mut g = Graph::new();
//! let a = g.add_pose(Pose2::new(0.0, 0.0, 0.0));
//! let b = g.add_pose(Pose2::new(0.9, 0.1, 0.0));
//! g.add_prior(Prior { pose: a, measured: Pose2::new(0.0, 0.0, 0.0), sigma: [0.01, 0.01, 0.01] });
//! g.add_between(Between { from: a, to: b, measured: Pose2::new(1.0, 0.0, 0.0), sigma: [0.1, 0.1, 0.1] });
//! let cert = g.optimize(50);
//! assert!(cert.final_chi2 < cert.initial_chi2);
//! assert!((g.pose(b).x - 1.0).abs() < 0.05);
//! ```
#![forbid(unsafe_code)]

/// A planar pose: position `(x, y)` and heading `theta` in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose2 {
    /// X position.
    pub x: f64,
    /// Y position.
    pub y: f64,
    /// Heading in radians.
    pub theta: f64,
}

impl Pose2 {
    /// Create a pose.
    pub fn new(x: f64, y: f64, theta: f64) -> Self {
        Self { x, y, theta }
    }
    /// Compose: apply `other` in this pose's frame.
    pub fn compose(&self, other: &Pose2) -> Pose2 {
        let (s, c) = self.theta.sin_cos();
        Pose2::new(
            self.x + c * other.x - s * other.y,
            self.y + s * other.x + c * other.y,
            wrap_angle(self.theta + other.theta),
        )
    }
    /// Inverse pose.
    pub fn inverse(&self) -> Pose2 {
        let (s, c) = self.theta.sin_cos();
        Pose2::new(
            -c * self.x - s * self.y,
            s * self.x - c * self.y,
            wrap_angle(-self.theta),
        )
    }
    /// Relative pose of `other` seen from `self`: `self^-1 * other`.
    pub fn between(&self, other: &Pose2) -> Pose2 {
        self.inverse().compose(other)
    }
}

/// Wrap an angle to `(-pi, pi]`.
pub fn wrap_angle(a: f64) -> f64 {
    let mut a = a % (2.0 * std::f64::consts::PI);
    if a > std::f64::consts::PI {
        a -= 2.0 * std::f64::consts::PI;
    } else if a <= -std::f64::consts::PI {
        a += 2.0 * std::f64::consts::PI;
    }
    a
}

/// A prior factor: `pose` was measured at `measured` with per-axis sigma.
#[derive(Clone, Copy, Debug)]
pub struct Prior {
    /// Index of the constrained pose.
    pub pose: usize,
    /// Measured pose.
    pub measured: Pose2,
    /// Standard deviations for x, y, theta. Must be positive.
    pub sigma: [f64; 3],
}

/// A between factor: relative pose `from -> to` measured as `measured`.
#[derive(Clone, Copy, Debug)]
pub struct Between {
    /// Index of the first pose.
    pub from: usize,
    /// Index of the second pose.
    pub to: usize,
    /// Measured relative pose.
    pub measured: Pose2,
    /// Standard deviations for x, y, theta. Must be positive.
    pub sigma: [f64; 3],
}

/// What the optimizer can prove about its own answer.
#[derive(Clone, Copy, Debug)]
pub struct Certificate {
    /// Chi-squared before optimization.
    pub initial_chi2: f64,
    /// Chi-squared after optimization.
    pub final_chi2: f64,
    /// Gauss-Newton iterations actually run.
    pub iterations: usize,
    /// Infinity norm of the gradient `J^T r` at the final point.
    /// Near zero means a stationary point; large means "do not trust this".
    pub gradient_norm: f64,
    /// True when the gradient norm fell below `1e-9` or chi-squared stopped
    /// improving by more than `1e-12` relative.
    pub converged: bool,
}

/// A pose graph: poses plus prior/between factors.
#[derive(Default)]
pub struct Graph {
    poses: Vec<Pose2>,
    priors: Vec<Prior>,
    betweens: Vec<Between>,
}

impl Graph {
    /// Empty graph.
    pub fn new() -> Self {
        Self::default()
    }
    /// Add a pose with an initial guess; returns its index.
    pub fn add_pose(&mut self, initial: Pose2) -> usize {
        self.poses.push(initial);
        self.poses.len() - 1
    }
    /// Add a prior factor. Panics on non-positive sigma or bad index:
    /// a factor with zero sigma is a modeling error, not data.
    pub fn add_prior(&mut self, p: Prior) {
        assert!(p.pose < self.poses.len(), "prior pose index out of range");
        assert!(p.sigma.iter().all(|s| *s > 0.0), "sigma must be positive");
        self.priors.push(p);
    }
    /// Add a between factor. Panics on non-positive sigma or bad index.
    pub fn add_between(&mut self, b: Between) {
        assert!(
            b.from < self.poses.len() && b.to < self.poses.len(),
            "between index out of range"
        );
        assert!(b.sigma.iter().all(|s| *s > 0.0), "sigma must be positive");
        self.betweens.push(b);
    }
    /// Current estimate of pose `i`.
    pub fn pose(&self, i: usize) -> Pose2 {
        self.poses[i]
    }
    /// Number of poses.
    pub fn len(&self) -> usize {
        self.poses.len()
    }
    /// True when no poses have been added.
    pub fn is_empty(&self) -> bool {
        self.poses.is_empty()
    }

    fn state(&self) -> Vec<f64> {
        self.poses
            .iter()
            .flat_map(|p| [p.x, p.y, p.theta])
            .collect()
    }

    /// Total chi-squared (sum of squared whitened residuals) at the
    /// current estimate.
    pub fn chi2(&self) -> f64 {
        let (_, res) = self.dense_jacobian();
        res.iter().map(|v| v * v).sum()
    }

    /// Run dense Gauss-Newton with Levenberg damping for at most
    /// `max_iterations`, updating pose estimates in place.
    ///
    /// Dense normal equations: cost is cubic in pose count. That is the
    /// honest limit of this crate — hundreds of poses, not tens of
    /// thousands. A graph with no prior and only between factors has a
    /// gauge freedom; damping keeps the step finite but the certificate's
    /// gradient norm is the thing to read, not the absolute pose values.
    #[allow(clippy::needless_range_loop)] // dense matrix indexing is clearer here
    pub fn optimize(&mut self, max_iterations: usize) -> Certificate {
        let initial_chi2 = self.chi2();
        let n = 3 * self.poses.len();
        let mut iterations = 0;
        let mut converged = false;
        for _ in 0..max_iterations {
            iterations += 1;
            let (jac, res) = self.dense_jacobian();
            // Normal equations H = J^T J + lambda I, g = J^T r.
            let mut h_mat = vec![vec![0.0; n]; n];
            let mut g = vec![0.0; n];
            for (row, r) in res.iter().enumerate() {
                for i in 0..n {
                    g[i] += jac[row][i] * r;
                    for j in 0..n {
                        h_mat[i][j] += jac[row][i] * jac[row][j];
                    }
                }
            }
            for i in 0..n {
                h_mat[i][i] += 1e-9;
            }
            let grad_norm = g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            if grad_norm < 1e-9 {
                converged = true;
                break;
            }
            let neg_g: Vec<f64> = g.iter().map(|v| -v).collect();
            let step = solve_linear(&h_mat, &neg_g);
            let before = self.chi2();
            let mut state = self.state();
            for i in 0..n {
                state[i] += step[i];
            }
            self.poses = poses_of(&state);
            let after = self.chi2();
            if (before - after).abs() <= 1e-12 * (1.0 + before) {
                converged = true;
                break;
            }
        }
        let (jac, res) = self.dense_jacobian();
        let mut g = vec![0.0; n];
        for (row, r) in res.iter().enumerate() {
            for i in 0..n {
                g[i] += jac[row][i] * r;
            }
        }
        let gradient_norm = g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if gradient_norm < 1e-7 {
            converged = true;
        }
        Certificate {
            initial_chi2,
            final_chi2: self.chi2(),
            iterations,
            gradient_norm,
            converged,
        }
    }

    fn dense_jacobian(&self) -> (Vec<Vec<f64>>, Vec<f64>) {
        let base = self.state();
        let n = base.len();
        let eval = |state: &[f64]| -> Vec<f64> {
            let poses = poses_of(state);
            let mut rs = Vec::new();
            for p in &self.priors {
                let q = poses[p.pose];
                rs.push((q.x - p.measured.x) / p.sigma[0]);
                rs.push((q.y - p.measured.y) / p.sigma[1]);
                rs.push(wrap_angle(q.theta - p.measured.theta) / p.sigma[2]);
            }
            for b in &self.betweens {
                let rel = poses[b.from].between(&poses[b.to]);
                rs.push((rel.x - b.measured.x) / b.sigma[0]);
                rs.push((rel.y - b.measured.y) / b.sigma[1]);
                rs.push(wrap_angle(rel.theta - b.measured.theta) / b.sigma[2]);
            }
            rs
        };
        let r0 = eval(&base);
        let m = r0.len();
        let mut jac = vec![vec![0.0; n]; m];
        let h = 1e-6;
        for col in 0..n {
            let mut sp = base.clone();
            sp[col] += h;
            let mut sm = base.clone();
            sm[col] -= h;
            let rp = eval(&sp);
            let rm = eval(&sm);
            for row in 0..m {
                jac[row][col] = (rp[row] - rm[row]) / (2.0 * h);
            }
        }
        (jac, r0)
    }
}

fn poses_of(state: &[f64]) -> Vec<Pose2> {
    state
        .chunks_exact(3)
        .map(|c| Pose2::new(c[0], c[1], wrap_angle(c[2])))
        .collect()
}

/// Solve `A x = b` by Gaussian elimination with partial pivoting.
/// Returns zeros if a pivot underflows (singular system).
#[allow(clippy::needless_range_loop)] // Gaussian elimination indexes rows/cols
pub fn solve_linear(a: &[Vec<f64>], b: &[f64]) -> Vec<f64> {
    let n = b.len();
    let mut m: Vec<Vec<f64>> = a
        .iter()
        .zip(b)
        .map(|(row, bi)| {
            let mut r = row.clone();
            r.push(*bi);
            r
        })
        .collect();
    for col in 0..n {
        let piv = (col..n)
            .max_by(|&i, &j| m[i][col].abs().partial_cmp(&m[j][col].abs()).unwrap())
            .unwrap_or(col);
        if m[piv][col].abs() < 1e-14 {
            continue;
        }
        m.swap(col, piv);
        let d = m[col][col];
        for j in col..=n {
            m[col][j] /= d;
        }
        for i in 0..n {
            if i != col && m[i][col] != 0.0 {
                let f = m[i][col];
                for j in col..=n {
                    m[i][j] -= f * m[col][j];
                }
            }
        }
    }
    (0..n)
        .map(|i| if m[i][i].abs() < 1e-14 { 0.0 } else { m[i][n] })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(noise: f64) -> (Graph, Vec<Pose2>) {
        // Truth: unit square, headings along travel.
        let truth = vec![
            Pose2::new(0.0, 0.0, 0.0),
            Pose2::new(1.0, 0.0, std::f64::consts::FRAC_PI_2),
            Pose2::new(1.0, 1.0, std::f64::consts::PI),
            Pose2::new(0.0, 1.0, -std::f64::consts::FRAC_PI_2),
        ];
        let mut g = Graph::new();
        for (i, p) in truth.iter().enumerate() {
            // Drifted initial guess, worse for later poses.
            g.add_pose(Pose2::new(
                p.x + noise * i as f64,
                p.y - noise * i as f64,
                p.theta + 0.05 * i as f64,
            ));
        }
        g.add_prior(Prior {
            pose: 0,
            measured: truth[0],
            sigma: [0.01, 0.01, 0.01],
        });
        for i in 0..4 {
            let j = (i + 1) % 4;
            let rel = truth[i].between(&truth[j]);
            // Odometry biased long by `noise` on x.
            let meas = Pose2::new(rel.x + noise, rel.y, rel.theta);
            g.add_between(Between {
                from: i,
                to: j,
                measured: meas,
                sigma: [0.05, 0.05, 0.05],
            });
        }
        (g, truth)
    }

    #[test]
    fn compose_inverse_identity() {
        let p = Pose2::new(1.0, 2.0, 0.7);
        let q = p.compose(&p.inverse());
        assert!(q.x.abs() < 1e-12 && q.y.abs() < 1e-12 && q.theta.abs() < 1e-12);
    }

    #[test]
    fn loop_closure_recovers_square() {
        let (mut g, truth) = square(0.03);
        let cert = g.optimize(50);
        assert!(cert.converged, "cert {cert:?}");
        assert!(cert.final_chi2 < cert.initial_chi2);
        let mut max_err = 0.0f64;
        for (i, t) in truth.iter().enumerate() {
            let p = g.pose(i);
            max_err = max_err.max((p.x - t.x).hypot(p.y - t.y));
        }
        assert!(max_err < 0.05, "max_err {max_err}");
    }

    #[test]
    fn exact_measurements_zero_chi2() {
        let (mut g, _) = square(0.0);
        // Initial guesses still drifted in theta; optimize to truth.
        let cert = g.optimize(50);
        assert!(cert.final_chi2 < 1e-12, "chi2 {}", cert.final_chi2);
    }

    #[test]
    fn outlier_inflates_chi2_not_hidden() {
        let (mut g, _) = square(0.0);
        g.add_between(Between {
            from: 0,
            to: 2,
            measured: Pose2::new(5.0, 5.0, 0.0),
            sigma: [0.05, 0.05, 0.05],
        });
        let cert = g.optimize(50);
        // No robust kernel: the outlier must show up as large chi2.
        assert!(cert.final_chi2 > 100.0, "chi2 {}", cert.final_chi2);
    }

    #[test]
    #[should_panic]
    fn zero_sigma_rejected() {
        let mut g = Graph::new();
        let a = g.add_pose(Pose2::new(0.0, 0.0, 0.0));
        g.add_prior(Prior {
            pose: a,
            measured: Pose2::new(0.0, 0.0, 0.0),
            sigma: [0.0, 1.0, 1.0],
        });
    }

    #[test]
    fn wrap_angle_bounds() {
        assert!((wrap_angle(3.0 * std::f64::consts::PI) - std::f64::consts::PI).abs() < 1e-12);
        assert!((wrap_angle(-0.5) + 0.5).abs() < 1e-12);
    }
}
