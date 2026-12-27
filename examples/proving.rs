use factor_graph_core::{Between, Graph, Pose2, Prior};
fn main() {
    // 20-pose ring, odometry biased +2cm/step, loop closure at the end.
    let n = 20usize;
    let truth: Vec<Pose2> = (0..n)
        .map(|i| {
            let a = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
            Pose2::new(
                5.0 * a.cos(),
                5.0 * a.sin(),
                a + std::f64::consts::FRAC_PI_2,
            )
        })
        .collect();
    let mut g = Graph::new();
    for (i, p) in truth.iter().enumerate() {
        g.add_pose(Pose2::new(p.x + 0.02 * i as f64, p.y, p.theta));
    }
    g.add_prior(Prior {
        pose: 0,
        measured: truth[0],
        sigma: [0.01, 0.01, 0.01],
    });
    for i in 0..n {
        let j = (i + 1) % n;
        let rel = truth[i].between(&truth[j]);
        g.add_between(Between {
            from: i,
            to: j,
            measured: Pose2::new(rel.x + 0.02, rel.y, rel.theta),
            sigma: [0.05, 0.05, 0.05],
        });
    }
    let dead_reckoning_err = {
        let p = g.pose(n - 1);
        (p.x - truth[n - 1].x).hypot(p.y - truth[n - 1].y)
    };
    let cert = g.optimize(50);
    let mut max_err = 0.0f64;
    for (i, t) in truth.iter().enumerate() {
        let p = g.pose(i);
        max_err = max_err.max((p.x - t.x).hypot(p.y - t.y));
    }
    println!("poses={n}");
    println!("initial_chi2={:.4}", cert.initial_chi2);
    println!("final_chi2={:.6}", cert.final_chi2);
    println!("iterations={}", cert.iterations);
    println!("gradient_norm={:.3e}", cert.gradient_norm);
    println!("converged={}", cert.converged);
    println!("max_pose_error_m={max_err:.4}");
    println!("initial_guess_last_pose_error_m={dead_reckoning_err:.4}");
}
