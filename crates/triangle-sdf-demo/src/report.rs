use crate::{IterationStatus, ProjectedGradient};
use std::fmt::Write;

pub fn verdict(pg: &ProjectedGradient) -> &'static str {
    let phi = pg.trace.last().unwrap().phi;
    if phi < 0. {
        "overlap"
    } else if pg.status == IterationStatus::Converged {
        if phi <= 1e-10 {
            "near tangent"
        } else {
            "separated"
        }
    } else if phi == 0. {
        "on surface"
    } else {
        "unresolved"
    }
}

pub fn report(pg: &ProjectedGradient) -> String {
    let last = pg.trace.last().unwrap();
    let mut text = format!(
        "triangle={:?}\nsphere_center={:?}\nsphere_radius={:.17e}\n\
         status={:?}\niterations={}\nverdict={}\n\
         point={:?}\nnormal={:?}\nsphere_point={:?}\n\
         initial_phi={:.17e}\nfinal_phi={:.17e}\nfinal_residual={:.17e}\n",
        pg.triangle.vertices,
        pg.sphere.center,
        pg.sphere.radius,
        pg.status,
        last.k,
        verdict(pg),
        last.point,
        last.normal,
        last.sphere_point,
        pg.trace[0].phi,
        last.phi,
        last.residual
    );
    if last.normal.is_none() {
        text.push_str("At the sphere center the gradient is undefined.\n");
    }
    text.push_str("k phi residual accepted_alpha backtracks x y z nx ny nz\n");
    for s in &pg.trace {
        write!(
            text,
            "{} {:.17e} {:.17e} {:.17e} {} {:.17e} {:.17e} {:.17e} ",
            s.k,
            s.phi,
            s.residual,
            s.step_length,
            s.line_search_steps,
            s.point.x,
            s.point.y,
            s.point.z
        )
        .unwrap();
        if let Some(n) = s.normal {
            writeln!(text, "{:.17e} {:.17e} {:.17e}", n.x, n.y, n.z).unwrap();
        } else {
            text.push_str("- - -\n");
        }
    }
    text
}
