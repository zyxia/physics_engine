use math::{Q, Quat, U, Vec3, contact_jacobian, contact_normal_velocity};

fn main() {
    let q = Q::new(
        Vec3::ZERO,
        Quat::from_rotation_x(std::f64::consts::FRAC_PI_2),
    );
    let u = U {
        linear: Vec3::Y,
        angular: 1.5 * Vec3::Z,
    };
    let h = q.h();
    println!("q (position, wxyz) = {:.4?}", q.to_array());
    println!("u (v, ω) = {:?}", u.to_array());
    println!("H (7×6)");
    for row in h.0 {
        println!("  {row:.4?}");
    }
    println!("qdot = H u = {:.4?}", (h * u).to_array());
    println!("q after 0.01 s = {:.4?}", q.integrate(u, 0.01).to_array());

    // The centers are (0,0,0) and (0,2,0). They share a contact at (1,1,0).
    let (r_a, r_b, n) = (Vec3::X + Vec3::Y, Vec3::X - Vec3::Y, Vec3::Y);
    let b = U::default();
    let j = contact_jacobian(r_a, r_b, n);
    let speed = contact_normal_velocity(r_a, r_b, n, [u, b]);
    println!("J (1×12) = {:?}", j.0[0]);
    println!(
        "Ju = {} m/s, contact normal velocity = {speed} m/s",
        j * [u, b]
    );
    println!("Jᵀλ for λ = 2 N·s = {:?}", j.transpose() * [2.]);
}
