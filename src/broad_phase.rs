use crate::{
    Vec3,
    world::{BodyId, ColliderId},
};
#[derive(Clone, Copy, Debug)]
pub struct Proxy {
    pub id: ColliderId,
    pub body: BodyId,
    pub min: Vec3,
    pub max: Vec3,
    pub dynamic: bool,
    pub group: u32,
    pub mask: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Pair(pub ColliderId, pub ColliderId);
impl Pair {
    pub fn new(a: ColliderId, b: ColliderId) -> Self {
        if a < b { Self(a, b) } else { Self(b, a) }
    }
}
pub fn eligible(a: &Proxy, b: &Proxy) -> bool {
    a.body != b.body && (a.dynamic || b.dynamic) && a.group & b.mask != 0 && b.group & a.mask != 0
}
pub fn overlaps(a: &Proxy, b: &Proxy) -> bool {
    a.min.cmple(b.max).all() && b.min.cmple(a.max).all()
}
pub trait BroadPhase {
    fn name(&self) -> &str;
    /// Append conservative candidate pairs to `out` using the supplied collider IDs.
    /// False positives are allowed; eligible AABB overlaps must not be missed.
    /// CollisionPipeline clears, filters, canonicalizes, sorts, and deduplicates output.
    fn candidates(&mut self, proxies: &[Proxy], out: &mut Vec<Pair>);
}
#[derive(Default)]
pub struct BruteForce;
impl BroadPhase for BruteForce {
    fn name(&self) -> &str {
        "nxn"
    }
    fn candidates(&mut self, p: &[Proxy], out: &mut Vec<Pair>) {
        for (i, a) in p.iter().enumerate() {
            for b in &p[i + 1..] {
                if eligible(a, b) && overlaps(a, b) {
                    out.push(Pair::new(a.id, b.id));
                }
            }
        }
    }
}
/// Single-axis sweep with a complete rebuild each query; no incremental endpoint cache.
#[derive(Default)]
pub struct SweepAndPrune {
    order: Vec<usize>,
}
impl BroadPhase for SweepAndPrune {
    fn name(&self) -> &str {
        "sap"
    }
    fn candidates(&mut self, p: &[Proxy], out: &mut Vec<Pair>) {
        self.order.clear();
        self.order.extend(0..p.len());
        self.order.sort_unstable_by(|&i, &j| {
            p[i].min
                .x
                .total_cmp(&p[j].min.x)
                .then(p[i].id.cmp(&p[j].id))
        });
        for (i, &ai) in self.order.iter().enumerate() {
            let a = &p[ai];
            for &bi in &self.order[i + 1..] {
                let b = &p[bi];
                if b.min.x > a.max.x {
                    break;
                }
                if eligible(a, b) && overlaps(a, b) {
                    out.push(Pair::new(a.id, b.id));
                }
            }
        }
    }
}
