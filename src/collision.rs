use crate::{
    SharedShape, Vec3,
    broad_phase::{BroadPhase, Pair, Proxy, eligible},
    world::{BodyId, ColliderId, World},
};
use parry3d_f64::query::{
    ContactManifold, ContactManifoldsWorkspace, DefaultQueryDispatcher, PersistentQueryDispatcher,
};
use std::{collections::BTreeMap, sync::Arc, time::Instant};
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    pub pair: Pair,
    pub a: BodyId,
    pub b: BodyId,
    /// World-space surface points, normal from A toward B, negative separation = penetration.
    pub point_a: Vec3,
    pub point_b: Vec3,
    pub normal: Vec3,
    pub separation: f64,
    pub friction: f64,
    pub restitution: f64,
}
#[derive(Default, Debug, Clone, Copy)]
pub struct CollisionStats {
    pub candidates: usize,
    pub contacts: usize,
    pub unsupported: usize,
    pub broad_ns: u128,
    pub narrow_ns: u128,
}
#[derive(Default)]
struct Cache {
    manifolds: Vec<ContactManifold<(), ()>>,
    workspace: Option<ContactManifoldsWorkspace>,
    // Retaining the shapes makes SharedShape::make_mut use copy-on-write too.
    // A Pair identifies collider slots, not the geometry currently in those slots.
    shapes: Option<(SharedShape, SharedShape)>,
}
impl Cache {
    fn prepare(&mut self, a: &SharedShape, b: &SharedShape) {
        let unchanged = self.shapes.as_ref().is_some_and(|(old_a, old_b)| {
            Arc::ptr_eq(&old_a.0, &a.0) && Arc::ptr_eq(&old_b.0, &b.0)
        });
        if !unchanged {
            *self = Self {
                shapes: Some((a.clone(), b.clone())),
                ..Self::default()
            };
        }
    }
}
/// Shared persistent Parry manifold detection, independent of the chosen solver.
/// Geometry replacement (including SharedShape copy-on-write edits) invalidates the
/// affected cache automatically. Contact data is a snapshot at the last `detect`.
pub struct CollisionPipeline {
    broad: Box<dyn BroadPhase>,
    prediction: f64,
    proxies: Vec<Proxy>,
    pairs: Vec<Pair>,
    cache: BTreeMap<Pair, Cache>,
    pub contacts: Vec<Contact>,
    pub stats: CollisionStats,
}
impl CollisionPipeline {
    pub fn new(broad: Box<dyn BroadPhase>, prediction: f64) -> Self {
        assert!(prediction.is_finite() && prediction >= 0.);
        Self {
            broad,
            prediction,
            proxies: Vec::new(),
            pairs: Vec::new(),
            cache: BTreeMap::new(),
            contacts: Vec::new(),
            stats: CollisionStats::default(),
        }
    }
    pub fn replace_broad_phase(&mut self, broad: Box<dyn BroadPhase>) {
        self.broad = broad;
    }
    pub fn broad_name(&self) -> &str {
        self.broad.name()
    }
    pub fn pairs(&self) -> &[Pair] {
        &self.pairs
    }
    /// Discard persistent manifold history. The next detection starts cold.
    /// Cold and persistent queries can choose different features under deep overlap.
    pub fn reset_cache(&mut self) {
        self.cache.clear();
    }
    /// The one shared narrow-phase, reusable at each solver's chosen phase/substep.
    pub fn detect(&mut self, w: &World) -> &[Contact] {
        self.stats = CollisionStats::default();
        self.proxies.clear();
        let start = Instant::now();
        for (i, c) in w.colliders().iter().enumerate() {
            let aabb = c.shape.compute_aabb(&w.collider_pose(c));
            let margin = Vec3::splat(self.prediction);
            self.proxies.push(Proxy {
                id: ColliderId(i),
                body: c.body,
                min: aabb.mins - margin,
                max: aabb.maxs + margin,
                dynamic: w.body(c.body).is_dynamic(),
                group: c.group,
                mask: c.mask,
            });
        }
        self.pairs.clear();
        self.broad.candidates(&self.proxies, &mut self.pairs);
        self.pairs.retain(|p| {
            p.0.0 < self.proxies.len()
                && p.1.0 < self.proxies.len()
                && eligible(&self.proxies[p.0.0], &self.proxies[p.1.0])
        });
        for pair in &mut self.pairs {
            *pair = Pair::new(pair.0, pair.1);
        }
        self.pairs.sort_unstable();
        self.pairs.dedup();
        self.stats.candidates = self.pairs.len();
        self.stats.broad_ns = start.elapsed().as_nanos();
        let start = Instant::now();
        self.contacts.clear();
        self.cache
            .retain(|pair, _| self.pairs.binary_search(pair).is_ok());
        for &pair in &self.pairs {
            let a = w.collider(pair.0);
            let b = w.collider(pair.1);
            let pa = w.collider_pose(a);
            let pb = w.collider_pose(b);
            let entry = self.cache.entry(pair).or_default();
            entry.prepare(&a.shape, &b.shape);
            if DefaultQueryDispatcher
                .contact_manifolds(
                    &(pa.inverse() * pb),
                    a.shape.as_ref(),
                    b.shape.as_ref(),
                    self.prediction,
                    &mut entry.manifolds,
                    &mut entry.workspace,
                )
                .is_err()
            {
                self.stats.unsupported += 1;
                entry.manifolds.clear();
                entry.workspace = None;
                continue;
            }
            for m in &entry.manifolds {
                let pa = m.subshape_pos1().map_or(pa, |p| pa * *p);
                let pb = m.subshape_pos2().map_or(pb, |p| pb * *p);
                let normal = pa.rotation * m.local_n1;
                if !normal.is_finite() || normal.length_squared() < 0.5 {
                    continue;
                }
                for p in &m.points {
                    if p.dist > self.prediction {
                        continue;
                    }
                    self.contacts.push(Contact {
                        pair,
                        a: a.body,
                        b: b.body,
                        point_a: pa.transform_point(p.local_p1),
                        point_b: pb.transform_point(p.local_p2),
                        normal: normal.normalize(),
                        separation: p.dist,
                        friction: a.material.friction.sqrt() * b.material.friction.sqrt(),
                        restitution: a.material.restitution.max(b.material.restitution),
                    });
                }
            }
        }
        self.stats.contacts = self.contacts.len();
        self.stats.narrow_ns = start.elapsed().as_nanos();
        &self.contacts
    }
}
