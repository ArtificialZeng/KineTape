//! Two opposing streams of small holonomic carts. Each vehicle has two
//! admissible lateral routes. The choice affects future sensor connectivity.
use crate::{close, compile, Limits, Local, Program, Result, Spec, State};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Serialize, Deserialize, Debug)]
pub struct Crossing {
    pub n: usize,
    pub seed: u32,
    pub pitch_mm: u32,
}
pub const T: usize = 21;
pub const DT: f64 = 0.1;
pub const R: f64 = 0.81;
fn dir(i: usize) -> f64 {
    if i % 2 == 0 {
        1.
    } else {
        -1.
    }
}
impl Crossing {
    fn tag(&self, i: usize) -> u32 {
        let mut x = self
            .seed
            .wrapping_add((i as u32 + 1).wrapping_mul(0x9e3779b9));
        x ^= x >> 16;
        x = x.wrapping_mul(0x7feb352d);
        x ^= x >> 15;
        x = x.wrapping_mul(0x846ca68b);
        x ^ (x >> 16)
    }
    pub fn spec(&self) -> Result<Spec> {
        if !(2..=64).contains(&self.n) || !(500..=760).contains(&self.pitch_mm) {
            return Err("need 2..64 robots and 500..760 mm pitch".into());
        }
        let mut initial = vec![];
        let mut switches = vec![];
        for i in 0..self.n {
            let x = i as f64 * self.pitch_mm as f64 / 1000.;
            let y = -(0.98 + ((self.tag(i) >> 3) % 7) as f64 * 0.01) * dir(i);
            initial.push(vec![x, y, 0., dir(i)]);
            switches.push((0..7).map(|t| (t, i)).collect());
        }
        Ok(Spec {
            initial,
            radius: R,
            steps: T,
            switches,
            limits: Limits {
                frontier: 2048,
                calls: 2_000_000,
                fold: true,
            },
        })
    }
    pub fn build(&self) -> Result<Program> {
        compile(self, &self.spec()?)
    }
}
impl Local for Crossing {
    fn step(
        &self,
        t: usize,
        i: usize,
        s: &[f64],
        alt: bool,
        near: &[(usize, &[f64])],
    ) -> Result<(State, i64)> {
        // The nominal aisle preference and its cost come from the manifest.
        let tag = self.tag(i);
        let sign = if (tag & 1 != 0) ^ alt { 1. } else { -1. };
        let vx_goal = if t < 7 { 0.365 * sign } else { 0. };
        let mut limit = 1.0_f64;
        let mut density = 0;
        let mut cost = if t == 0 && alt {
            60 + ((tag >> 7) % 120) as i64
        } else {
            0
        };
        for &(j, p) in near {
            let dx = p[0] - s[0];
            let dy = p[1] - s[1];
            if dx * dx + dy * dy < 0.695 * 0.695 {
                density += 1;
            }
            // A local speed governor reacts to a predicted crossing conflict.
            // Do not feed unrelated or receding traffic into the controller.
            let a = dx + 0.16 * (p[2] - s[2]);
            let b = dy + 0.16 * (p[3] - s[3]);
            if dir(i) != dir(j) && dy * dir(i) > 0. && a * a + b * b < 0.42 * 0.42 {
                limit = limit.min(if dir(i) > 0. { 0.72 } else { 0.22 });
            }
            // Each pair assessed once. Discrete proximity, no hard contact model.
            if j > i {
                let d2 = dx * dx + dy * dy;
                if d2 < 0.40 * 0.40 {
                    cost += 1200
                }
                if d2 < 0.28 * 0.28 {
                    cost += 8000
                }
            }
        }
        // Slow down in a crowd even when each encounter alone would be benign.
        if density >= 2 {
            limit *= 0.73;
        }
        let vx = 0.25 * s[2] + 0.75 * vx_goal;
        let vy = 0.35 * s[3] + 0.65 * limit * dir(i);
        cost += ((1. - vy.abs()) * 100.).round() as i64;
        Ok((vec![s[0] + DT * vx, s[1] + DT * vy, vx, vy], -cost))
    }
}
/// Independent full all-pairs rollout. Does not use the compiler, spatial
/// index, guard operations, or cached states. Supports an external oracle.
pub fn reference<M: Local>(model: &M, spec: &Spec, mask: u64) -> Result<(Vec<Vec<State>>, i128)> {
    let schedule = spec.schedule()?;
    let mut states = vec![spec.initial.clone()];
    let mut total = 0i128;
    let mut near = Vec::new();
    for (t, row) in schedule.iter().enumerate() {
        let mut next = Vec::with_capacity(row.len());
        let prev = &states[t];
        for (i, s) in prev.iter().enumerate() {
            near.clear();
            for (j, other) in prev.iter().enumerate() {
                if i != j && close(s, other, spec.radius) {
                    near.push((j, other.as_slice()))
                }
            }
            let (v, u) = model.step(t, i, s, mask & row[i] != 0, &near)?;
            total += u as i128;
            next.push(v);
        }
        states.push(next);
        near = Vec::new();
    }
    Ok((states, total))
}
