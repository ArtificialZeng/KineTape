//! KineTape. Compile synchronous local dynamics over every subset of the
//! supplied interventions. The size of an intermediate partition is bounded;
//! if the bound is hit the caller gets an error, never an approximation.
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
pub mod fleet;
#[cfg(feature = "python")]
mod python;

pub type State = Vec<f64>;
pub type Result<T> = std::result::Result<T, String>;

/// A row holds exactly when assignment & row.0 == row.1.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Row<T>(pub u64, pub u64, pub T);
pub type Frame = Vec<Vec<Row<State>>>;
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
struct Cube {
    care: u64,
    on: u64,
}
impl<T> Row<T> {
    fn cond(&self) -> Cube {
        Cube {
            care: self.0,
            on: self.1,
        }
    }
    pub fn matches(&self, x: u64) -> bool {
        x & self.0 == self.1
    }
}
impl Cube {
    fn join(self, b: Self) -> Option<Self> {
        if (self.on ^ b.on) & self.care & b.care != 0 {
            return None;
        }
        Some(Self {
            care: self.care | b.care,
            on: self.on | b.on,
        })
    }
    // Exact disjoint partition of self minus b. First disagreeing free bit.
    fn subtract(mut self, b: Self, out: &mut Vec<Self>) {
        if self.join(b).is_none() {
            out.push(self);
            return;
        }
        let mut bits = b.care & !self.care;
        while bits != 0 {
            let bit = bits & bits.wrapping_neg();
            bits ^= bit;
            self.care |= bit;
            self.on |= bit & b.on;
            out.push(Self {
                care: self.care,
                on: self.on ^ bit,
            });
        }
    }
}
fn same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
}
// Lossless sibling folding. No epsilon comparisons, quantization or hash collisions.
fn fold<T>(v: &mut Vec<Row<T>>, equal: impl Fn(&T, &T) -> bool) {
    if v.len() < 2 {
        return;
    }
    if v.iter().all(|r| equal(&r.2, &v[0].2)) {
        v.truncate(1);
        v[0].0 = 0;
        v[0].1 = 0;
        return;
    }
    let mut at = HashMap::<(u64, u64), usize>::new();
    let mut rows: Vec<Option<Row<T>>> = Vec::with_capacity(v.len());
    for mut row in v.drain(..) {
        'again: loop {
            let mut rem = row.0;
            while rem != 0 {
                let bit = rem & rem.wrapping_neg();
                rem ^= bit;
                let key = (row.0, row.1 ^ bit);
                if let Some(&i) = at.get(&key) {
                    if equal(&row.2, &rows[i].as_ref().unwrap().2) {
                        rows[i] = None;
                        at.remove(&key);
                        row.0 ^= bit;
                        row.1 &= !bit;
                        continue 'again;
                    }
                }
            }
            break;
        }
        at.insert((row.0, row.1), rows.len());
        rows.push(Some(row));
    }
    v.extend(rows.into_iter().flatten());
}

#[derive(Clone, Copy, Serialize, Deserialize, Debug)]
#[serde(default)]
pub struct Limits {
    pub frontier: usize,
    pub calls: u64,
    pub fold: bool,
}
impl Default for Limits {
    fn default() -> Self {
        Self {
            frontier: 4096,
            calls: 10_000_000,
            fold: true,
        }
    }
}
#[derive(Default, Clone, Debug, Serialize, Deserialize)]
pub struct Stats {
    pub evaluations: u64,
    pub max_contexts: usize,
    pub max_state_rows: usize,
    pub max_transition_bits: u32,
    pub max_state_bits: u32,
    pub max_reward_bits: u32,
    pub state_rows: u64,
    pub reward_rows: u64,
    pub incompatible_pairs: u64,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Program {
    pub k: usize,
    pub frames: Vec<Frame>,
    pub rewards: Vec<Vec<Vec<Row<i64>>>>,
    pub stats: Stats,
}
impl Program {
    pub fn score(&self, x: u64) -> i128 {
        self.rewards
            .iter()
            .flatten()
            .flatten()
            .filter(|r| r.matches(x))
            .map(|r| r.2 as i128)
            .sum()
    }
    pub fn state(&self, t: usize, i: usize, x: u64) -> &[f64] {
        &self.frames[t][i].iter().find(|r| r.matches(x)).unwrap().2
    }
}
/// The function must be deterministic and free of hidden state. Neighbors
/// are always presented in ascending id order. All actors update in parallel.
pub trait Local {
    fn step(
        &self,
        t: usize,
        i: usize,
        s: &[f64],
        alt: bool,
        near: &[(usize, &[f64])],
    ) -> Result<(State, i64)>;
}
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Spec {
    pub initial: Vec<State>,
    pub radius: f64,
    pub steps: usize,
    /// switches[b] lists (time,actor) cells controlled by bit b.
    pub switches: Vec<Vec<(usize, usize)>>,
    #[serde(default)]
    pub limits: Limits,
}
type Cell = (i64, i64);
fn cell(s: &[f64], r: f64) -> Cell {
    (
        (s[0] / (2. * r)).floor() as i64,
        (s[1] / (2. * r)).floor() as i64,
    )
}
pub fn close(a: &[f64], b: &[f64], r: f64) -> bool {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    dx * dx + dy * dy <= r * r
}
fn validate(s: &[f64], d: usize, r: f64) -> Result<()> {
    if s.len() != d
        || !s.iter().all(|v| v.is_finite())
        || s[0].abs() / r > 1e12
        || s[1].abs() / r > 1e12
    {
        Err("invalid state dimension, nonfinite value or coordinate outside 1e12 radii".into())
    } else {
        Ok(())
    }
}
impl Spec {
    pub fn schedule(&self) -> Result<Vec<Vec<u64>>> {
        let n = self.initial.len();
        if n == 0
            || self.initial[0].len() < 2
            || !(1e-100..=1e100).contains(&self.radius)
            || self.switches.len() > 64
            || self.limits.frontier == 0
        {
            return Err("need N>=1,D>=2, 1e-100<=r<=1e100, K<=64, positive frontier".into());
        }
        if (self.steps as u128) * (n as u128) > self.limits.calls as u128 {
            return Err("base workload exceeds call budget".into());
        }
        for s in &self.initial {
            validate(s, self.initial[0].len(), self.radius)?
        }
        let mut masks = vec![vec![0; n]; self.steps];
        for (b, switch) in self.switches.iter().enumerate() {
            for &(t, i) in switch {
                if t >= self.steps || i >= n || masks[t][i] != 0 {
                    return Err(format!("overlapping or invalid switch at {t},{i}"));
                }
                masks[t][i] = 1u64 << b;
            }
        }
        Ok(masks)
    }
}

struct Context<'a> {
    c: Cube,
    near: Vec<(usize, &'a [f64])>,
}
fn advance<'a>(
    old: Vec<Context<'a>>,
    id: usize,
    options: &[&'a Row<State>],
    cap: usize,
) -> Result<Vec<Context<'a>>> {
    let mut next = Vec::with_capacity(old.len());
    for ctx in old {
        // Visible rows of this one neighbor are mutually exclusive. The
        // complement, including counterfactual departures, must also survive.
        let mut absent = vec![ctx.c];
        let mut tmp = Vec::new();
        for opt in options {
            let Some(c) = ctx.c.join(opt.cond()) else {
                continue;
            };
            let mut near = ctx.near.clone();
            near.push((id, &opt.2));
            next.push(Context { c, near });
            for a in absent.drain(..) {
                a.subtract(opt.cond(), &mut tmp)
            }
            std::mem::swap(&mut absent, &mut tmp);
            if next.len() + absent.len() > cap {
                return Err("conditional frontier limit".into());
            }
            if absent.is_empty() {
                break;
            }
        }
        for c in absent {
            next.push(Context {
                c,
                near: ctx.near.clone(),
            })
        }
        if next.len() > cap {
            return Err("conditional frontier limit".into());
        }
    }
    Ok(next)
}

pub fn compile<M: Local>(model: &M, spec: &Spec) -> Result<Program> {
    let schedule = spec.schedule()?;
    let n = spec.initial.len();
    let r = spec.radius;
    let cap = spec.limits.frontier;
    let mut p = Program {
        k: spec.switches.len(),
        frames: vec![spec
            .initial
            .iter()
            .map(|s| vec![Row(0, 0, s.clone())])
            .collect()],
        rewards: Vec::new(),
        stats: Stats {
            state_rows: n as u64,
            max_state_rows: 1,
            ..Stats::default()
        },
    };
    let stats = &mut p.stats;
    for (t, controls) in schedule.into_iter().enumerate() {
        let mut grid: HashMap<Cell, Vec<(usize, &Row<State>)>> = HashMap::new();
        for (j, rows) in p.frames[t].iter().enumerate() {
            for row in rows {
                grid.entry(cell(&row.2, r)).or_default().push((j, row));
            }
        }
        let mut frame = Vec::with_capacity(n);
        let mut costs = Vec::with_capacity(n);
        for (i, edit) in controls.into_iter().enumerate() {
            let mut states = Vec::new();
            let mut rewards = Vec::new();
            let fail = || format!("conditional frontier limit {cap} at tick {t} actor {i}");
            for me in &p.frames[t][i] {
                let (cx, cy) = cell(&me.2, r);
                let mut visible: BTreeMap<usize, Vec<&Row<State>>> = BTreeMap::new();
                for x in cx - 1..=cx + 1 {
                    for y in cy - 1..=cy + 1 {
                        if let Some(entries) = grid.get(&(x, y)) {
                            for &(j, other) in entries {
                                if j == i || !close(&me.2, &other.2, r) {
                                    continue;
                                }
                                if me.cond().join(other.cond()).is_none() {
                                    stats.incompatible_pairs += 1;
                                    continue;
                                }
                                visible.entry(j).or_default().push(other);
                            }
                        }
                    }
                }
                let mut contexts = vec![Context {
                    c: me.cond(),
                    near: Vec::new(),
                }];
                for (j, options) in visible {
                    contexts = advance(contexts, j, &options, cap).map_err(|_| fail())?;
                }
                for ctx in contexts {
                    for alt in [false, true] {
                        if alt && edit == 0 {
                            continue;
                        }
                        let Some(c) = ctx.c.join(Cube {
                            care: edit,
                            on: if alt { edit } else { 0 },
                        }) else {
                            continue;
                        };
                        if states.len() >= cap {
                            return Err(fail());
                        }
                        if stats.evaluations >= spec.limits.calls {
                            return Err(format!("call limit at tick {t} actor {i}"));
                        }
                        let (s, u) = model.step(t, i, &me.2, alt, &ctx.near)?;
                        validate(&s, me.2.len(), r)?;
                        states.push(Row(c.care, c.on, s));
                        rewards.push(Row(c.care, c.on, u));
                        stats.evaluations += 1;
                        stats.max_transition_bits =
                            stats.max_transition_bits.max(c.care.count_ones());
                    }
                }
            }
            stats.max_contexts = stats.max_contexts.max(states.len());
            if spec.limits.fold {
                fold(&mut states, |a, b| same(a, b));
                fold(&mut rewards, |a, b| a == b);
            }
            stats.max_state_rows = stats.max_state_rows.max(states.len());
            stats.state_rows += states.len() as u64;
            stats.reward_rows += rewards.len() as u64;
            for s in &states {
                stats.max_state_bits = stats.max_state_bits.max(s.0.count_ones())
            }
            for u in &rewards {
                stats.max_reward_bits = stats.max_reward_bits.max(u.0.count_ones())
            }
            frame.push(states);
            costs.push(rewards);
        }
        p.frames.push(frame);
        p.rewards.push(costs);
    }
    Ok(p)
}
pub mod lab;
pub mod solver;
