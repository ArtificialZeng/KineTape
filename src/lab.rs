//! Identical native and browser entry points for the online branching lab.
use crate::{
    fleet::{reference, Crossing},
    solver, Program, Result,
};
use serde_json::{json, Value};

pub fn plan(m: Crossing) -> Result<(Program, Value)> {
    let p = m.build()?;
    let (x, best, width) = solver::optimize(&p, 16)?;
    let spec = m.spec()?;
    let (states, v) = reference(&m, &spec, x)?;
    if v != best || v != p.score(x) {
        return Err("independent replay score mismatch".into());
    }
    for (t, frame) in states.iter().enumerate() {
        for (i, s) in frame.iter().enumerate() {
            if !crate::same(s, p.state(t, i, x)) {
                return Err("independent replay state mismatch".into());
            }
        }
    }
    let raw = p.score(0);
    let mut greedy = 0u64;
    for b in 0..p.k {
        if p.score(1 << b) > raw {
            greedy |= 1 << b;
        }
    }
    let data = json!({"spec":m,"best":best,"mask":x.to_string(),"greedy":greedy.to_string(),
        "greedy_score":p.score(greedy),"baseline":raw,"width":width,"stats":p.stats,
        "verified_steps":m.n*spec.steps});
    Ok((p, data))
}
pub fn query(p: &Program, x: u64) -> Value {
    let mut risk = Vec::new();
    let mut positions = Vec::new();
    for (t, frame) in p.frames.iter().enumerate() {
        let pos: Vec<[f64; 2]> = (0..frame.len())
            .map(|i| {
                let s = p.state(t, i, x);
                [s[0], s[1]]
            })
            .collect();
        let mut pairs = Vec::new();
        if t + 1 < p.frames.len() {
            for i in 0..pos.len() {
                for j in i + 1..pos.len() {
                    if crate::close(&pos[i], &pos[j], 0.40)
                        && (pos[i][0] - pos[j][0]).powi(2) + (pos[i][1] - pos[j][1]).powi(2)
                            < 0.4 * 0.4
                    {
                        pairs.push([i, j]);
                    }
                }
            }
        }
        risk.push(pairs);
        positions.push(pos);
    }
    json!({"positions":positions,"risk":risk,"score":p.score(x)})
}
#[cfg(target_arch = "wasm32")]
mod browser {
    use super::*;
    use std::cell::RefCell;
    thread_local! {
        static COMPILED:RefCell<Option<Program>>=const{RefCell::new(None)};
        static OUTPUT:RefCell<Vec<u8>>=const{RefCell::new(Vec::new())};
    }
    fn reply(v: Value) -> usize {
        OUTPUT.with(|o| {
            let mut b = o.borrow_mut();
            *b = serde_json::to_vec(&v).expect("valid json response");
            b.as_ptr() as usize
        })
    }
    #[no_mangle]
    pub extern "C" fn out_len() -> usize {
        OUTPUT.with(|o| o.borrow().len())
    }
    #[no_mangle]
    pub extern "C" fn prepare(n: usize, seed: u32, pitch_mm: u32) -> usize {
        COMPILED.with(|slot| {
            let mut s = slot.borrow_mut();
            *s = None;
            match plan(Crossing { n, seed, pitch_mm }) {
                Ok((p, v)) => {
                    *s = Some(p);
                    reply(v)
                }
                Err(e) => reply(json!({"error":e})),
            }
        })
    }
    #[no_mangle]
    pub extern "C" fn inspect(lo: u32, hi: u32) -> usize {
        let x = lo as u64 | ((hi as u64) << 32);
        COMPILED.with(|slot| match &*slot.borrow() {
            Some(p) if p.k == 64 || x < 1u64 << p.k => reply(query(p, x)),
            _ => reply(json!({"error":"missing program or invalid mask"})),
        })
    }
}
