//! Single-core matched optimization benchmark. All branch bits are live at t=0.
use kinetape::{
    close, compile,
    fleet::{reference, Crossing},
    solver, Local, Program, Spec, State,
};
use serde_json::json;
use std::hint::black_box;
use std::time::Instant;

fn solve(m: &Crossing, s: &Spec) -> (Program, u64, i128, u32) {
    let p = compile(m, s).unwrap();
    let (x, v, w) = solver::optimize(&p, 16).unwrap();
    (p, x, v, w)
}
// Specialized exhaustive baseline. Every cart moves by <= 7*0.365*0.1 in
// x under a stable unit-gain first-order filter, so |i-j| >= 3 implies
// separation >= 1.50 - 2*0.2555 = .989 m > .81. No trajectory logging.
fn direct(m: &Crossing, s: &Spec, x: u64) -> i128 {
    let mut cur = s.initial.clone();
    let mut next = Vec::with_capacity(m.n);
    let mut sum = 0i128;
    for t in 0..s.steps {
        for (i, state) in cur.iter().enumerate() {
            let mut near = [(0usize, &[] as &[f64]); 4];
            let mut n = 0;
            for j in i.saturating_sub(2)..(i + 3).min(m.n) {
                if j != i && close(state, &cur[j], s.radius) {
                    near[n] = (j, &cur[j]);
                    n += 1;
                }
            }
            let (st, r) = m
                .step(t, i, state, t < 7 && x >> i & 1 != 0, &near[..n])
                .unwrap();
            sum += r as i128;
            next.push(st);
        }
        std::mem::swap(&mut cur, &mut next);
        next.clear();
    }
    sum
}
fn enumerate(m: &Crossing, s: &Spec) -> (u64, i128) {
    let mut best = (0, i128::MIN);
    for x in 0..1u64 << m.n {
        let v = direct(m, s, x);
        if v > best.1 {
            best = (x, v);
        }
    }
    best
}
fn compare(m: &Crossing, s: &Spec, p: &Program, x: u64) -> usize {
    let (actual, v) = reference(m, s, x).unwrap();
    assert_eq!(v, p.score(x));
    assert_eq!(v, direct(m, s, x));
    let mut count = 0;
    for (t, frame) in actual.iter().enumerate() {
        for (i, state) in frame.iter().enumerate() {
            let bits = |s: &State| s.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
            assert_eq!(bits(state), bits(&p.state(t, i, x).to_vec()));
            count += 1;
        }
    }
    count
}
fn main() {
    let mut rows = Vec::new();
    for n in [4, 8, 12, 16, 32, 64] {
        let m = Crossing {
            n,
            seed: 71,
            pitch_mm: 555,
        };
        let s = m.spec().unwrap();
        let (p, x, v, width) = solve(&m, &s);
        let exhaustive = n <= 16;
        let mut checked = 0;
        let masks = if n <= 12 {
            (0..1u64 << n).collect::<Vec<u64>>()
        } else {
            let mut z = 75421u64;
            let mut values = vec![0, u64::MAX >> (64 - n), x];
            for _ in 0..64 {
                z ^= z << 13;
                z ^= z >> 7;
                z ^= z << 17;
                values.push(z >> (64 - n));
            }
            values.sort_unstable();
            values.dedup();
            values
        };
        for &mask in &masks {
            checked += compare(&m, &s, &p, mask)
        }
        if exhaustive {
            assert_eq!(enumerate(&m, &s), (x, v));
        }
        let mut compressed = vec![];
        let mut direct_ns = vec![];
        for i in 0..7 {
            for a in [i % 2, 1 - i % 2] {
                if a == 0 {
                    let now = Instant::now();
                    let result = black_box(solve(black_box(&m), black_box(&s)));
                    compressed.push(now.elapsed().as_nanos() as u64);
                    assert_eq!((result.1, result.2), (x, v));
                } else if exhaustive {
                    let now = Instant::now();
                    let result = black_box(enumerate(black_box(&m), black_box(&s)));
                    direct_ns.push(now.elapsed().as_nanos() as u64);
                    assert_eq!(result, (x, v));
                }
            }
        }
        let mut ct = compressed.clone();
        ct.sort();
        let mut dt = direct_ns.clone();
        dt.sort();
        let mut nofold = serde_json::Value::Null;
        if n <= 12 {
            let mut a = s.clone();
            a.limits.fold = false;
            let res = compile(&m, &a);
            nofold = match res {
                Ok(q) => {
                    for &z in &masks {
                        assert_eq!(q.score(z), p.score(z));
                    }
                    json!(q.stats)
                }
                Err(e) => json!({"limit":e}),
            };
        }
        rows.push(json!({"k":n,"spec":m,"best":v,"mask":x.to_string(),
            "width":width,"stats":p.stats,"all_pairs_masks":masks.len(),"bitwise_states":checked,
            "exhaustive_score_count":if exhaustive{1<<n}else{0},
            "compile_and_optimize_ns":compressed,"specialized_exhaustive_ns":direct_ns,
            "median_compiled_ns":ct[3],"median_exhaustive_ns":dt.get(3),
            "ratio_of_medians":dt.get(3).map(|e|*e as f64/ct[3] as f64),
            "without_folding":nofold}));
        eprintln!("passed K={n}");
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&json!({"arch":std::env::consts::ARCH,
        "os":std::env::consts::OS,"single_thread":true,"warmup":1,"rows":rows}))
        .unwrap()
    )
}
