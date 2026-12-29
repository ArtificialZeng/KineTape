use kinetape::{
    compile,
    fleet::{reference, Crossing},
    solver,
};
#[test]
fn exhaust_joint_branches() {
    for pitch_mm in [500, 555, 610, 680, 760] {
        let model = Crossing {
            n: 8,
            seed: 87,
            pitch_mm,
        };
        let spec = model.spec().unwrap();
        let p = compile(&model, &spec).unwrap();
        let mut best = (0, i128::MIN);
        for x in 0..256 {
            let (states, v) = reference(&model, &spec, x).unwrap();
            if v > best.1 {
                best = (x, v)
            }
            assert_eq!(v, p.score(x));
            for (t, frame) in states.iter().enumerate() {
                for (i, s) in frame.iter().enumerate() {
                    assert!(s
                        .iter()
                        .zip(p.state(t, i, x))
                        .all(|(a, b)| a.to_bits() == b.to_bits()));
                }
            }
        }
        let (mask, value, _) = solver::optimize(&p, 12).unwrap();
        assert_eq!((mask, value), best);
    }
}
#[test]
fn loud_limits() {
    let model = Crossing {
        n: 8,
        seed: 71,
        pitch_mm: 555,
    };
    let mut spec = model.spec().unwrap();
    spec.limits.frontier = 1;
    assert!(compile(&model, &spec).unwrap_err().contains("frontier"));
    spec.limits.frontier = 2048;
    spec.limits.calls = 1;
    assert!(compile(&model, &spec).unwrap_err().contains("budget"));
}
