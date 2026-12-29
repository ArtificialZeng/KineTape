use kinetape::{compile, fleet::Crossing};
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let model = Crossing {
        n: args[1].parse().unwrap(),
        seed: args[2].parse().unwrap(),
        pitch_mm: args[3].parse().unwrap(),
    };
    if let Some(i) = args.iter().position(|a| a == "--plan") {
        let (p, data) = kinetape::lab::plan(model).unwrap();
        println!("{}", data);
        for x in &args[i + 1..] {
            println!("{}", kinetape::lab::query(&p, x.parse().unwrap()));
        }
        return;
    }
    let mut spec = model.spec().unwrap();
    if args.iter().any(|a| a == "--no-fold") {
        spec.limits.fold = false;
    }
    let p = compile(&model, &spec).unwrap();
    if args.iter().any(|a| a == "--stats") {
        println!("{}", serde_json::to_string(&p.stats).unwrap())
    } else {
        println!("{}", serde_json::to_string(&p).unwrap())
    }
}
