//! Debug helper: report where re-encoded golden payloads differ from rclpy's.
use rost2_core::{
    cdr,
    idl::{AmentIndex, Registry},
};

fn main() {
    let reg = Registry::new(AmentIndex::with_prefixes(vec![
        concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/prefix").into(),
    ]));
    let mut seen = std::collections::BTreeMap::<String, usize>::new();
    for line in include_str!("../tests/golden/messages.jsonl").lines() {
        let r: serde_json::Value = serde_json::from_str(line).unwrap();
        let ty = r["type"].as_str().unwrap();
        let h = r["cdr"].as_str().unwrap();
        let b: Vec<u8> = (0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect();
        let s = reg.resolve(ty).unwrap();
        let m = cdr::decode(&s, &b).unwrap();
        let e = cdr::encode(&m).unwrap();
        if let Some(i) = e.iter().zip(&b).position(|(x, y)| x != y) {
            let c = seen.entry(ty.to_string()).or_default();
            *c += 1;
            if *c == 1 {
                println!(
                    "{ty} ours={} theirs={} diff@{i}: ours {:02x?} theirs {:02x?}",
                    e.len(),
                    b.len(),
                    &e[i.saturating_sub(4)..(i + 8).min(e.len())],
                    &b[i.saturating_sub(4)..(i + 8).min(b.len())]
                );
            }
        } else if e.len() > b.len() || b[e.len()..].iter().any(|x| *x != 0) {
            let c = seen.entry(format!("{ty} (len)")).or_default();
            *c += 1;
            if *c == 1 {
                println!("{ty} length ours={} theirs={}", e.len(), b.len());
            }
        }
    }
    println!("{seen:?}");
}
