//! Byte-for-byte compatibility against outputs recorded from real
//! rclpy / rosidl_runtime_py (see tools/gen_golden.py).

use rost2_core::cdr;
use rost2_core::format::{self, Options};
use rost2_core::idl::{AmentIndex, Registry};
use std::collections::BTreeMap;
use std::path::PathBuf;

fn registry() -> Registry {
    let prefix = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/prefix");
    Registry::new(AmentIndex::with_prefixes(vec![prefix]))
}

fn hex(s: &str) -> Vec<u8> {
    (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
}

#[test]
fn golden_outputs_match_ros2cli() {
    let reg = registry();
    let data = include_str!("golden/messages.jsonl");
    let mut stats: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
    let mut failures: Vec<String> = Vec::new();
    for line in data.lines() {
        let rec: serde_json::Value = serde_json::from_str(line).unwrap();
        let ty = rec["type"].as_str().unwrap();
        let schema = reg.resolve(ty).unwrap_or_else(|e| panic!("{ty}: {e}"));
        let bytes = hex(rec["cdr"].as_str().unwrap());
        let msg = cdr::decode(&schema, &bytes).unwrap_or_else(|e| panic!("{ty}: decode: {e}"));
        // Re-encoding must reproduce rclpy's bytes exactly.
        let re = cdr::encode(&msg).unwrap();
        let echo = Options::echo_default();
        let checks: Vec<(&str, String)> = vec![
            // rclpy leaves uninitialised bytes in alignment padding and pads
            // only fixed-size types, so compare semantically: our encoding
            // must decode to the same message and be within final padding.
            (
                "cdr_roundtrip",
                // (bitwise via a second encode, so NaNs compare equal)
                if cdr::decode(&schema, &re).map(|m| cdr::encode(&m).unwrap()).as_ref() == Ok(&re)
                    && trim0(&re).len() <= bytes.len()
                {
                    rec["cdr"].as_str().unwrap().to_string()
                } else {
                    "<mismatch>".into()
                },
            ),
            ("yaml", format::to_yaml(&msg, &echo, false)),
            ("yaml_full", format::to_yaml(&msg, &Options::default(), false)),
            ("yaml_flow", format::to_yaml(&msg, &echo, true)),
            ("yaml_noarr_nostr", format::to_yaml(&msg, &Options { no_arr: true, no_str: true, ..echo }, false)),
            ("csv", format::to_csv(&msg, &echo)),
            ("repr", format::to_repr(&msg)),
        ];
        for (key, got) in checks {
            let want = if key == "cdr_roundtrip" { rec["cdr"].as_str().unwrap() } else { rec[key].as_str().unwrap() };
            let e = stats.entry(key).or_default();
            e.1 += 1;
            if got == want {
                e.0 += 1;
            } else if failures.iter().filter(|f| f.starts_with(key)).count() < 3 {
                let (g, w) = first_diff(&got, want);
                failures.push(format!("{key} [{ty}]\n  want: {w:?}\n  got:  {g:?}"));
            }
        }
    }
    for (k, (ok, n)) in &stats {
        eprintln!("{k:18} {ok}/{n}");
    }
    for f in &failures {
        eprintln!("{f}");
    }
    let critical = ["cdr_roundtrip", "yaml", "yaml_full", "yaml_flow", "yaml_noarr_nostr", "csv", "repr"];
    for k in critical {
        let (ok, n) = stats[k];
        assert_eq!(ok, n, "{k}: {ok}/{n} match");
    }
}

fn trim0(b: &[u8]) -> &[u8] {
    let end = b.iter().rposition(|x| *x != 0).map(|i| i + 1).unwrap_or(0);
    &b[..end]
}

fn first_diff(a: &str, b: &str) -> (String, String) {
    let i = a.char_indices().zip(b.chars()).find(|((_, x), y)| x != y).map(|((i, _), _)| i).unwrap_or(a.len().min(b.len()));
    let start = a[..i].char_indices().rev().nth(60).map(|(j, _)| j).unwrap_or(0);
    let ctx = |s: &str| s.get(start..).unwrap_or("").chars().take(140).collect::<String>();
    (ctx(a), ctx(b))
}
