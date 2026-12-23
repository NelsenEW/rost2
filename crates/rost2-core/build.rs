// Generates a lookup table for the interface definitions bundled under
// `interfaces/` so core ROS types work without a sourced ROS environment.
use std::{env, fs, path::Path};

fn main() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("interfaces");
    println!("cargo:rerun-if-changed={}", root.display());
    let mut entries = Vec::new();
    for pkg in fs::read_dir(&root).unwrap().flatten() {
        let pkg_name = pkg.file_name().to_string_lossy().into_owned();
        for kind in fs::read_dir(pkg.path()).unwrap().flatten() {
            let kind_name = kind.file_name().to_string_lossy().into_owned();
            for f in fs::read_dir(kind.path()).unwrap().flatten() {
                let p = f.path();
                let stem = p.file_stem().unwrap().to_string_lossy().into_owned();
                entries.push((pkg_name.clone(), kind_name.clone(), stem, p));
            }
        }
    }
    entries.sort();
    let mut out = String::from("pub static EMBEDDED: &[(&str, &str, &str, &str)] = &[\n");
    for (pkg, kind, name, path) in &entries {
        out.push_str(&format!(
            "    ({pkg:?}, {kind:?}, {name:?}, include_str!({:?})),\n",
            path.display().to_string()
        ));
    }
    out.push_str("];\n");
    fs::write(Path::new(&env::var("OUT_DIR").unwrap()).join("embedded.rs"), out).unwrap();
}
