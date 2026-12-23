//! `ros2 pkg create`: a port of `ros2pkg.verb.create` + `ros2pkg.api.create`.
//! The EmPy templates and ament_copyright license texts are embedded, so the
//! generated tree is byte-identical to the Python tool's.

use super::empy::{self, Env, Val};
use super::pypath;
use crate::ctx::print;
use anyhow::{Context, Result};
use clap::Args;
use rost2_core::format::py::str_repr;
use std::collections::BTreeMap;

#[derive(Args, Debug)]
#[command(infer_long_args = true, args_override_self = true)]
pub struct CreateArgs {
    /// The package name
    package_name: String,
    /// The package.xml format.
    #[arg(long = "package-format", visible_alias = "package_format", default_value_t = 3,
          value_parser = clap::value_parser!(u8).range(2..=3))]
    package_format: u8,
    /// The description given in the package.xml
    #[arg(long, default_value = "TODO: Package description", allow_hyphen_values = true)]
    description: String,
    /// The license attached to this package; this can be an arbitrary string, but a LICENSE file
    /// will only be generated if it is one of the supported licenses (pass '?' to get a list)
    #[arg(long, default_value = "TODO: License declaration")]
    license: String,
    /// Directory where to create the package directory
    #[arg(long, default_value = ".")]
    destination_directory: String,
    /// The build type to process the package with
    #[arg(long, default_value = "ament_cmake",
          value_parser = ["cmake", "ament_cmake", "ament_cargo", "ament_python"])]
    build_type: String,
    /// list of dependencies
    #[arg(long, num_args = 1..)]
    dependencies: Vec<String>,
    /// email address of the maintainer of this package
    #[arg(long)]
    maintainer_email: Option<String>,
    /// name of the maintainer of this package
    #[arg(long)]
    maintainer_name: Option<String>,
    /// name of the empty executable
    #[arg(long)]
    node_name: Option<String>,
    /// name of the empty library
    #[arg(long)]
    library_name: Option<String>,
}

/// `ament_copyright.get_licenses()` in entry-point order: (SPDX id, LICENSE text).
const LICENSES: &[(&str, &str)] = &[
    ("Apache-2.0", include_str!("../../templates/licenses/apache2_license.txt")),
    ("BSL-1.0", include_str!("../../templates/licenses/boost1_license.txt")),
    ("BSD-2-Clause", include_str!("../../templates/licenses/bsd_2clause_license.txt")),
    ("BSD-3-Clause", include_str!("../../templates/licenses/bsd_3clause_license.txt")),
    ("GPL-3.0-only", include_str!("../../templates/licenses/gplv3_license.txt")),
    ("LGPL-3.0-only", include_str!("../../templates/licenses/lgplv3_license.txt")),
    ("MIT", include_str!("../../templates/licenses/mit_license.txt")),
    ("MIT-0", include_str!("../../templates/licenses/mit0_license.txt")),
];

fn template(subdir: &str, name: &str) -> &'static str {
    macro_rules! t {
        ($($d:literal / $n:literal),* $(,)?) => {
            match (subdir, name) {
                $(($d, $n) => include_str!(concat!("../../templates/pkg/", $d, "/", $n)),)*
                _ => panic!("no template {subdir}/{name}"),
            }
        };
    }
    t!(
        "ament_cargo" / "Cargo.toml.em",
        "ament_cmake" / "CMakeLists.txt.em",
        "ament_python" / "init.py.em",
        "ament_python" / "main.py.em",
        "ament_python" / "py.typed.em",
        "ament_python" / "resource_file.em",
        "ament_python" / "setup.cfg.em",
        "ament_python" / "setup.py.em",
        "ament_python" / "test_copyright.py.em",
        "ament_python" / "test_flake8.py.em",
        "ament_python" / "test_mypy.py.em",
        "ament_python" / "test_pep257.py.em",
        "ament_python" / "test_xmllint.py.em",
        "cmake" / "CMakeLists.txt.em",
        "cmake" / "Config.cmake.in.em",
        "cmake" / "ConfigVersion.cmake.in.em",
        "cpp" / "header.hpp.em",
        "cpp" / "library.cpp.em",
        "cpp" / "main.cpp.em",
        "cpp" / "visibility_control.h.em",
        "package_environment" / "package.xml.em",
        "rust" / "main.rs.em",
    )
}

fn env(pairs: &[(&str, Val)]) -> Env {
    pairs.iter().map(|(k, v)| (k.to_string(), v.clone())).collect()
}

fn create_folder(name: &str, base: &str, out: &mut String) -> Result<String> {
    let p = pypath::join(base, name);
    out.push_str(&format!("creating folder {p}\n"));
    std::fs::create_dir_all(&p).with_context(|| format!("unable to create folder: {p}"))?;
    Ok(p)
}

fn create_file(subdir: &str, tpl: &str, dir: &str, file: &str, e: &Env, out: &mut String) -> Result<()> {
    let p = pypath::join(dir, file);
    out.push_str(&format!("creating {p}\n"));
    let content = empy::expand(template(subdir, tpl), e);
    if std::fs::read_to_string(&p).is_ok_and(|old| old == content) {
        return Ok(());
    }
    if let Some(parent) = std::path::Path::new(&p).parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(&p, content).with_context(|| format!("unable to write {p}"))
}

/// `getpass.getuser()`.
fn getuser() -> String {
    for v in ["LOGNAME", "USER", "LNAME", "USERNAME"] {
        if let Ok(s) = std::env::var(v)
            && !s.is_empty()
        {
            return s;
        }
    }
    use std::os::unix::fs::MetadataExt;
    let uid = std::fs::metadata("/proc/self").map(|m| m.uid()).unwrap_or(0);
    std::fs::read_to_string("/etc/passwd")
        .ok()
        .and_then(|pw| {
            pw.lines().find_map(|l| {
                let f: Vec<&str> = l.split(':').collect();
                (f.len() > 2 && f[2] == uid.to_string()).then(|| f[0].to_string())
            })
        })
        .unwrap_or_default()
}

/// `git config <key>`, if git is installed.
fn git_config(key: &str) -> Option<String> {
    let out = std::process::Command::new("git")
        .args(["config", key])
        .stderr(std::process::Stdio::inherit())
        .output()
        .ok()?;
    let e = String::from_utf8_lossy(&out.stdout).trim().to_string();
    (!e.is_empty()).then_some(e)
}

/// Python `str.title()` followed by removing whitespace (class names).
fn class_name(lib: &str) -> String {
    let mut out = String::new();
    let mut prev_cased = false;
    for c in lib.replace('_', " ").chars() {
        if c.is_alphabetic() {
            if prev_cased {
                out.extend(c.to_lowercase());
            } else {
                out.extend(c.to_uppercase());
            }
            prev_cased = c.is_uppercase() || c.is_lowercase();
        } else {
            out.push(c);
            prev_cased = false;
        }
    }
    out.chars().filter(|c| !c.is_whitespace()).collect()
}

fn py_list(items: &[String]) -> String {
    format!("[{}]", items.iter().map(|s| str_repr(s)).collect::<Vec<_>>().join(", "))
}

pub fn run(a: CreateArgs) -> Result<i32> {
    if a.license == "?" {
        let names: Vec<&str> = LICENSES.iter().map(|(n, _)| *n).collect();
        print(&format!("Supported licenses:\n{}\n", names.join("\n")));
        return Ok(0);
    }
    let maintainer_name = match &a.maintainer_name {
        Some(n) if !n.is_empty() => n.clone(),
        _ => git_config("user.name").unwrap_or_else(getuser),
    };
    let maintainer_email = match &a.maintainer_email {
        Some(e) if !e.is_empty() => e.clone(),
        _ => git_config("user.email").unwrap_or_else(|| format!("{}@todo.todo", maintainer_name.replace(' ', ""))),
    };
    let library_name = a.library_name.clone().filter(|s| !s.is_empty());
    let mut node_name = a.node_name.clone().filter(|s| !s.is_empty());
    if let Some(n) = &node_name
        && Some(n) == a.library_name.as_ref()
    {
        let renamed = format!("{n}_node");
        eprintln!("[WARNING] node name can not be equal to the library name");
        eprintln!("[WARNING] renaming node to {renamed}");
        node_name = Some(renamed);
    }
    let bt = a.build_type.as_str();
    let buildtool: Vec<String> = match bt {
        "ament_cmake" if library_name.is_some() => vec!["ament_cmake_ros".into()],
        "ament_cmake" => vec!["ament_cmake".into()],
        "ament_cargo" => vec!["ament_cargo".into()],
        _ => vec![],
    };
    let test_deps: Vec<String> = match bt {
        "ament_cmake" => vec!["ament_lint_auto".into(), "ament_lint_common".into()],
        "ament_python" => {
            ["ament_copyright", "ament_flake8", "ament_mypy", "ament_pep257", "ament_xmllint", "python3-pytest"].map(String::from).to_vec()
        },
        _ => vec![],
    };
    if bt == "ament_python" && a.package_name == "test" {
        eprintln!(
            "Aborted since 'ament_python' packages can't be named 'test'. Please choose a different package name."
        );
        return Ok(1);
    }
    let name = a.package_name.as_str();
    let dest = a.destination_directory.as_str();
    let package_path = pypath::join(dest, name);
    if std::path::Path::new(&package_path).exists() {
        eprintln!(
            "\nAborted!\nThe directory already exists: {package_path}\nEither remove the directory or choose a different destination directory or package name"
        );
        return Ok(1);
    }
    let deps = a.dependencies.clone();
    let maintainer = format!("{maintainer_name} <{maintainer_email}>");
    let mut out = String::new();
    out.push_str("going to create a new package\n");
    out.push_str(&format!("package name: {name}\n"));
    out.push_str(&format!("destination directory: {}\n", pypath::abspath(dest)));
    out.push_str(&format!("package format: {}\n", a.package_format));
    out.push_str("version: 0.0.0\n");
    out.push_str(&format!("description: {}\n", a.description));
    out.push_str(&format!("maintainer: {}\n", py_list(&[maintainer])));
    out.push_str(&format!("licenses: {}\n", py_list(std::slice::from_ref(&a.license))));
    out.push_str(&format!("build type: {bt}\n"));
    out.push_str(&format!("dependencies: {}\n", py_list(&deps)));
    if let Some(n) = &node_name {
        out.push_str(&format!("node_name: {n}\n"));
    }
    if let Some(l) = &library_name {
        out.push_str(&format!("library_name: {l}\n"));
    }
    let r = generate(&a, &mut out, &GenCtx {
        name,
        dest,
        bt,
        maintainer_name: &maintainer_name,
        maintainer_email: &maintainer_email,
        buildtool,
        deps,
        test_deps,
        node_name,
        library_name,
    });
    print(&out);
    r?;
    match LICENSES.iter().find(|(n, _)| *n == a.license) {
        Some((_, text)) => std::fs::write(pypath::join(&package_path, "LICENSE"), text)?,
        None => {
            let names: Vec<&str> = LICENSES.iter().map(|(n, _)| *n).collect();
            print(&format!(
                "\n[WARNING]: Unknown license '{}'.  This has been set in the package.xml, but no LICENSE file has been created.\nIt is recommended to use one of the ament license identifiers:\n{}\n",
                a.license,
                names.join("\n")
            ));
        }
    }
    Ok(0)
}

struct GenCtx<'a> {
    name: &'a str,
    dest: &'a str,
    bt: &'a str,
    maintainer_name: &'a str,
    maintainer_email: &'a str,
    buildtool: Vec<String>,
    deps: Vec<String>,
    test_deps: Vec<String>,
    node_name: Option<String>,
    library_name: Option<String>,
}

fn generate(a: &CreateArgs, out: &mut String, g: &GenCtx) -> Result<()> {
    let name = g.name;
    // create_package_environment
    let pkg_dir = create_folder(name, g.dest, out)?;
    let mut export = BTreeMap::new();
    export.insert("tagname".to_string(), Val::from("build_type"));
    export.insert("content".to_string(), Val::from(g.bt));
    let xml_env = env(&[
        ("package_format", Val::from(a.package_format.to_string())),
        ("package_name", name.into()),
        ("package_description", a.description.as_str().into()),
        ("maintainer_email", g.maintainer_email.into()),
        ("maintainer_name", g.maintainer_name.into()),
        ("package_license", a.license.as_str().into()),
        ("buildtool_dependencies", g.buildtool.clone().into()),
        ("dependencies", g.deps.clone().into()),
        ("test_dependencies", g.test_deps.clone().into()),
        ("exports", Val::List(vec![Val::Obj(export)])),
    ]);
    create_file("package_environment", "package.xml.em", &pkg_dir, "package.xml", &xml_env, out)?;
    let mut src_dir = None;
    let mut inc_dir = None;
    match g.bt {
        "cmake" | "ament_cmake" => {
            out.push_str("creating source and include folder\n");
            src_dir = Some(create_folder("src", &pkg_dir, out)?);
            inc_dir = Some(create_folder(name, &format!("{pkg_dir}/include"), out)?);
        }
        "ament_cargo" => {
            out.push_str("creating source folder\n");
            src_dir = Some(create_folder("src", &pkg_dir, out)?);
        }
        "ament_python" => {
            out.push_str("creating source folder\n");
            src_dir = Some(create_folder(name, &pkg_dir, out)?);
        }
        _ => {}
    }
    let node = g.node_name.clone();
    let lib = g.library_name.clone();
    let cmake_env = env(&[
        ("project_name", name.into()),
        ("dependencies", g.deps.clone().into()),
        ("cpp_node_name", node.clone().into()),
        ("cpp_library_name", lib.clone().into()),
    ]);
    match g.bt {
        "cmake" => {
            create_file("cmake", "CMakeLists.txt.em", &pkg_dir, "CMakeLists.txt", &cmake_env, out)?;
            create_file("cmake", "Config.cmake.in.em", &pkg_dir, &format!("{name}Config.cmake.in"), &cmake_env, out)?;
            create_file(
                "cmake",
                "ConfigVersion.cmake.in.em",
                &pkg_dir,
                &format!("{name}ConfigVersion.cmake.in"),
                &cmake_env,
                out,
            )?;
        }
        "ament_cmake" => {
            create_file("ament_cmake", "CMakeLists.txt.em", &pkg_dir, "CMakeLists.txt", &cmake_env, out)?;
        }
        "ament_cargo" => {
            let e = env(&[
                ("project_name", name.into()),
                ("dependencies", g.deps.clone().into()),
                ("cargo_library_name", lib.clone().into()),
                ("maintainer_email", g.maintainer_email.into()),
                ("maintainer_name", g.maintainer_name.into()),
            ]);
            create_file("ament_cargo", "Cargo.toml.em", &pkg_dir, "Cargo.toml", &e, out)?;
        }
        "ament_python" => {
            let src = src_dir.clone().unwrap_or_default();
            let e = env(&[
                ("project_name", name.into()),
                ("maintainer_email", g.maintainer_email.into()),
                ("maintainer_name", g.maintainer_name.into()),
                ("package_license", a.license.as_str().into()),
                ("node_name", node.clone().into()),
                ("test_dependencies", g.test_deps.clone().into()),
                ("package_description", a.description.as_str().into()),
            ]);
            let empty = Env::new();
            create_file("ament_python", "setup.py.em", &pkg_dir, "setup.py", &e, out)?;
            create_file("ament_python", "setup.cfg.em", &pkg_dir, "setup.cfg", &env(&[("project_name", name.into())]), out)?;
            let res = create_folder("resource", &pkg_dir, out)?;
            create_file("ament_python", "resource_file.em", &res, name, &empty, out)?;
            create_file("ament_python", "init.py.em", &src, "__init__.py", &empty, out)?;
            create_file("ament_python", "py.typed.em", &src, "py.typed", &empty, out)?;
            let test = create_folder("test", &pkg_dir, out)?;
            for t in ["test_copyright.py", "test_flake8.py", "test_mypy.py", "test_pep257.py", "test_xmllint.py"] {
                create_file("ament_python", &format!("{t}.em"), &test, t, &empty, out)?;
            }
            if let Some(n) = &node {
                create_file("ament_python", "main.py.em", &src, &format!("{n}.py"), &env(&[("project_name", name.into())]), out)?;
            }
            if let Some(l) = &lib {
                let d = create_folder(l, &src, out)?;
                create_file("ament_python", "init.py.em", &d, "__init__.py", &empty, out)?;
            }
        }
        _ => {}
    }
    if g.bt == "ament_cmake" || g.bt == "cmake" {
        let src = src_dir.clone().unwrap_or_default();
        if let Some(n) = &node {
            create_file("cpp", "main.cpp.em", &src, &format!("{n}.cpp"), &env(&[("package_name", name.into())]), out)?;
        }
        if let Some(l) = &lib {
            let inc = inc_dir.clone().unwrap_or_default();
            let e = env(&[("package_name", name.into()), ("library_name", l.as_str().into()), ("class_name", class_name(l).into())]);
            create_file("cpp", "header.hpp.em", &inc, &format!("{l}.hpp"), &e, out)?;
            create_file("cpp", "library.cpp.em", &src, &format!("{l}.cpp"), &e, out)?;
            create_file("cpp", "visibility_control.h.em", &inc, "visibility_control.h", &env(&[("package_name", name.to_uppercase().into())]), out)?;
        }
    }
    if g.bt == "ament_cargo" {
        let src = src_dir.clone().unwrap_or_default();
        let n = node.clone().unwrap_or_else(|| format!("{name}_node"));
        create_file("rust", "main.rs.em", &src, "main.rs", &env(&[("package_name", name.into()), ("node_name", n.into())]), out)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn class_names() {
        assert_eq!(class_name("my_lib"), "MyLib");
        assert_eq!(class_name("lib2x_abc"), "Lib2XAbc");
        assert_eq!(class_name("ABC_def"), "AbcDef");
    }
}
