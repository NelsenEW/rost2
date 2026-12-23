//! Python path semantics (`os.path.join/normpath/abspath/relpath`,
//! `str(pathlib.Path(...))`) so printed paths and created symlinks match the
//! Python tools exactly.

/// `os.path.join(a, b)`.
pub fn join(a: &str, b: &str) -> String {
    if b.starts_with('/') {
        b.to_string()
    } else if a.is_empty() || a.ends_with('/') {
        format!("{a}{b}")
    } else {
        format!("{a}/{b}")
    }
}

/// `os.path.normpath`.
pub fn normpath(p: &str) -> String {
    if p.is_empty() {
        return ".".into();
    }
    let lead = if p.starts_with("//") && !p.starts_with("///") {
        "//"
    } else if p.starts_with('/') {
        "/"
    } else {
        ""
    };
    let mut out: Vec<&str> = vec![];
    for c in p.split('/') {
        match c {
            "" | "." => {}
            ".." => {
                if out.last().is_some_and(|l| *l != "..") {
                    out.pop();
                } else if lead.is_empty() {
                    out.push("..");
                }
            }
            c => out.push(c),
        }
    }
    let s = format!("{lead}{}", out.join("/"));
    if s.is_empty() { ".".into() } else { s }
}

fn cwd() -> String {
    std::env::current_dir().map(|p| p.to_string_lossy().into_owned()).unwrap_or_else(|_| "/".into())
}

/// `os.path.abspath`.
pub fn abspath(p: &str) -> String {
    if p.starts_with('/') { normpath(p) } else { normpath(&join(&cwd(), p)) }
}

/// `os.path.relpath(path, start)`.
pub fn relpath(path: &str, start: &str) -> String {
    let a = abspath(path);
    let b = abspath(start);
    let pa: Vec<&str> = a.split('/').filter(|s| !s.is_empty()).collect();
    let pb: Vec<&str> = b.split('/').filter(|s| !s.is_empty()).collect();
    let i = pa.iter().zip(&pb).take_while(|(x, y)| x == y).count();
    let mut parts: Vec<&str> = vec![".."; pb.len() - i];
    parts.extend(&pa[i..]);
    if parts.is_empty() { ".".into() } else { parts.join("/") }
}

/// `str(pathlib.PurePosixPath(p))`.
pub fn pathlib_str(p: &str) -> String {
    let lead = if p.starts_with("//") && !p.starts_with("///") {
        "//"
    } else if p.starts_with('/') {
        "/"
    } else {
        ""
    };
    let parts: Vec<&str> = p.split('/').filter(|c| !c.is_empty() && *c != ".").collect();
    let s = format!("{lead}{}", parts.join("/"));
    if s.is_empty() { ".".into() } else { s }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paths() {
        assert_eq!(join(".", "foo"), "./foo");
        assert_eq!(join("a/", "foo"), "a/foo");
        assert_eq!(normpath("/a/./b/../c//"), "/a/c");
        assert_eq!(normpath("../x/.."), "..");
        assert_eq!(relpath("/k/public/ca.pem", "/k/enclaves/a/b"), "../../../public/ca.pem");
        assert_eq!(relpath("/k/enclaves", "/k/enclaves"), ".");
        assert_eq!(pathlib_str("./ks/"), "ks");
        assert_eq!(pathlib_str("a//./b/../c"), "a/b/../c");
        assert_eq!(pathlib_str(""), ".");
    }
}
