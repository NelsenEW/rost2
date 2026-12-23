#!/bin/sh
# Install the latest rost2 release into ~/.local/bin (or $ROST2_BIN_DIR).
#   curl -fsSL https://raw.githubusercontent.com/NelsenEW/rost2/main/install.sh | sh
set -eu
main() {
  dir=${ROST2_BIN_DIR:-$HOME/.local/bin}
  base=${ROST2_BASE_URL:-https://github.com/NelsenEW/rost2/releases/latest/download}
  [ "$(uname -s)" = Linux ] || { echo "rost2 runs on Linux only" >&2; exit 1; }
  case $(uname -m) in
    x86_64) arch=x86_64 ;;
    aarch64 | arm64) arch=aarch64 ;;
    *) echo "no prebuilt binary for $(uname -m): cargo install --locked --git https://github.com/NelsenEW/rost2 rost2" >&2; exit 1 ;;
  esac
  for c in curl tar sha256sum; do command -v $c >/dev/null || { echo "$c is needed" >&2; exit 1; }; done
  tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
  file=rost2-$arch-linux.tar.gz
  for f in "$file" "$file.sha256"; do curl -fsSL "$base/$f" -o "$tmp/$f"; done
  (cd "$tmp" && sha256sum -c "$file.sha256" >/dev/null) || { echo "checksum mismatch, not installed" >&2; exit 1; }
  tar -C "$tmp" -xzf "$tmp/$file"
  "$tmp/rost2" --version >/dev/null || { echo "this build needs glibc 2.35 and libffi 8 (Ubuntu 22.04, Debian 12 or newer), not installed" >&2; exit 1; }
  mkdir -p "$dir" && install -m 755 "$tmp/rost2" "$dir/rost2"
  echo "installed $dir/rost2"
  case ":$PATH:" in *":$dir:"*) ;; *) echo "add it to your PATH:  export PATH=\"$dir:\$PATH\"" ;; esac
  echo "use it as ros2:       alias ros2=rost2"
}
main
