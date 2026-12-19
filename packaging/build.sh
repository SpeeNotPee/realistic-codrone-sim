#!/usr/bin/env bash
# builds the installable packages with cargo-packager (packaging/packager.toml):
#   linux:   target/packaging/realistic-codrone-sim_<ver>_amd64.deb and _x86_64.AppImage
#   windows: target/packaging/realistic-codrone-sim_<ver>_x64-setup.exe (git bash)
# steps: release build, stripped binaries in target/packaging/bin, the resource
# folder staged in target/packaging/stage (assets, profiles, the codrone-sim wheel,
# the user guide), cargo packager, then the .deb fix-up (Recommends, postinst).
#
# usage: packaging/build.sh [--formats deb,appimage|nsis] [--wheel-dir DIR] [--no-build]
#   --wheel-dir  take codrone_sim-*.whl from DIR instead of building it (ci passes the
#                wheel job's artifact so every package carries the same file)
#   --no-build   package the binaries already in target/release
# needs: cargo-packager 0.11.8 (cargo install cargo-packager --locked --version 0.11.8),
# uv or python3 with pip (wheel), dpkg-deb (deb), network on the first AppImage build
# (cargo-packager downloads linuxdeploy) and the first windows build (NSIS). docs/packaging.md
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo"

case "$(uname -s)" in
    MINGW* | MSYS* | CYGWIN*) os=windows exe=.exe formats=nsis ;;
    Linux) os=linux exe='' formats=deb,appimage ;;
    *) echo "packaging: unsupported os $(uname -s)" >&2; exit 2 ;;
esac
wheel_dir=
build=1
while [ $# -gt 0 ]; do
    case "$1" in
        --formats) formats="$2"; shift 2 ;;
        --wheel-dir) wheel_dir="$2"; shift 2 ;;
        --no-build) build=0; shift ;;
        -h | --help) sed -n '2,18p' "$0"; exit 0 ;;
        *) echo "packaging: unknown argument $1" >&2; exit 2 ;;
    esac
done

out=target/packaging
bins=(realistic-codrone-sim codrone-sim-headless codrone-sim-calibrate)

# one version everywhere: workspace, python package, packager config
toml_version() { sed -n 's/^version = "\(.*\)"/\1/p' "$1" | head -n 1; }
version="$(toml_version Cargo.toml)"
for f in python/pyproject.toml packaging/packager.toml; do
    if [ "$(toml_version "$f")" != "$version" ]; then
        echo "packaging: $f has version $(toml_version "$f"), the workspace has $version" >&2
        exit 1
    fi
done
echo "packaging: version $version, formats $formats"

if [ "$build" = 1 ]; then
    cargo build --release --locked -p app -p device-emulator -p calibration --bins
fi

rm -rf "${out:?}/bin" "${out:?}/stage"
mkdir -p "$out/bin" "$out/stage/wheel" "$out/stage/docs"
for b in "${bins[@]}"; do
    cp "target/release/$b$exe" "$out/bin/"
    # msvc keeps debug info in .pdb files, so only the linux binaries carry symbols
    if [ "$os" = linux ]; then
        strip --strip-all "$out/bin/$b"
    fi
done

cp -R assets profiles "$out/stage/"

if [ -n "$wheel_dir" ]; then
    cp "$wheel_dir"/codrone_sim-*.whl "$out/stage/wheel/"
else
    # built next to the stage, then copied: uv also drops a .gitignore in its output dir
    rm -rf "${out:?}/wheel-build"
    if command -v uv > /dev/null; then
        uv build --wheel python -o "$out/wheel-build"
    else
        py="$(command -v python3 || command -v python)"
        "$py" -m pip wheel ./python --no-deps -w "$out/wheel-build"
    fi
    cp "$out"/wheel-build/codrone_sim-*.whl "$out/stage/wheel/"
fi
wheels=("$out"/stage/wheel/codrone_sim-"$version"-py3-none-any.whl)
if [ ! -f "${wheels[0]}" ] || [ "$(find "$out/stage/wheel" -type f | wc -l)" != 1 ]; then
    echo "packaging: expected exactly codrone_sim-$version-py3-none-any.whl in $out/stage/wheel" >&2
    ls -l "$out/stage/wheel" >&2
    exit 1
fi

# codrone-sim's one dependency, so the python setup installs it without internet
# (the setup passes --find-links R/wheel). bsd licensed; its license ships in the wheel
pyserial=pyserial-3.5-py2.py3-none-any.whl
pyserial_sha256=c4451db6ba391ca6ca299fb3ec7bae67a5c55dde170964c7a14ceefec02f2cf0
cache="${XDG_CACHE_HOME:-$HOME/.cache}/codrone-sim-packaging"
mkdir -p "$cache"
if ! echo "$pyserial_sha256  $cache/$pyserial" | sha256sum -c --status 2> /dev/null; then
    curl -fsSL -o "$cache/$pyserial" \
        "https://files.pythonhosted.org/packages/07/bc/587a445451b253b285629263eb51c2d8e9bcea4fc97826266d186f96f558/$pyserial"
    echo "$pyserial_sha256  $cache/$pyserial" | sha256sum -c --status || {
        echo "packaging: $pyserial has the wrong sha256" >&2
        exit 1
    }
fi
cp "$cache/$pyserial" "$out/stage/wheel/"

# the user guide and its pictures; a pointer to the online copy while it doesn't exist yet
if [ -f docs/user-guide.md ]; then
    cp docs/user-guide.md "$out/stage/docs/"
    if [ -d docs/images/user-guide ]; then
        mkdir -p "$out/stage/docs/images"
        cp -R docs/images/user-guide "$out/stage/docs/images/"
    fi
else
    echo "packaging: warning: docs/user-guide.md is missing, packaging a placeholder" >&2
    cat > "$out/stage/docs/user-guide.md" << 'EOF'
# Realistic CoDrone Sim user guide

This build was packaged without the guide. Read it online:
https://github.com/SpeeNotPee/realistic-codrone-sim/blob/main/docs/user-guide.md
EOF
fi

if [[ ",$formats," == *,appimage,* ]]; then
    # AppImage tools are AppImages themselves; extract instead of mounting (no fuse needed)
    export APPIMAGE_EXTRACT_AND_RUN=1
    # cargo-packager 0.11.8 saves the AppRun it downloads with mode 0764, which the
    # current appimagetool refuses. fetch it first (same url and cache path) as 0755
    tools="${XDG_CACHE_HOME:-$HOME/.cache}/.cargo-packager/AppImage"
    mkdir -p "$tools"
    if [ ! -s "$tools/AppRun-x86_64" ]; then
        curl -fsSL -o "$tools/AppRun-x86_64" \
            https://github.com/tauri-apps/binary-releases/releases/download/apprun-old/AppRun-x86_64
    fi
    chmod 0755 "$tools/AppRun-x86_64"
fi
cargo packager -c packaging/packager.toml -f "$formats"

# cargo-packager writes Depends only: add Recommends and a postinst that applies the
# udev rule to a controller that is already plugged in. same files, so md5sums stay valid
deb="$out/realistic-codrone-sim_${version}_amd64.deb"
if [[ ",$formats," == *,deb,* ]]; then
    fix="$out/.deb-fixup"
    rm -rf "$fix"
    dpkg-deb -R "$deb" "$fix"
    sed -i '/^Depends:/a Recommends: mesa-vulkan-drivers, python3-venv' "$fix/DEBIAN/control"
    install -m 0755 packaging/linux/postinst "$fix/DEBIAN/postinst"
    install -m 0755 packaging/linux/postrm "$fix/DEBIAN/postrm"
    dpkg-deb --root-owner-group -Zxz -b "$fix" "$deb"
    rm -rf "$fix"
fi

echo "packaging: done"
for f in "$out"/realistic-codrone-sim_"$version"_*; do
    if [ -f "$f" ]; then
        echo "  $f  $(du -h "$f" | cut -f1)"
    fi
done
