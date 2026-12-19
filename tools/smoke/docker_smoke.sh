#!/usr/bin/env bash
# runs smoke_linux.sh inside a throwaway ubuntu container, the local clean-machine check
# (docs/smoke-tests.md). the package folder and tools/smoke are mounted read-only, the
# results (summary.txt, logs, fly.png) land in OUT_DIR (default target/smoke-out/...).
#
# usage: docker_smoke.sh IMAGE PACKAGE [OUT_DIR]
#   docker_smoke.sh ubuntu:24.04 target/packaging/realistic-codrone-sim_0.1.0_amd64.deb
# any SMOKE_* variable set in the caller's environment is passed on; SMOKE_INSTALL_DISPLAY
# defaults to 1 here (a bare image has no X server or mesa).
set -euo pipefail

if [ $# -lt 2 ]; then
    sed -n '2,/^set/p' "$0" | sed '$d; s/^# \{0,1\}//'
    exit 2
fi
image=$1
pkg=$(realpath "$2")
[ -f "$pkg" ] || { echo "docker_smoke: no such file: $2" >&2; exit 2; }
here=$(cd "$(dirname "$0")" && pwd)
tag=$(echo "$image" | tr ':/' '--')
# default: target/smoke-out in the checkout (gitignored)
out=${3:-$here/../../target/smoke-out/$tag-$(basename "$pkg")}
mkdir -p "$out"
out=$(realpath "$out")

envs=(-e SMOKE_INSTALL_DISPLAY="${SMOKE_INSTALL_DISPLAY:-1}" -e SMOKE_OUT=/out)
while IFS='=' read -r name _; do
    case "$name" in SMOKE_INSTALL_DISPLAY | SMOKE_OUT) ;; SMOKE_*) envs+=(-e "$name") ;; esac
done < <(env)

name="codrone-smoke-$tag-$$"
echo "docker_smoke: $image, $(basename "$pkg") -> $out (container $name)"
exec docker run --rm --name "$name" "${envs[@]}" \
    -v "$(dirname "$pkg")":/pkg:ro -v "$here":/smoke:ro -v "$out":/out \
    "$image" bash /smoke/smoke_linux.sh "/pkg/$(basename "$pkg")"
