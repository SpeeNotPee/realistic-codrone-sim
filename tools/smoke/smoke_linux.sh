#!/usr/bin/env bash
# clean-machine smoke test for the linux packages (docs/smoke-tests.md).
#
# installs a .deb with apt (so its Depends get resolved) or runs an AppImage, flies
# the keyboard demo on the solo piloting course under a virtual display and checks
# the screenshot, runs `realistic-codrone-sim --setup-python`, runs the example
# script with `codrone-sim run` against the app and against codrone-sim-headless,
# then uninstalls and checks the files are gone.
#
# usage: smoke_linux.sh PACKAGE.deb|PACKAGE.AppImage
#
# env:
#   SMOKE_INSTALL_DISPLAY=1  install the test-harness display stack first (Xvfb, mesa
#                            llvmpipe/lavapipe and the X11 client libraries a desktop has)
#   SMOKE_OUT=DIR            logs, screenshots and summary.txt (default ./smoke-out/<package>)
#   SMOKE_FRAMES=N           frames before the flight screenshot (default 300); the run is
#                            repeated once with more frames if the flight was under
#   SMOKE_FLY_SECONDS=S      seconds of flight required after the first key press (default 10)
#   SMOKE_USER=NAME          when run as root: the desktop user the app runs as (default
#                            smoke, created if missing); SMOKE_AS_ROOT=1 runs everything as root
#   SMOKE_APPIMAGE_FUSE=1    run the AppImage through FUSE instead of APPIMAGE_EXTRACT_AND_RUN
#   SMOKE_WGPU_SETTINGS_PRIO=webgl2|""  passed to the app as WGPU_SETTINGS_PRIO; by default
#                            webgl2 when there's no gpu and mesa is older than 24 (22.04)
#   SMOKE_KEEP=1             don't uninstall at the end
#
# needs: bash, apt-get (ubuntu/debian), sudo when not root. exits 0 when every check
# passed (warnings allowed), 1 on the first failure.

set -uo pipefail

usage() {
    sed -n '2,/^$/p' "$0" | sed 's/^# \{0,1\}//'
    exit 2
}

[ $# -eq 1 ] || usage
case "$1" in -h | --help) usage ;; esac
[ -f "$1" ] || { echo "smoke: no such file: $1" >&2; exit 2; }

PKG=$(realpath "$1")
case "$PKG" in
    *.deb) KIND=deb ;;
    *.AppImage | *.appimage) KIND=appimage ;;
    *) echo "smoke: expected a .deb or an .AppImage: $PKG" >&2; exit 2 ;;
esac

HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${SMOKE_OUT:-$PWD/smoke-out/$(basename "$PKG")}
FRAMES=${SMOKE_FRAMES:-300}
FLY_S=${SMOKE_FLY_SECONDS:-10}
NAME=realistic-codrone-sim
mkdir -p "$OUT"
OUT=$(realpath "$OUT")
: >"$OUT/summary.txt"

WARNINGS=0
BG_PIDFILES=()
WORK=""

log() { printf '[smoke %s] %s\n' "$(date +%T)" "$*"; }
note() { echo "$*" >>"$OUT/summary.txt"; }
pass() { log "ok: $*"; note "ok: $*"; }
warn() { log "WARN: $*"; note "WARN: $*"; WARNINGS=$((WARNINGS + 1)); }
fail() {
    log "FAIL: $*"
    note "FAIL: $*"
    exit 1
}
# strip ansi colours from a log, in place, so plain greps work on it
plain() { sed -i 's/\x1b\[[0-9;]*m//g' "$1"; }
has() { grep -q -- "$2" "$1"; }

# --- privileges and the desktop user -------------------------------------------------

if [ "$(id -u)" = 0 ]; then
    SUDO=()
else
    command -v sudo >/dev/null || fail "not root and no sudo: apt-get needs one of them"
    SUDO=(sudo)
fi
apt_get() { "${SUDO[@]}" env DEBIAN_FRONTEND=noninteractive apt-get -q "$@"; }

RUN_USER=""
if [ "$(id -u)" = 0 ] && [ "${SMOKE_AS_ROOT:-0}" != 1 ]; then
    RUN_USER=${SMOKE_USER:-smoke}
    if ! id -u "$RUN_USER" >/dev/null 2>&1; then
        useradd -m -s /bin/bash "$RUN_USER" || fail "could not create the user $RUN_USER"
    fi
    UHOME=$(getent passwd "$RUN_USER" | cut -d: -f6)
else
    UHOME=$HOME
fi

WORK=$(mktemp -d /tmp/codrone-smoke.XXXXXX)
chmod 755 "$WORK"
[ -n "$RUN_USER" ] && chown "$RUN_USER:" "$WORK"

# environment the app and the scripts see; a fresh desktop-like session
USER_ENV=(LANG=C.UTF-8 RUST_BACKTRACE=1)
if [ -z "$RUN_USER" ] && [ "$(id -u)" != 0 ]; then
    # a developer's or CI runner's own account: keep its real data folder out of it
    USER_ENV+=("XDG_DATA_HOME=$WORK/xdg-data")
    DATA="$WORK/xdg-data/codrone-sim"
else
    DATA="$UHOME/.local/share/codrone-sim"
fi
if [ "$KIND" = appimage ] && [ "${SMOKE_APPIMAGE_FUSE:-0}" != 1 ]; then
    # containers have no fuse; the runtime then unpacks to a temp folder and runs from there
    USER_ENV+=(APPIMAGE_EXTRACT_AND_RUN=1)
fi

# run a command as the desktop user, with USER_ENV and any extra VAR=value before it
as_user() {
    if [ -n "$RUN_USER" ]; then
        runuser -u "$RUN_USER" -- env -i HOME="$UHOME" USER="$RUN_USER" LOGNAME="$RUN_USER" \
            SHELL=/bin/bash PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
            "${USER_ENV[@]}" "$@"
    else
        env "${USER_ENV[@]}" "$@"
    fi
}

# start a background process group as the user, recording its pid file. stdin is a pipe
# that stays open, like a terminal's: codrone-sim-headless stops when stdin closes
start_bg() {
    local name=$1
    shift
    local pidfile="$WORK/$name.pid"
    rm -f "$pidfile"
    # shellcheck disable=SC2016 # expanded by the inner bash
    as_user setsid bash -c 'echo $$ >"$0"; exec "$@" < <(exec sleep infinity)' "$pidfile" "$@" \
        >"$OUT/$name.log" 2>&1 &
    for _ in $(seq 50); do
        [ -s "$pidfile" ] && break
        sleep 0.1
    done
    [ -s "$pidfile" ] || fail "$name did not start"
    BG_PIDFILES+=("$pidfile")
}
bg_pid() { cat "$WORK/$1.pid" 2>/dev/null; }
bg_alive() {
    local pid
    pid=$(bg_pid "$1") && [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null
}
# stop a background process group: TERM, then KILL after 10 s
stop_pidfile() {
    local pid
    pid=$(cat "$1" 2>/dev/null) || return 0
    [ -n "$pid" ] || return 0
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
    for _ in $(seq 100); do
        kill -0 "$pid" 2>/dev/null || break
        sleep 0.1
    done
    kill -KILL -- "-$pid" 2>/dev/null || true
    rm -f "$1"
}
stop_bg() { stop_pidfile "$WORK/$1.pid"; }

cleanup() {
    local rc=$?
    for f in "${BG_PIDFILES[@]}"; do stop_pidfile "$f"; done
    [ -n "$WORK" ] && rm -rf "$WORK"
    if [ "$rc" = 0 ]; then
        note "PASS ($WARNINGS warnings)"
        log "PASS: every check passed ($WARNINGS warnings), summary in $OUT/summary.txt"
    else
        note "FAILED"
        log "FAILED, logs and summary in $OUT"
    fi
    # a bind-mounted output folder (docker_smoke.sh): give the files to the folder's owner
    if [ "$(id -u)" = 0 ]; then
        chown -R "$(stat -c %u:%g "$OUT")" "$OUT" 2>/dev/null || true
    fi
    exit "$rc"
}
trap cleanup EXIT

SHOTS="$WORK/shots"
as_user mkdir -p "$SHOTS"

# a subshell: os-release sets NAME too
# shellcheck source=/dev/null
os=$(. /etc/os-release 2>/dev/null && echo "$PRETTY_NAME")
log "package $PKG ($KIND) on ${os:-unknown os}, desktop user ${RUN_USER:-$(id -un)}"
note "package: $(basename "$PKG") ($KIND), $(sha256sum "$PKG" | cut -c1-16)"
note "system: ${os:-unknown}, $(uname -m), user ${RUN_USER:-$(id -un)}"

# --- install -----------------------------------------------------------------------

apt_get update >"$OUT/apt-update.log" 2>&1 || fail "apt-get update failed (network?), see apt-update.log"

# libraries the app opens at run time with dlopen, which apt can't see: measured with
# LD_DEBUG=files under X11 (winit, wgpu's vulkan loader), plus winit's wayland client.
# a desktop install has them all; checked after a .deb install to report what its
# Depends leave to the desktop
DLOPEN_LIBS=(libX11.so.6 libX11-xcb.so.1 libXcursor.so.1 libXi.so.6 libxkbcommon.so.0
    libxkbcommon-x11.so.0 libwayland-client.so.0 libvulkan.so.1)

# ldd on the binaries: a missing library or a too new glibc fails, a weak glibc
# version (rust std built against a newer glibc) only warns
check_ldd() {
    local who=$1 out missing hard weak
    shift
    out=$(for b in "$@"; do ldd "$b" 2>&1; done)
    missing=$(grep '=> not found' <<<"$out" | awk '{print $1}' | sort -u | tr '\n' ' ')
    [ -z "$missing" ] || fail "$who leave libraries the binaries link uninstalled: $missing"
    hard=$(grep -v 'weak version' <<<"$out" | grep -o "version .GLIBC_[0-9.]*. not found (required by [^)]*)" |
        sed -E 's#required by .*/#required by #' | sort -u | tr '\n' ' ')
    [ -z "$hard" ] || fail "a newer glibc than this system's is needed: $hard"
    weak=$(grep -o "weak version .GLIBC_[0-9.]*. not found" <<<"$out" | sort -u | tr '\n' ' ')
    [ -z "$weak" ] || warn "loader: $weak(built against a newer glibc; runs, but says so on every start)"
    pass "ldd: every library the binaries link is installed ($who)"
}

R=""
APP=""
HEADLESS=""
if [ "$KIND" = deb ]; then
    log "apt-get install $(basename "$PKG")"
    # apt needs a path with a slash; a copy in /tmp keeps the _apt sandbox user happy
    cp "$PKG" "$WORK/" && chmod 644 "$WORK/$(basename "$PKG")"
    apt_get install -y "$WORK/$(basename "$PKG")" >"$OUT/apt-install.log" 2>&1 ||
        fail "apt-get install of the .deb failed (unresolvable Depends?), see apt-install.log"
    dpkg-deb -f "$PKG" Package Version Depends Recommends Installed-Size >"$OUT/deb-control.txt"
    pass "apt-get install ./$(basename "$PKG") (Depends: $(dpkg-deb -f "$PKG" Depends | tr -d '\n'))"
    dpkg -L "$NAME" >"$OUT/deb-files.txt" || fail "dpkg -L $NAME: package not registered"
    R=/usr/lib/$NAME
    APP=/usr/bin/$NAME
    HEADLESS=/usr/bin/codrone-sim-headless
    for f in /usr/bin/$NAME /usr/bin/codrone-sim-headless /usr/bin/codrone-sim-calibrate; do
        [ -x "$f" ] || fail "$f missing or not executable"
    done
    rule=/usr/lib/udev/rules.d/99-codrone-edu.rules
    [ -f "$rule" ] || fail "udev rule not installed at $rule"
    if ! has "$rule" 'idVendor}=="0483"' || ! has "$rule" uaccess || ! has "$rule" ID_MM_DEVICE_IGNORE; then
        fail "$rule doesn't look like the CoDrone EDU rule (0483, uaccess, ModemManager ignore)"
    fi
    pass "udev rule at $rule"
    desktop=$(grep -l "Exec=.*$NAME" /usr/share/applications/*.desktop 2>/dev/null | head -1)
    if [ -n "$desktop" ]; then
        pass "menu entry $desktop"
    else
        warn "no .desktop file in /usr/share/applications runs $NAME (no menu entry)"
    fi
    # hard-linked libraries the Depends don't bring in are a packaging bug
    check_ldd "the .deb's Depends" /usr/bin/$NAME /usr/bin/codrone-sim-headless /usr/bin/codrone-sim-calibrate
    absent=()
    ldconfig -p >"$WORK/ldconfig.txt"
    for lib in "${DLOPEN_LIBS[@]}"; do
        has "$WORK/ldconfig.txt" "$lib" || absent+=("$lib")
    done
    if [ ${#absent[@]} -gt 0 ]; then
        warn "not pulled in by the .deb (opened at run time, part of a desktop install): ${absent[*]}"
    fi
else
    log "AppImage: copying to ~/Applications as the user would"
    as_user mkdir -p "$UHOME/Applications"
    cp "$PKG" "$UHOME/Applications/" || fail "could not copy the AppImage"
    APP="$UHOME/Applications/$(basename "$PKG")"
    [ -n "$RUN_USER" ] && chown "$RUN_USER:" "$APP"
    as_user chmod +x "$APP"
    # unpack once to check the layout and to reach the headless binary and the example
    (cd "$WORK" && as_user "$APP" --appimage-extract >/dev/null 2>"$OUT/appimage-extract.log") ||
        fail "--appimage-extract failed, see appimage-extract.log"
    APPDIR="$WORK/squashfs-root"
    R=$APPDIR/usr/lib/$NAME
    HEADLESS=$APPDIR/usr/bin/codrone-sim-headless
    for f in AppRun usr/bin/$NAME usr/bin/codrone-sim-headless usr/bin/codrone-sim-calibrate; do
        [ -e "$APPDIR/$f" ] || fail "AppImage has no $f"
    done
    ls "$APPDIR"/*.desktop >/dev/null 2>&1 || warn "AppImage has no .desktop file at its root"
    pass "AppImage unpacks with AppRun, usr/bin/$NAME and usr/bin/codrone-sim-headless"
fi

# resources every binary reads (docs: contract layout)
HELLO=$R/assets/examples/hello.py
for rel in assets/examples/hello.py profiles/cde-default.toml docs/user-guide.md packaging/linux/99-codrone-edu.rules; do
    [ -e "$R/$rel" ] || fail "resources: $R/$rel missing"
done
ls "$R/assets/courses" >/dev/null 2>&1 || fail "resources: $R/assets/courses missing"
wheel=$(find "$R/wheel" -name 'codrone_sim-*-py3-none-any.whl' 2>/dev/null | sort -V | tail -1)
[ -n "$wheel" ] || fail "resources: no codrone_sim wheel in $R/wheel"
bundled=$(find "$R" -iname 'codrone_edu*' -print -quit)
[ -z "$bundled" ] || fail "resources bundle codrone_edu (no license to ship it): $bundled"
pass "resources under $R: assets, profiles, user guide, udev rule, $(basename "$wheel"), no codrone_edu"

# --- what the user installs per the guide, then the test harness ----------------------

log "installing python3 and python3-venv (user guide step)"
apt_get install -y python3 python3-venv >"$OUT/apt-python.log" 2>&1 ||
    fail "apt-get install python3 python3-venv failed, see apt-python.log"

if [ "${SMOKE_INSTALL_DISPLAY:-0}" = 1 ]; then
    # harness only: a virtual X server, mesa's software vulkan/gl drivers, and the
    # X11/wayland client libraries every desktop has (a server image lacks them)
    harness=(xvfb mesa-vulkan-drivers libvulkan1 libx11-6 libx11-xcb1 libxcursor1 libxi6
        libxkbcommon0 libxkbcommon-x11-0 libwayland-client0 libudev1)
    # the AppImage relies on the desktop's alsa library (the .deb brings its own Depends)
    if [ "$KIND" = appimage ]; then
        if apt-cache show libasound2t64 >/dev/null 2>&1; then harness+=(libasound2t64); else harness+=(libasound2); fi
    fi
    log "installing the display harness: ${harness[*]}"
    apt_get install -y --no-install-recommends "${harness[@]}" >"$OUT/apt-harness.log" 2>&1 ||
        fail "apt-get install of the display harness failed, see apt-harness.log"
    note "harness: ${harness[*]}"
fi
command -v Xvfb >/dev/null || fail "no Xvfb: install xvfb or set SMOKE_INSTALL_DISPLAY=1"
# the AppImage brings no libraries: the system (a desktop, or the harness) has to
[ "$KIND" = appimage ] && check_ldd "the system" "$APPDIR/usr/bin/$NAME" "$HEADLESS" "$APPDIR/usr/bin/codrone-sim-calibrate"

# no gpu and an older mesa (ubuntu 22.04's 23.2): its lavapipe takes about a minute per
# frame on bevy's gpu-driven render paths. webgl2 limits switch those off and it renders
# at the usual llvmpipe speed. SMOKE_WGPU_SETTINGS_PRIO overrides (empty = leave alone)
if [ -n "${SMOKE_WGPU_SETTINGS_PRIO+set}" ]; then
    prio=$SMOKE_WGPU_SETTINGS_PRIO
else
    prio=""
    mesa=$(dpkg-query -W -f='${Version}' mesa-vulkan-drivers 2>/dev/null | sed 's/^[0-9]*://; s/\..*//')
    if ! compgen -G '/dev/dri/renderD*' >/dev/null && [ -n "$mesa" ] && [ "$mesa" -lt 24 ]; then
        prio=webgl2
    fi
fi
if [ -n "$prio" ]; then
    USER_ENV+=("WGPU_SETTINGS_PRIO=$prio")
    warn "no gpu and mesa ${mesa:-?}: rendering with WGPU_SETTINGS_PRIO=$prio (without it lavapipe takes ~1 min per frame)"
fi

# virtual display for every gui run
for n in $(seq 99 140); do
    [ -e "/tmp/.X11-unix/X$n" ] || [ -e "/tmp/.X$n-lock" ] || break
done
start_bg xvfb Xvfb ":$n" -screen 0 1920x1080x24 -nolisten tcp
for _ in $(seq 100); do
    [ -e "/tmp/.X11-unix/X$n" ] && break
    sleep 0.1
done
[ -e "/tmp/.X11-unix/X$n" ] || fail "Xvfb :$n did not come up, see xvfb.log"
USER_ENV+=("DISPLAY=:$n")

# --- 1. launch, load a course, fly 10 s on the keyboard ----------------------------

# one flight run; sets FLY_RC, FLY_START, FLY_END (epoch s)
fly_run() {
    local frames=$1 tag=$2
    log "flight ($tag): --mission solo_piloting --fly-demo --screenshot --frames $frames"
    FLY_START=$(date +%s.%N)
    as_user timeout 900 "$APP" --no-devices --no-discovery --window 1280x720 \
        --mission solo_piloting --fly-demo --screenshot "$SHOTS/fly-$tag.png" --frames "$frames" \
        >"$OUT/fly-$tag.log" 2>&1
    FLY_RC=$?
    FLY_END=$(date +%s.%N)
    plain "$OUT/fly-$tag.log"
}
# seconds between the first demo key press and the screenshot exit
flight_seconds() {
    local ts
    ts=$(grep -m1 -- '-> Holding' "$1" | grep -oE '^[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9:.]+Z?')
    [ -n "$ts" ] || { echo 0; return; }
    python3 -c "print(round($FLY_END - $(date -d "$ts" +%s.%N), 1))"
}

fly_run "$FRAMES" 1
tag=1
flown=$(flight_seconds "$OUT/fly-1.log")
if [ "$FLY_RC" = 0 ] && has "$OUT/fly-1.log" '-> Hovering' &&
    python3 -c "import sys; sys.exit(0 if 0 < $flown < $FLY_S else 1)"; then
    # too few frames for this machine's frame rate: scale and fly again
    more=$(python3 -c "
total = $FLY_END - $FLY_START
fps = ($FRAMES + 30) / total
startup = total - $flown
print(int(fps * (startup + $FLY_S + 3)) + 30)")
    log "flew only ${flown%.*} s with $FRAMES frames; again with $more"
    fly_run "$more" 2
    tag=2
    flown=$(flight_seconds "$OUT/fly-2.log")
fi
flog="$OUT/fly-$tag.log"
cp "$SHOTS/fly-$tag.png" "$OUT/fly.png" 2>/dev/null || true
[ "$FLY_RC" = 0 ] || fail "flight run exited with $FLY_RC (124 = timeout), see $(basename "$flog")"
has "$flog" 'panicked' && fail "the app panicked during the flight, see $(basename "$flog")"
has "$flog" "didn't reach the hover" && fail "the keyboard demo never reached the hover"
has "$flog" '-> Hovering' || fail "no '-> Hovering' in the log: the drone never took off"
python3 -c "import sys; sys.exit(0 if $flown >= $FLY_S else 1)" ||
    fail "flew only ${flown} s (wanted $FLY_S); raise SMOKE_FRAMES"
has "$flog" '\[course\] Fast Track: Solo Piloting' || fail "the solo piloting course never loaded (no '[course] Fast Track: Solo Piloting' line)"
adapter=$(grep -m1 -oE 'AdapterInfo \{ name: "[^"]*"' "$flog" | sed 's/.*name: "//; s/"$//')
startup=$(grep -m1 -oE 'first frame \([A-Za-z]+\) [0-9.]+ s after launch' "$flog")
pass "solo_piloting loaded; keyboard demo took off and hovered, $flown s of flight (adapter ${adapter:-?}${startup:+, $startup})"
[ -f "$OUT/fly.png" ] || fail "no screenshot written"
check=$(python3 "$HERE/png_check.py" --min-width 1280 --min-height 720 "$OUT/fly.png") ||
    fail "screenshot looks blank: $check"
pass "screenshot fly.png, $(stat -c %s "$OUT/fly.png") bytes: ${check#png_check: }"
errors=$(grep -c ' ERROR ' "$flog")
[ "$errors" = 0 ] || warn "$errors ERROR lines in $(basename "$flog"), first: $(grep -m1 ' ERROR ' "$flog" | cut -c1-200)"

# --- 2. python setup ---------------------------------------------------------------

log "realistic-codrone-sim --setup-python (pip downloads codrone-edu from PyPI)"
as_user timeout 900 "$APP" --setup-python >"$OUT/setup-python.log" 2>&1
rc=$?
plain "$OUT/setup-python.log"
[ "$rc" = 0 ] || fail "--setup-python exited with $rc, see setup-python.log"
# "<codrone-sim> run <script>", either part maybe quoted
CS=$(grep 'run scripts with:' "$OUT/setup-python.log" | tail -1 | sed -E 's/.*run scripts with: *//;
    s/[[:space:]]+run[[:space:]]+("[^"]*"|[^[:space:]]+)[[:space:]]*$//; s/^"(.*)"$/\1/')
if [ -z "$CS" ]; then
    CS="$DATA/venv/bin/codrone-sim"
    warn "setup output has no 'run scripts with:' line, using $CS"
fi
as_user test -x "$CS" || fail "setup said to run scripts with $CS, which isn't executable"
vpy=$(dirname "$CS")/python
cde=$(as_user "$vpy" -c 'import importlib.metadata as m; print(m.version("codrone-edu"))' 2>/dev/null) ||
    fail "codrone-edu isn't importable in the setup's python ($vpy)"
csv=$(as_user "$vpy" -c 'import importlib.metadata as m; print(m.version("codrone-sim"))' 2>/dev/null)
pass "--setup-python: $CS (codrone-sim $csv, codrone-edu $cde from PyPI)"

# --- 3. hello.py against the app, then against the headless simulator ----------------

# waits for the simulator named $1 to write running.json
wait_discovery() {
    for _ in $(seq 120); do
        [ -s "$DATA/running.json" ] && return 0
        bg_alive "$1" || return 1
        sleep 0.5
    done
    return 1
}

# runs hello.py with codrone-sim run against simulator $1, checks exit code and output
run_hello() {
    local sim=$1 hlog="$OUT/hello-$1.log"
    as_user timeout 300 "$CS" run "$HELLO" >"$hlog" 2>&1
    local rc=$?
    plain "$hlog"
    [ "$rc" = 0 ] || fail "codrone-sim run hello.py against $sim exited with $rc, see $(basename "$hlog")"
    has "$hlog" 'Flying the SIMULATOR' || fail "no 'Flying the SIMULATOR' banner in $(basename "$hlog")"
    has "$hlog" 'Traceback' && fail "a traceback in $(basename "$hlog")"
    bg_alive "$sim" || fail "$sim died during the script, see $sim.log"
    # hello.py prints the height after takeoff; 0 means the drone stayed down or the
    # library's height request timed out (seen once under heavy load), so only a warning
    local cm
    cm=$(grep -m1 -oE 'Hovering for [0-9]+ seconds at -?[0-9]+ cm' "$hlog" | grep -oE -- '-?[0-9]+ cm' | cut -d' ' -f1)
    if [ -z "$cm" ]; then
        warn "hello.py against $sim printed no 'Hovering ... at N cm' line"
    elif [ "$cm" -lt 30 ]; then
        warn "hello.py against $sim read a height of $cm cm after takeoff"
    fi
    pass "hello.py against $sim: exit 0, banner, last line: $(grep -v '^\s*$' "$hlog" | tail -1 | cut -c1-120)"
}

as_user rm -f "$DATA/running.json"
log "starting the app with discovery, then codrone-sim run hello.py"
start_bg app env CODRONE_SIM_SETUP=skip "$APP" --no-devices --window 1280x720 --fly
wait_discovery app || fail "the app never wrote $DATA/running.json, see app.log"
run_hello app
stop_bg app
plain "$OUT/app.log"
has "$OUT/app.log" 'panicked' && fail "the app panicked, see app.log"

as_user rm -f "$DATA/running.json"
log "starting codrone-sim-headless, then codrone-sim run hello.py"
start_bg headless "$HEADLESS"
wait_discovery headless || fail "codrone-sim-headless never wrote $DATA/running.json, see headless.log"
run_hello headless
stop_bg headless

# --- 4. uninstall ------------------------------------------------------------------

if [ "${SMOKE_KEEP:-0}" = 1 ]; then
    warn "SMOKE_KEEP=1: not uninstalling"
elif [ "$KIND" = deb ]; then
    log "apt-get remove $NAME"
    apt_get remove -y "$NAME" >"$OUT/apt-remove.log" 2>&1 || fail "apt-get remove failed, see apt-remove.log"
    left=$(while read -r f; do [ -f "$f" ] || [ -L "$f" ] && echo "$f"; done <"$OUT/deb-files.txt")
    [ -z "$left" ] || fail "files left after apt-get remove: $(echo "$left" | head -5 | tr '\n' ' ')"
    [ ! -e "$R" ] || fail "$R still exists after apt-get remove: $(find "$R" | head -5 | tr '\n' ' ')"
    status=$(dpkg-query -W -f='${Status}' "$NAME" 2>/dev/null)
    [ "$status" != "install ok installed" ] || fail "dpkg still lists $NAME as installed"
    pass "apt-get remove: every packaged file gone, $R gone (the user data folder stays, as documented)"
else
    rm -f "$APP"
    leftovers=$(find /tmp -maxdepth 1 -name 'appimage_extracted_*' 2>/dev/null | head -3)
    [ -z "$leftovers" ] || warn "AppImage temp folders left in /tmp: $leftovers"
    pass "AppImage removed (a single file; the user data folder stays)"
fi
