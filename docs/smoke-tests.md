# Smoke tests for the release packages

The spec asks for each release package to be smoke-tested on a clean machine: launch,
load a course, fly 10 s on the keyboard, run a hello-world script (SPEC, Packaging and
platforms; M8 acceptance: a clean Ubuntu machine and a Windows virtual machine or CI
runner). This page describes the scripts that do it, how to run them locally and in CI,
and the manual checklist for a Windows PC before a release.

| File | What |
| --- | --- |
| `tools/smoke/smoke_linux.sh` | the Linux smoke for a `.deb` or an `.AppImage` |
| `tools/smoke/smoke_windows.ps1` | the Windows smoke for the NSIS `*-setup.exe` |
| `tools/smoke/png_check.py` | screenshot check (size, colours, brightness variance), Python stdlib only |
| `tools/smoke/docker_smoke.sh` | runs the Linux smoke in a throwaway `ubuntu:22.04` / `ubuntu:24.04` container |
| `.github/workflows/smoke.yml` | the reusable workflow `release.yml` calls after it uploads the packages |

## What the Linux smoke checks

`smoke_linux.sh PACKAGE` stops at the first failed check with `FAIL: <reason>` and exit
code 1; warnings are reported but don't fail the run. Every step writes a log next to
`summary.txt` in the output folder (`SMOKE_OUT`, default `./smoke-out/<package>`).

1. **Install.** A `.deb` goes through `apt-get install ./package.deb`, so apt has to resolve
   every `Depends` on a bare system. The smoke then checks: the three binaries in `/usr/bin`,
   the udev rule in `/usr/lib/udev/rules.d/99-codrone-edu.rules` (vendor 0483, `uaccess`,
   ModemManager ignore), the menu entry, `ldd` (a library the binaries link but the
   `Depends` don't bring in fails; a glibc that is too old fails; a weak glibc symbol
   version only warns), and it lists the libraries the app opens at run time (measured
   with `LD_DEBUG=files`: libX11, libX11-xcb, libXcursor, libXi, xkbcommon-x11, Vulkan,
   plus the Wayland client) that the package did not pull in (a warning: a desktop install
   has them). An AppImage is copied to `~/Applications`, made executable and
   unpacked once with `--appimage-extract` to check its layout.
2. **Resources.** In `R` (`/usr/lib/realistic-codrone-sim`, or `usr/lib/realistic-codrone-sim`
   inside the AppImage): `assets/` with the courses and `assets/examples/hello.py`,
   `profiles/cde-default.toml`, `docs/user-guide.md`, the udev rule, exactly one
   `wheel/codrone_sim-*-py3-none-any.whl`, and no `codrone_edu` anywhere (it has no license
   to ship and must come from PyPI).
3. **Python.** `apt-get install python3 python3-venv`, the step the user guide asks for.
4. **Launch, load a course, fly.** Under a virtual X server (Xvfb, software Vulkan):
   `realistic-codrone-sim --no-devices --no-discovery --mission solo_piloting --fly-demo
   --screenshot fly.png --frames N`. The fly demo is the keyboard pilot path: it holds L1
   until the drone takes off, then lets it hover. The smoke checks the exit code, the log
   (`[course] Fast Track: Solo Piloting`, `[demo] ... -> Hovering`, no panic), at least
   10 s between the first key press and the exit, and the screenshot (1280x720, not one
   flat colour). The frame count adapts: if the first run flew less than 10 s on this
   machine's frame rate, it flies once more with enough frames.
5. **Python setup.** `realistic-codrone-sim --setup-python` (venv in
   `~/.local/share/codrone-sim/venv`, the bundled wheel, `codrone-edu` from PyPI, `doctor`).
   The smoke takes the `codrone-sim` command from the setup's `run scripts with:` line and
   checks both packages import in that venv.
6. **Example script.** Starts the app (`--no-devices --fly`, discovery on), waits for
   `running.json`, runs `codrone-sim run R/assets/examples/hello.py` and checks: exit code 0,
   the `Flying the SIMULATOR` banner, no traceback, and the app still running. Then the same
   against the packaged `codrone-sim-headless`.
7. **Uninstall.** `.deb`: `apt-get remove`, then every file `dpkg -L` listed must be gone,
   `R` too, and dpkg must not list the package as installed. AppImage: the file is deleted.
   The user's data folder stays in both cases (documented behaviour).

When the script runs as root (a container), the app, the setup and the scripts run as a
fresh desktop user (`smoke`, created on the fly), so nothing works only because it runs as
root: the package folder is read-only for that user, as on a real machine. When it runs
as a normal user (a CI runner or a VM), `apt-get` goes through `sudo` and the app's data
folder is a temporary `XDG_DATA_HOME`, so the smoke never touches that user's own data.

### Test harness extras

`SMOKE_INSTALL_DISPLAY=1` installs what a server image lacks for the flight check, and only
then: `xvfb mesa-vulkan-drivers libvulkan1 libx11-6 libx11-xcb1 libxcursor1 libxi6
libxkbcommon0 libxkbcommon-x11-0 libwayland-client0 libudev1`, plus `libasound2t64`
(24.04) or `libasound2` (22.04) for the AppImage, which uses the system's ALSA library as
a desktop has it. For a `.deb` these are
installed only after the `Depends` checks, so they can't hide a missing dependency.

Two more adjustments that only apply to the harness:

- **AppImages run without FUSE.** Containers have no FUSE, so the smoke sets
  `APPIMAGE_EXTRACT_AND_RUN=1` (the runtime unpacks to a temporary folder for each launch).
  `SMOKE_APPIMAGE_FUSE=1` runs it the normal way on a machine with FUSE.
- **Ubuntu 22.04's software renderer.** Mesa 23.2's lavapipe (22.04) takes about a minute
  per frame on Bevy's GPU-driven render paths; the newer Mesa in 24.04 (LLVM 20) runs the
  same scene at about 17 frames per second on 16 cores. With no GPU and a Mesa older than 24, the smoke
  starts the app with `WGPU_SETTINGS_PRIO=webgl2` (lower device limits: Bevy then uses its
  CPU paths and skips SSAO, OIT and the atmosphere) and says so in a warning. A 22.04
  machine with a real GPU is not affected. Override with `SMOKE_WGPU_SETTINGS_PRIO`.

### Other settings

| Variable | Default | Effect |
| --- | --- | --- |
| `SMOKE_OUT` | `./smoke-out/<package>` | output folder |
| `SMOKE_FRAMES` | 300 | frames before the flight screenshot (first try) |
| `SMOKE_FLY_SECONDS` | 10 | seconds of flight required after the first key press |
| `SMOKE_USER` | `smoke` | the desktop user when run as root |
| `SMOKE_AS_ROOT` | 0 | 1 runs everything as root |
| `SMOKE_KEEP` | 0 | 1 skips the uninstall |
| `SMOKE_APPIMAGE_FUSE` | 0 | 1 runs the AppImage through FUSE |
| `SMOKE_WGPU_SETTINGS_PRIO` | automatic | `WGPU_SETTINGS_PRIO` for the app (empty: unset) |

## What the Windows smoke checks

`smoke_windows.ps1 -Installer realistic-codrone-sim_<ver>_x64-setup.exe` runs in Windows
PowerShell 5.1 or PowerShell 7 and needs Python 3.9 or later on `PATH` (as the user guide
asks; `-Python PATH` picks another). The same steps as on Linux:

1. **Install.** `setup.exe /S` (silent, per-user, no administrator). Checks: the uninstall
   entry under `HKCU` (and none under `HKLM`), the install folder from its
   `InstallLocation` (default `%LOCALAPPDATA%\Realistic CoDrone Sim`), the three `.exe`
   files and `uninstall.exe`, the resources (as on Linux, next to the exe), no
   `codrone_edu`, and the Start menu shortcut and its target.
2. **Launch, load a course, fly** with the same command line and checks as on Linux; the
   screenshot check uses `png_check.py` with the user's Python.
3. **Python setup.** `realistic-codrone-sim.exe --setup-python` installs into the chosen
   interpreter (the Windows default), then the command from `run scripts with:` is used.
4. **Example script** against the app and against `codrone-sim-headless.exe`. Both are
   started through `cmd.exe` with a stdin pipe the script holds open, because the headless
   simulator stops when its stdin closes.
5. **Uninstall.** `uninstall.exe /S`, then the install folder, the shortcut and the
   uninstall entry must be gone. `%APPDATA%\CoDroneSim` stays.

`-Gui require|optional|skip` (default `require`) decides what happens when the app can't
render: `optional` turns a failed flight check into a warning and runs the example script
against `codrone-sim-headless` only, `skip` doesn't try. Logs, `fly.png` and `summary.txt`
go to `-Out` (default `smoke-out`); on GitHub Actions the summary also goes to the job
summary and failures become annotations.

## Running locally

Linux, in a clean container (any machine with Docker; the package folder and `tools/smoke`
are mounted read-only):

```bash
tools/smoke/docker_smoke.sh ubuntu:24.04 target/packaging/realistic-codrone-sim_0.1.0_amd64.deb
tools/smoke/docker_smoke.sh ubuntu:22.04 target/packaging/realistic-codrone-sim_0.1.0_x86_64.AppImage
```

Each run takes 3 to 5 minutes (apt and PyPI downloads included) and leaves its results in
`target/smoke-out/<image>-<package>/` (or the folder given as a third argument). Look at
`fly.png` as well as `summary.txt`.

Linux, on a fresh Ubuntu VM as a user with `sudo`:

```bash
SMOKE_INSTALL_DISPLAY=1 bash tools/smoke/smoke_linux.sh realistic-codrone-sim_0.1.0_amd64.deb
```

Leave out `SMOKE_INSTALL_DISPLAY` on a desktop VM that has a display; the script still
needs `Xvfb` (`sudo apt install xvfb`) because it renders off-screen.

Windows, in PowerShell on a test VM or PC (not on a machine with the simulator installed
for real use: the smoke uninstalls it):

```powershell
powershell -ExecutionPolicy Bypass -File tools\smoke\smoke_windows.ps1 -Installer .\realistic-codrone-sim_0.1.0_x64-setup.exe
```

## In CI

`.github/workflows/smoke.yml` runs only through `workflow_call`. `release.yml` calls it
after the build jobs (`needs:`), in the same run, so the jobs download the artifacts by
name: `linux-packages` (the `.deb` and the `.AppImage` at the root) and
`windows-installer` (the `*-setup.exe`). Input: `windows-gui` (`optional` by default, see
below).

| Job | Runs on | What |
| --- | --- | --- |
| `linux` | `ubuntu-22.04`, `ubuntu-24.04` runners, `.deb` and `.AppImage` | the smoke on GitHub's full Ubuntu images as the runner user with `sudo` |
| `linux-clean` | `ubuntu:22.04`, `ubuntu:24.04` containers, `.deb` and `.AppImage` | the clean-machine smoke: a bare image, as in `docker_smoke.sh` |
| `windows` | `windows-latest`, Python 3.12 from `actions/setup-python` | `smoke_windows.ps1` with `WGPU_BACKEND=dx12` |

Every job uploads its output folder as an artifact (`smoke-*`, 14 days) and adds its
`summary.txt` to the job summary. The runner images already contain many libraries, so a
missing `Depends` shows up in `linux-clean`, not in `linux`.

**Rendering on the Windows runner.** GitHub's Windows runners have no GPU. Direct3D 12
still offers WARP (the "Microsoft Basic Render Driver"), a software adapter that ships with
Windows, and wgpu accepts it as a CPU adapter; the workflow sets `WGPU_BACKEND=dx12` so
wgpu doesn't look for a Vulkan driver first. Bevy reads `WGPU_BACKEND`, `WGPU_ADAPTER_NAME`,
`WGPU_FORCE_FALLBACK_ADAPTER` and `WGPU_SETTINGS_PRIO` through its default
`WgpuSettings`, which the app uses unchanged, so none of this needs a code change. If WARP
turns out not to work there, the alternative is Mesa's lavapipe for Windows
(`mesa-dist-win`, its `vulkan_lvp.dll` registered as a Vulkan ICD) with
`WGPU_BACKEND=vulkan`. Until a CI run has shown the flight check passing on the runner,
`windows-gui` stays `optional`: the job then still proves the installer, the setup command,
the example script against `codrone-sim-headless` and the uninstaller, and a failed flight
check shows as a warning annotation. Once it passes, call the workflow with
`windows-gui: require`.

## Before a release: the Windows PC checklist

CI can't show what a pilot sees on a real Windows 10 or 11 PC. Before each release, on a PC
that doesn't have the simulator installed (a teammate's laptop is fine):

1. Download the `*-setup.exe` from the draft release. Run it by double-click. Note the
   SmartScreen warning ("Windows protected your PC", More info, Run anyway); the user guide
   must describe the same screens.
2. The installer asks for no administrator rights and offers the Start menu shortcut. Start
   the app from the Start menu.
3. The first-run wizard opens: it finds the installed Python, installs `codrone-sim`, and
   `doctor` passes. Close it; reopen it from the main menu's "Python setup" button.
4. Main menu to a course: open Competition, pick Solo Piloting, start flying. Take off with
   the keyboard (hold E, the L1 button, for 3 s) and fly for about 10 s with W/S and the
   arrow keys: the frame rate is smooth, the sound plays, the HUD shows "pilot: keyboard".
5. Plug in the CoDrone EDU controller (drone off): it appears as a COM port with no driver
   to install, and the app switches to it as the pilot device.
6. With the app open, run the command the wizard printed ("run scripts with: ... run
   ...\assets\examples\hello.py") in a terminal, once in Command Prompt and once in
   PowerShell (which needs `& ` in front of a quoted path): the banner says SIMULATOR,
   the drone takes off, hovers and lands in the app, and the script ends with `Done`.
7. Uninstall from Settings, Apps: the install folder and the Start menu entry are gone;
   `%APPDATA%\CoDroneSim` stays unless its box was ticked.
8. Write the Windows version, the GPU and the result of each step in the release notes
   draft.

## Results of the first runs (M8)

Local runs with `docker_smoke.sh` on a 16-core machine with no GPU passed into the
containers, against the packages built on 2026-12-18 from the working tree (a Debian 13
build host, not the release workflow's Ubuntu 22.04):

| Package | `ubuntu:22.04` | `ubuntu:24.04` |
| --- | --- | --- |
| `.deb` | pass, about 4 min | pass, about 3 min |
| `.AppImage` | fails: the bundled `libudev.so.1` and `libcap.so.2` need glibc 2.36 and 2.38 | first run failed: `--setup-python` found no usable Python; passes since the fix below (re-run 2026-12-18, about 2 min) |

- The `.deb` passed every check on both: apt resolved the `Depends`, the udev rule and menu
  entry landed, the keyboard demo flew 25 to 48 s on Solo Piloting (`fly.png` shows the
  drone hovering at 0.75 m, "pilot: keyboard"), `--setup-python` made the venv with
  `codrone-edu` 2.11 from PyPI, `hello.py` ran against the app and against
  `codrone-sim-headless`, and `apt-get remove` left nothing behind. The same run as a
  normal user with `sudo` (the CI runner path) passed too. Warnings on 22.04: the loader's
  weak `GLIBC_2.39` note (gone when the package is built on 22.04) and the harness's
  `WGPU_SETTINGS_PRIO=webgl2`.
- The AppImage's `AppRun` sets `PYTHONHOME`, `PYTHONPATH` and `LD_LIBRARY_PATH` for
  everything the app starts, so the Python interpreters the setup ran couldn't start. The
  app now removes them from every child process inside an AppImage
  (`device_emulator::install::clean_child_env`); after that the AppImage passed on 24.04,
  with the setup's `hello.py` copied to `~/.local/share/codrone-sim/examples/`. The 22.04
  failure needs the release workflow's ubuntu-22.04 build.
- Against the app (not the headless simulator), `hello.py` sometimes printed a height of
  0 cm right after takeoff when four smoke runs shared the CPU with the software renderer:
  the library's height request got no answer in time. The smoke reports it as a warning.

The Windows smoke and the workflow have only been checked statically so far
(PowerShell's parser and PSScriptAnalyzer, actionlint with shellcheck); the first CI run
of `release.yml` is their first real run.

### First release workflow run (2026-12-18, run 50417131367, manual)

- Packages built on GitHub: Linux on ubuntu-22.04 in 14 min, the Windows installer in
  32 min.
- All eight Linux smokes passed: `.deb` and AppImage on the ubuntu-22.04 and ubuntu-24.04
  runners and in bare `ubuntu:22.04`/`ubuntu:24.04` containers. Built on 22.04, the AppImage
  now runs on 22.04 too.
- Windows smoke: the per-user install, uninstall entry, Start menu shortcut and resources
  passed; `--setup-python` installed codrone-sim and codrone-edu 2.11 (it picked the newest
  Python on the runner, 3.15, not the 3.12 the job set up, because the `py` launcher lists
  it first); `hello.py` against `codrone-sim-headless` passed. The GUI flight check on the
  runner's software adapter (Microsoft Basic Render Driver) wrote no screenshot in 8 min,
  a warning while `windows-gui` is `optional`. The run failed on the uninstall: empty
  folders were left (`assets`, `assets\courses`, `docs`, `docs\images`), because
  cargo-packager's uninstaller lists only folders that hold files directly and removes
  parents before children. Fixed with a copy of its template
  (`packaging/windows/installer.nsi`) that removes the resource folders recursively;
  the next run checks it.

### Second release workflow run (2026-12-18, run 50437384506, manual)

Every job passed: wheel, Linux and Windows packages, the eight Linux smokes and the
Windows smoke, whose uninstall now leaves nothing in the install folder. The Windows GUI
check still wrote no screenshot on the runner's software adapter (a warning), so the app
window on Windows is checked only on a real PC (the manual checklist above).
