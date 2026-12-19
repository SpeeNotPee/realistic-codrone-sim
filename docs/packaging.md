# Packaging and releases

How the installable packages are built, what goes where on each platform, how the
programs find their files once installed, and how to cut a release. Spec: "Packaging
and platforms" and milestone M8 in `docs/SPEC.md`.

## What gets built

| Platform | File | Built by | Size (0.1.0) |
|---|---|---|---|
| Linux (Ubuntu 22.04, 24.04, any distro with Vulkan) | `realistic-codrone-sim_<ver>_amd64.deb` | `packaging/build.sh` | 25 MB (135 MB installed) |
| Linux, no install | `realistic-codrone-sim_<ver>_x86_64.AppImage` | `packaging/build.sh` | 38 MB |
| Windows 10 and 11, x64 | `realistic-codrone-sim_<ver>_x64-setup.exe` (NSIS, per-user) | `packaging/build.sh` in Git Bash, CI | about 27 MB (see below) |
| Python 3.9+ | `codrone_sim-<ver>-py3-none-any.whl` | `pip wheel` / `uv build` | 60 kB |

The spec limits an installer to 500 MB. The Linux sizes were measured on a local build;
the Windows size was measured by compiling the installer script on Linux with the Linux
binaries standing in for the `.exe` files, so the real number comes from CI.

Every package holds the three programs (`realistic-codrone-sim`, the app;
`codrone-sim-headless`, the simulator for scripts; `codrone-sim-calibrate`, the
calibration command line) and the resource folder described below, including the
`codrone-sim` wheel. The Robolink `codrone-edu` library is never bundled: it has no
license, so users install it from PyPI (`realistic-codrone-sim --setup-python` does that).

## Building locally

Needs the pinned Rust toolchain, [cargo-packager](https://github.com/crabnebula-dev/cargo-packager)
0.11.8, `uv` (or `python3` with `pip`) for the wheel, and on Linux `dpkg-deb`, `strip` and
`curl`. The first AppImage build downloads linuxdeploy, its AppImage plugin and the
AppImage runtime into `~/.cache/.cargo-packager`; the first Windows build downloads NSIS.

```bash
cargo install cargo-packager --locked --version 0.11.8
packaging/build.sh                    # linux: .deb and AppImage; windows (git bash): the installer
packaging/build.sh --formats deb      # one format
packaging/build.sh --no-build         # package the binaries already in target/release
packaging/build.sh --wheel-dir DIR    # use DIR/codrone_sim-*.whl instead of building the wheel
```

Everything lands in `target/packaging/` (already ignored by git):

- `bin/`: copies of the release binaries, stripped on Linux (the release profile itself
  is unchanged; MSVC keeps symbols in `.pdb` files, so Windows binaries are small already)
- `stage/`: the resource folder as it will be installed (`assets/`, `profiles/`,
  `wheel/`, `docs/`)
- the packages, and `.cargo-packager/` with cargo-packager's intermediate files

`build.sh` stops when the versions in `Cargo.toml` (workspace), `python/pyproject.toml`
and `packaging/packager.toml` differ. When `docs/user-guide.md` is missing it packages a
short placeholder that points to the online copy, so packaging works while the guide is
being written; pictures in `docs/images/user-guide/` are copied with the guide.

Linux packages built on a newer system than Ubuntu 22.04 need a newer glibc for some
optional functions (a local Debian 13 build references `GLIBC_2.39` weakly; Ubuntu 22.04
then prints a warning at start-up). Release packages are built on `ubuntu-22.04` in CI,
which keeps the requirement at glibc 2.35. Check a binary with
`objdump -T target/packaging/bin/realistic-codrone-sim | grep -o 'GLIBC_[0-9.]*' | sort -uV | tail -n 1`.

The Windows installer can only be built on Windows (CI does it). To check the
installer script on Linux, install `makensis` (Debian package `nsis`), copy the binaries
in `target/packaging/bin` to `<name>.exe` and run
`cargo packager -c packaging/packager.toml -f nsis`. The result contains Linux binaries
and is for checking only; delete it.

### Files in `packaging/`

| File | Purpose |
|---|---|
| `packager.toml` | cargo-packager configuration: names, binaries, resources, `.deb` dependencies, desktop entry, NSIS options |
| `build.sh` | the build steps above |
| `icons/` | app icon: `32x32` to `512x512` PNGs (Linux) and `icon.ico` (installer); `make_icons.py` redraws them (`uv run --no-project --with pillow packaging/icons/make_icons.py`) |
| `linux/main.desktop.hbs` | desktop entry template for the `.deb` and the AppImage |
| `linux/99-codrone-edu.rules` | udev rule for the controller (access without the `dialout` group, ModemManager keeps off) |
| `linux/postinst`, `linux/postrm` | `.deb` maintainer scripts: reload udev rules so an already plugged-in controller gets the rule |
| `windows/installer.nsi` | cargo-packager 0.11.8's NSIS template with one fix: its uninstaller left nested resource folders behind (it lists only folders that hold files directly and removes parents before children), so ours also removes `assets`, `profiles`, `wheel` and `docs` recursively. Refresh it from the new template when cargo-packager is upgraded |

cargo-packager has no field for `Recommends:` and no maintainer scripts, so `build.sh`
unpacks the finished `.deb` with `dpkg-deb -R`, adds both and packs it again
(`dpkg-deb --root-owner-group -Zxz -b`). The files inside don't change, so the md5sums
stay valid.

## Layout per platform

The resource folder `R` holds everything the programs read besides the user's own data:

```text
R/assets/...                                   the repo's assets/ (ui, presets, scenes, courses, calibration, examples)
R/profiles/*.toml                              drone profiles and tables
R/wheel/codrone_sim-<ver>-py3-none-any.whl     the codrone-sim Python package
R/wheel/pyserial-3.5-py2.py3-none-any.whl      its one dependency (BSD licence), so the setup works offline
R/docs/user-guide.md                           the user guide (and docs/images/user-guide/ when present)
R/packaging/linux/99-codrone-edu.rules         Linux only
```

| | Programs | `R` | Also installed |
|---|---|---|---|
| `.deb` | `/usr/bin/` | `/usr/lib/realistic-codrone-sim/` | `/usr/lib/udev/rules.d/99-codrone-edu.rules`, `/usr/share/applications/realistic-codrone-sim.desktop`, icons in `/usr/share/icons/hicolor/<size>/apps/` |
| AppImage | `$APPDIR/usr/bin/` | `$APPDIR/usr/lib/realistic-codrone-sim/` | nothing; the udev rule must be installed by hand (see the comment in the rule file) |
| Windows | `%LOCALAPPDATA%\Realistic CoDrone Sim\` | the same folder | Start menu shortcut, optional desktop shortcut, uninstaller (Apps and features) |
| Repo checkout | `target/<profile>/` | the repo root | |

The Windows installer installs for the current user only and doesn't ask for
administrator rights. Its uninstaller offers (unticked) to delete the user data folder
`%APPDATA%\CoDroneSim` too.

User data (settings, user profiles, courses, sessions, the Linux Python venv) never
goes into `R`: it stays in `%APPDATA%\CoDroneSim` or `~/.local/share/codrone-sim`
(`device_emulator::args::data_dir()`).

### `.deb` dependencies

`Depends:` lists the libraries the programs link (glibc 2.35 or newer, libgcc, ALSA,
udev) and the ones Bevy and winit open at run time (Vulkan loader, X11, xkbcommon,
Wayland client; checked with `LD_DEBUG=files`). ALSA's package was renamed
`libasound2t64` in Ubuntu 24.04, hence `libasound2t64 | libasound2`. `Recommends:`
`mesa-vulkan-drivers` (Vulkan for Intel and AMD graphics) and `python3-venv` (Ubuntu's
Python can't create the setup's virtual environment without it). The AppImage carries
`libudev` and `libcap` from the build system and uses the system's ALSA, Vulkan and
display libraries.

## How the programs find their files

`device_emulator::install` (`crates/device-emulator/src/install.rs`) is the one place
that knows the layouts. `resource_roots()` returns the candidate folders, best first:

1. `$CODRONE_SIM_RESOURCES`, when set
2. for each folder `a` from the running program's folder upwards: `a`, then
   `a/lib/realistic-codrone-sim` (so `/usr/bin` finds `/usr/lib/realistic-codrone-sim`,
   the AppImage's `usr/bin` its own `usr/lib/...`, and `target/debug` the repo root)
3. the working directory and its parents
4. the source tree the binary was built from

`find_resource("profiles/cde-default.toml")` returns the first existing match. The
default drone profile (`device_emulator::args`), the element library fallback
(`device_emulator::course`), the app's assets folder (`app::ui::data::assets_dir`, where
`CODRONE_SIM_ASSETS` still comes first) and the calibration screen's bundled profiles
use it. In a repo checkout the results are the same as before packaging existed.

## Releases

`.github/workflows/release.yml` runs on a manual start (`workflow_dispatch`) and on
pushed tags `v*`:

1. `wheel`: builds the wheel once (artifact `wheel`); on a tag it also checks that the
   tag matches the workspace version
2. `linux` on `ubuntu-22.04` and `windows` on `windows-latest`: `packaging/build.sh
   --wheel-dir wheel`, so all packages carry the same wheel (artifacts `linux-packages`
   with the `.deb` and the AppImage, `windows-installer` with the setup `.exe`)
3. `smoke`: `.github/workflows/smoke.yml` installs those artifacts on clean systems,
   flies and runs the example script (`docs/smoke-tests.md`)
4. `release`, tag pushes only: a **draft** GitHub release named after the tag, with the
   wheel, the three packages and `SHA256SUMS.txt`. Only this job may write to the
   repository. A manual run never creates a release; its artifacts stay on the run's
   page.

To cut a release:

1. Set the new version in `Cargo.toml` (`[workspace.package]`), `python/pyproject.toml`
   and `packaging/packager.toml`, run `cargo build` (updates `Cargo.lock`), and note it
   in `docs/PROGRESS.md`.
2. Optionally start the release workflow by hand on `main` first and try the packages.
3. Commit, then `git tag v0.2.0 && git push origin v0.2.0`.
4. When the run is green, open the draft release, check the files and notes, and
   publish it. Before each release, run the smoke test on a Windows PC if one is
   available (spec).

### Windows SmartScreen

The installer and the programs are not code-signed. On first run Windows SmartScreen
shows "Windows protected your PC"; choose **More info**, then **Run anyway**. Downloads
of unsigned files can also get a warning in the browser. Signing is optional (spec): it
would need a certificate and `[windows]` settings in `packager.toml`
(`certificateThumbprint` or `signCommand`).

## Known gaps

- The Windows programs have no embedded icon, so the Start menu shortcut shows the
  generic program icon (the installer has the app icon). Embedding one needs a build
  script in `crates/app` (for example with the `winresource` crate).
- The window doesn't set a Wayland app id, so some Wayland docks may not match the
  window to the desktop entry (X11 uses the binary name, which the entry's
  `StartupWMClass` names).
- No AppStream metadata (`usr/share/metainfo`), so software centres show little about
  the `.deb`; linuxdeploy warns about it.
- cargo-packager 0.11.8 workarounds in `build.sh`: it saves the AppRun it downloads with
  mode 0764, which current appimagetool refuses, so `build.sh` fetches it first with mode
  0755; the config sets `name`, without which a `--config` file next to no `Cargo.toml`
  fails to load.
