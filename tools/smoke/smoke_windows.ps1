# clean-machine smoke test for the windows installer (docs/smoke-tests.md).
#
# silent per-user install (NSIS /S), checks the files, the Start menu shortcut and the
# uninstall entry; flies the keyboard demo on the solo piloting course and checks the
# screenshot; runs `realistic-codrone-sim --setup-python`; runs the example script with
# `codrone-sim run` against the app and against codrone-sim-headless; silent uninstall.
#
# usage: smoke_windows.ps1 [-Installer] setup.exe [-Out DIR] [-Gui require|optional|skip]
#          [-Frames N] [-FlySeconds S] [-Python PATH] [-Keep]
#   -Gui optional: a machine that can't render (no gpu, no WARP) only warns for the
#                  flight and runs the script against codrone-sim-headless alone
# windows powershell 5.1 or pwsh 7. exits 0 when every check passed, 1 on a failure.

[CmdletBinding()]
param(
    [Parameter(Mandatory = $true, Position = 0)] [string] $Installer,
    [string] $Out = 'smoke-out',
    [ValidateSet('require', 'optional', 'skip')] [string] $Gui = 'require',
    [int] $Frames = 300,
    [double] $FlySeconds = 10,
    [string] $Python = '',
    [switch] $Keep
)

Set-StrictMode -Version 3
$ErrorActionPreference = 'Stop'

$Exe = 'realistic-codrone-sim.exe'
$script:Warnings = 0
$script:Background = @()

New-Item -ItemType Directory -Force -Path $Out | Out-Null
$Out = (Resolve-Path $Out).Path
$Summary = Join-Path $Out 'summary.txt'
Set-Content -Path $Summary -Value @() -Encoding utf8

function Write-Step([string] $msg) { Write-Host ("[smoke {0:HH:mm:ss}] {1}" -f (Get-Date), $msg) }
function Add-Note([string] $msg) { Add-Content -Path $Summary -Value $msg -Encoding utf8 }
function Pass([string] $msg) { Write-Step "ok: $msg"; Add-Note "ok: $msg" }
function Warn([string] $msg) {
    Write-Step "WARN: $msg"
    Add-Note "WARN: $msg"
    $script:Warnings++
    if ($env:GITHUB_ACTIONS) { Write-Host "::warning::$msg" }
}
$script:FailMessage = $null
function Fail([string] $msg) { $script:FailMessage = $msg; throw "smoke: $msg" }

# quote one command line argument for CreateProcess
function ConvertTo-Arg([string] $a) {
    if ($a -eq '') { return '""' }
    if ($a -notmatch '[\s"]') { return $a }
    return '"' + ($a -replace '(\\*)"', '$1$1\"' -replace '(\\+)$', '$1$1') + '"'
}

# start a process with stdout and stderr in $Out\<name>.out.log / .err.log
function Start-Logged([string] $name, [string] $file, [string[]] $argv, [hashtable] $envVars = @{}) {
    $saved = @{}
    foreach ($k in $envVars.Keys) {
        $saved[$k] = [Environment]::GetEnvironmentVariable($k)
        [Environment]::SetEnvironmentVariable($k, $envVars[$k])
    }
    try {
        $start = @{
            FilePath               = $file
            RedirectStandardOutput = (Join-Path $Out "$name.out.log")
            RedirectStandardError  = (Join-Path $Out "$name.err.log")
            PassThru               = $true
            NoNewWindow            = $true
        }
        if ($argv.Count -gt 0) { $start.ArgumentList = (($argv | ForEach-Object { ConvertTo-Arg $_ }) -join ' ') }
        $p = Start-Process @start
        # reading the handle now keeps ExitCode available after the process ends
        $null = $p.Handle
        return $p
    } finally {
        foreach ($k in $saved.Keys) { [Environment]::SetEnvironmentVariable($k, $saved[$k]) }
    }
}

# both logs of a run as one string, ansi colours removed
function Get-RunLog([string] $name) {
    $text = ''
    foreach ($ext in 'out', 'err') {
        $f = Join-Path $Out "$name.$ext.log"
        if (Test-Path $f) { $text += (Get-Content -Raw -Path $f) + "`n" }
    }
    return ($text -replace ([char]27 + '\[[0-9;]*m'), '')
}

# run to completion with a timeout; returns the exit code (-1 on timeout)
function Invoke-Logged([string] $name, [string] $file, [string[]] $argv, [int] $timeoutS, [hashtable] $envVars = @{}) {
    $p = Start-Logged $name $file $argv $envVars
    if (-not $p.WaitForExit($timeoutS * 1000)) {
        Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue
        return -1
    }
    $p.WaitForExit()
    return $p.ExitCode
}

# start a simulator in the background through cmd.exe, output in the log files. its stdin
# is a pipe this script holds open, as a terminal's is: codrone-sim-headless stops when
# its stdin closes
function Start-Background([string] $name, [string] $file, [string[]] $argv, [hashtable] $envVars = @{}) {
    $line = ((@($file) + $argv) | ForEach-Object { '"' + $_ + '"' }) -join ' '
    $outLog = Join-Path $Out "$name.out.log"
    $errLog = Join-Path $Out "$name.err.log"
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = Join-Path $env:SystemRoot 'System32\cmd.exe'
    $psi.Arguments = '/d /s /c "' + $line + ' > "' + $outLog + '" 2> "' + $errLog + '""'
    $psi.UseShellExecute = $false
    $psi.RedirectStandardInput = $true
    $psi.CreateNoWindow = $true
    foreach ($k in $envVars.Keys) { $psi.EnvironmentVariables[$k] = $envVars[$k] }
    $p = [System.Diagnostics.Process]::Start($psi)
    $script:Background += $p
    return $p
}

# close their stdin (the headless simulator then stops cleanly), kill what's left
function Stop-Background {
    foreach ($p in $script:Background) {
        if ($p.HasExited) { continue }
        try { $p.StandardInput.Close() } catch { Write-Verbose "stdin: $_" }
        if (-not $p.WaitForExit(10000)) { & taskkill.exe /T /F /PID $p.Id 2>&1 | Out-Null }
    }
    $script:Background = @()
}

function Find-Python {
    if ($Python) { return $Python }
    foreach ($c in 'python', 'py') {
        $cmd = Get-Command $c -ErrorAction SilentlyContinue
        if ($cmd) { return $cmd.Source }
    }
    Fail 'no python on PATH: install Python 3.9 or later from python.org first (user guide)'
}

$failed = $null
try {
    if (-not (Test-Path $Installer)) { Fail "no such installer: $Installer" }
    $Installer = (Resolve-Path $Installer).Path
    $os = Get-CimInstance Win32_OperatingSystem
    $hash = (Get-FileHash -Algorithm SHA256 $Installer).Hash.Substring(0, 16).ToLower()
    Add-Note "package: $(Split-Path -Leaf $Installer), $hash"
    Add-Note "system: $($os.Caption) $($os.Version), user $env:USERNAME"
    Write-Step "installer $Installer on $($os.Caption) $($os.Version)"

    # --- install ---------------------------------------------------------------------

    $code = Invoke-Logged 'install' $Installer @('/S') 600
    if ($code -ne 0) { Fail "installer /S exited with $code" }
    $uninstallKeys = 'HKCU:\Software\Microsoft\Windows\CurrentVersion\Uninstall\*'
    $entry = Get-ItemProperty $uninstallKeys -ErrorAction SilentlyContinue |
        Where-Object { $_.PSObject.Properties['DisplayName'] -and $_.DisplayName -like '*CoDrone*' } |
        Select-Object -First 1
    if (-not $entry) { Fail "no per-user uninstall entry (HKCU ...\Uninstall) names CoDrone" }
    $machineEntry = Get-ItemProperty 'HKLM:\Software\Microsoft\Windows\CurrentVersion\Uninstall\*' -ErrorAction SilentlyContinue |
        Where-Object { $_.PSObject.Properties['DisplayName'] -and $_.DisplayName -like '*CoDrone*' }
    if ($machineEntry) { Warn 'an uninstall entry also exists under HKLM: the install was not per-user only' }
    $uninstaller = ($entry.UninstallString -replace '^"([^"]+)".*$', '$1') -replace '^(\S+\.exe).*$', '$1'
    $installDir = if ($entry.PSObject.Properties['InstallLocation'] -and $entry.InstallLocation) {
        $entry.InstallLocation.Trim('"')
    } else { Split-Path -Parent $uninstaller }
    $app = Join-Path $installDir $Exe
    $headless = Join-Path $installDir 'codrone-sim-headless.exe'
    foreach ($f in $app, $headless, (Join-Path $installDir 'codrone-sim-calibrate.exe'), $uninstaller) {
        if (-not (Test-Path $f)) { Fail "installed file missing: $f" }
    }
    Pass "installed per-user to $installDir ($($entry.DisplayName) $($entry.DisplayVersion))"

    foreach ($rel in 'assets\examples\hello.py', 'profiles\cde-default.toml', 'docs\user-guide.md', 'assets\courses') {
        if (-not (Test-Path (Join-Path $installDir $rel))) { Fail "resources: $rel missing in $installDir" }
    }
    $wheel = Get-ChildItem (Join-Path $installDir 'wheel') -Filter 'codrone_sim-*-py3-none-any.whl' -ErrorAction SilentlyContinue |
        Select-Object -Last 1
    if (-not $wheel) { Fail "resources: no codrone_sim wheel in $installDir\wheel" }
    $bundled = Get-ChildItem $installDir -Recurse -Filter 'codrone_edu*' -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($bundled) { Fail "the install bundles codrone_edu (no license to ship it): $($bundled.FullName)" }
    $hello = Join-Path $installDir 'assets\examples\hello.py'
    Pass "resources: assets, profiles, user guide, $($wheel.Name), no codrone_edu"

    $startMenu = Join-Path $env:APPDATA 'Microsoft\Windows\Start Menu\Programs'
    $lnk = Get-ChildItem $startMenu -Recurse -Filter '*.lnk' | Where-Object { $_.Name -like '*CoDrone*' } | Select-Object -First 1
    if (-not $lnk) { Fail "no Start menu shortcut named *CoDrone* under $startMenu" }
    $target = (New-Object -ComObject WScript.Shell).CreateShortcut($lnk.FullName).TargetPath
    if (-not (Test-Path $target)) { Fail "Start menu shortcut $($lnk.Name) points at a missing $target" }
    Pass "Start menu shortcut $($lnk.Name) -> $target"

    $py = Find-Python
    $data = Join-Path $env:APPDATA 'CoDroneSim'
    $discovery = Join-Path $data 'running.json'

    # --- 1. launch, load a course, fly 10 s on the keyboard ---------------------------

    $guiOk = $false
    if ($Gui -eq 'skip') {
        Warn 'flight check skipped (-Gui skip)'
    } else {
        $flyArgs = @('--no-devices', '--no-discovery', '--window', '1280x720', '--mission', 'solo_piloting', '--fly-demo', '--screenshot')
        $shot = Join-Path $Out 'fly.png'
        $guiError = $null
        $tag = 1
        $frames = $Frames
        while ($true) {
            Write-Step "flight ($tag): --mission solo_piloting --fly-demo --screenshot --frames $frames"
            Remove-Item $shot -ErrorAction SilentlyContinue
            $t0 = [DateTimeOffset]::UtcNow
            $code = Invoke-Logged "fly-$tag" $app ($flyArgs + @($shot, '--frames', "$frames")) 900
            $t1 = [DateTimeOffset]::UtcNow
            $flog = Get-RunLog "fly-$tag"
            $flown = 0.0
            if ($flog -match '(?m)^(\d{4}-\d\d-\d\dT[\d:.]+Z?)\s.*-> Holding') {
                $flown = ($t1 - [DateTimeOffset]::Parse($Matches[1], [Globalization.CultureInfo]::InvariantCulture)).TotalSeconds
            }
            if ($tag -eq 1 -and $code -eq 0 -and $flog -match '-> Hovering' -and $flown -gt 0 -and $flown -lt $FlySeconds) {
                $total = ($t1 - $t0).TotalSeconds
                $fps = ($frames + 30) / $total
                $frames = [int]($fps * ($total - $flown + $FlySeconds + 3)) + 30
                Write-Step ("flew only {0:N1} s; again with {1} frames" -f $flown, $frames)
                $tag = 2
                continue
            }
            break
        }
        if ($code -ne 0) { $guiError = "flight run exited with $code (-1 = timeout), see fly-$tag.*.log" }
        elseif ($flog -match 'panicked') { $guiError = "the app panicked during the flight, see fly-$tag.err.log" }
        elseif ($flog -match "didn't reach the hover") { $guiError = 'the keyboard demo never reached the hover' }
        elseif ($flog -notmatch '-> Hovering') { $guiError = "no '-> Hovering' in the log: the drone never took off" }
        elseif ($flown -lt $FlySeconds) { $guiError = ("flew only {0:N1} s (wanted {1}); raise -Frames" -f $flown, $FlySeconds) }
        elseif (-not (Test-Path $shot)) { $guiError = 'no screenshot written' }
        else {
            $check = & $py (Join-Path $PSScriptRoot 'png_check.py') --min-width 1280 --min-height 720 $shot
            if ($LASTEXITCODE -ne 0) { $guiError = "screenshot looks blank: $check" }
        }
        $adapter = if ($flog -match 'AdapterInfo \{ name: "([^"]*)"') { $Matches[1] } else { '?' }
        if ($guiError) {
            if ($Gui -eq 'require') { Fail $guiError }
            Warn "flight check could not pass on this machine (adapter $adapter): $guiError"
        } else {
            $guiOk = $true
            Pass ("keyboard demo took off and hovered on solo_piloting, {0:N1} s of flight (adapter {1})" -f $flown, $adapter)
            Pass "screenshot fly.png, $((Get-Item $shot).Length) bytes: $($check -replace '^png_check: ', '')"
        }
    }

    # --- 2. python setup -------------------------------------------------------------

    Write-Step "realistic-codrone-sim --setup-python (into $py, codrone-edu from PyPI)"
    $setupArgs = @('--setup-python')
    if ($Python) { $setupArgs += @('--python', $Python) }
    $code = Invoke-Logged 'setup-python' $app $setupArgs 900
    $slog = Get-RunLog 'setup-python'
    if ($code -ne 0) { Fail "--setup-python exited with $code, see setup-python.*.log" }
    # the interpreter the setup chose ("python: <path> (<version>)"), else the one on PATH
    $setupPy = $py
    $pyLine = ($slog -split "`r?`n" | Where-Object { $_ -match '^python: ' } | Select-Object -Last 1)
    if ($pyLine -and $pyLine -match '^python:\s*(.+?)\s+\([^)]*\)\s*$' -and (Test-Path $Matches[1].Trim('"'))) {
        $setupPy = $Matches[1].Trim('"')
    }
    $cs = $null
    $line = ($slog -split "`r?`n" | Where-Object { $_ -match 'run scripts with:' } | Select-Object -Last 1)
    # "<codrone-sim> run <script>", either part maybe quoted
    if ($line -and ($line -match 'run scripts with:\s*(.+?)\s+run\s+("[^"]*"|\S+)\s*$')) {
        $cs = $Matches[1].Trim() -replace '^&\s+', ''
        $cs = $cs.Trim('"')
    }
    if (-not $cs -or -not (Test-Path $cs)) {
        Warn "setup output names no runnable codrone-sim ('$line'); using '$setupPy -m codrone_sim'"
        $csFile = $setupPy
        $csArgs = @('-m', 'codrone_sim')
    } else {
        $csFile = $cs
        $csArgs = @()
    }
    $versions = & $setupPy -c "import importlib.metadata as m; print(m.version('codrone-sim'), m.version('codrone-edu'))"
    if ($LASTEXITCODE -ne 0) { Fail "codrone-sim or codrone-edu isn't installed in $setupPy after the setup" }
    Pass "--setup-python into ${setupPy}: $csFile (codrone-sim, codrone-edu: $versions)"

    # --- 3. hello.py against the app, then against the headless simulator ------------

    function Wait-Discovery($proc) {
        for ($i = 0; $i -lt 120; $i++) {
            if ((Test-Path $discovery) -and (Get-Item $discovery).Length -gt 0) { return $true }
            if ($proc.HasExited) { return $false }
            Start-Sleep -Milliseconds 500
        }
        return $false
    }

    function Test-Hello([string] $sim, $proc) {
        $code = Invoke-Logged "hello-$sim" $csFile ($csArgs + @('run', $hello)) 300
        $hlog = Get-RunLog "hello-$sim"
        if ($code -ne 0) { Fail "codrone-sim run hello.py against $sim exited with $code, see hello-$sim.*.log" }
        if ($hlog -notmatch 'Flying the SIMULATOR') { Fail "no 'Flying the SIMULATOR' banner in hello-$sim.out.log" }
        if ($hlog -match 'Traceback') { Fail "a traceback in hello-$sim logs" }
        if ($proc.HasExited) { Fail "$sim died during the script, see $sim.*.log" }
        # hello.py prints the height after takeoff; 0 means the drone stayed down or the
        # library's height request timed out (seen once under heavy load), so only a warning
        if ($hlog -match 'Hovering for \d+ seconds at (-?\d+) cm') {
            if ([int]$Matches[1] -lt 30) { Warn "hello.py against $sim read a height of $($Matches[1]) cm after takeoff" }
        } else { Warn "hello.py against $sim printed no 'Hovering ... at N cm' line" }
        $last = ($hlog -split "`r?`n" | Where-Object { $_.Trim() } | Select-Object -Last 1)
        Pass "hello.py against ${sim}: exit 0, banner, last line: $last"
    }

    if ($guiOk) {
        Remove-Item $discovery -ErrorAction SilentlyContinue
        Write-Step 'starting the app with discovery, then codrone-sim run hello.py'
        $p = Start-Background 'app' $app @('--no-devices', '--window', '1280x720', '--fly') @{ CODRONE_SIM_SETUP = 'skip' }
        if (-not (Wait-Discovery $p)) { Fail "the app never wrote $discovery, see app.*.log" }
        Test-Hello 'app' $p
        Stop-Background
        if ((Get-RunLog 'app') -match 'panicked') { Fail 'the app panicked, see app.err.log' }
    } else {
        Warn 'hello.py against the app skipped (the app could not render here); headless only'
    }

    Remove-Item $discovery -ErrorAction SilentlyContinue
    Write-Step 'starting codrone-sim-headless, then codrone-sim run hello.py'
    $p = Start-Background 'headless' $headless @()
    if (-not (Wait-Discovery $p)) { Fail "codrone-sim-headless never wrote $discovery, see headless.*.log" }
    Test-Hello 'headless' $p
    Stop-Background
    Remove-Item $discovery -ErrorAction SilentlyContinue

    # --- 4. uninstall ----------------------------------------------------------------

    if ($Keep) {
        Warn '-Keep: not uninstalling'
    } else {
        Write-Step "uninstalling with $uninstaller /S"
        $code = Invoke-Logged 'uninstall' $uninstaller @('/S') 300
        if ($code -ne 0) { Fail "uninstaller /S exited with $code" }
        # nsis uninstallers re-run themselves from %TEMP% and return at once: poll
        for ($i = 0; $i -lt 120 -and (Test-Path $app); $i++) { Start-Sleep -Milliseconds 500 }
        if (Test-Path $app) { Fail "$app still there 60 s after the uninstaller" }
        Start-Sleep -Seconds 2
        $left = Get-ChildItem $installDir -Recurse -Force -ErrorAction SilentlyContinue | Select-Object -First 5
        if ($left) { Fail "files left in ${installDir}: $(($left | ForEach-Object Name) -join ', ')" }
        $still = Get-ItemProperty $uninstallKeys -ErrorAction SilentlyContinue |
            Where-Object { $_.PSObject.Properties['DisplayName'] -and $_.DisplayName -like '*CoDrone*' }
        if ($still) { Fail 'the uninstall entry is still registered' }
        if (Test-Path $lnk.FullName) { Fail "Start menu shortcut $($lnk.FullName) still there" }
        Pass "uninstalled: files, shortcut and uninstall entry gone (user data in $data stays)"
    }
} catch {
    $failed = if ($script:FailMessage) { $script:FailMessage }
    else { "unexpected error: $($_.Exception.Message) $($_.InvocationInfo.PositionMessage)" }
} finally {
    Stop-Background
}

if ($failed) {
    Write-Step "FAIL: $failed"
    Add-Note "FAIL: $failed"
    Add-Note 'FAILED'
    if ($env:GITHUB_ACTIONS) { Write-Host "::error::smoke: $failed" }
    $result = 1
} else {
    Add-Note "PASS ($script:Warnings warnings)"
    Write-Step "PASS: every check passed ($script:Warnings warnings), summary in $Summary"
    $result = 0
}
if ($env:GITHUB_STEP_SUMMARY) {
    Add-Content -Path $env:GITHUB_STEP_SUMMARY -Value (@('### windows smoke', '```') + (Get-Content $Summary) + @('```')) -Encoding utf8
}
exit $result
