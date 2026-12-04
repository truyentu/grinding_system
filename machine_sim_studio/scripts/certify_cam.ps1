# PowerShell 5.1 wrapper for Closed-Loop Grinder CAM Certification Gate (M10)
param(
    [string]$NcPath = "",
    [switch]$AllWorkspaceNc,
    [string]$MachineId = "mr_ae20_4axis_grinder",
    [string]$ToolRecipe = "10mm_4flute_standard",
    [string]$WheelRecipe = "",
    [string]$FluteCAngles = "",
    [ValidateSet("auto_probe_and_touch_off", "touch_off_only", "raw_wcs")]
    [string]$DatumMode = "auto_probe_and_touch_off",
    [string]$OutDir = "",
    [switch]$NoSecondaryTarget,
    [switch]$RequirePass
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

$StudioRoot = Split-Path -Parent $PSScriptRoot
$PythonExe = Join-Path $StudioRoot "backend\.venv\Scripts\python.exe"
if (-not (Test-Path $PythonExe)) {
    throw "Backend Python venv not found at: $PythonExe"
}

if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path $StudioRoot "certifications\latest"
}

$CliArgs = @(
    "-m", "machine_sim.certification.cli",
    "--machine", $MachineId,
    "--tool-recipe", $ToolRecipe,
    "--datum-mode", $DatumMode,
    "--out-dir", $OutDir
)

if ($AllWorkspaceNc) {
    $CliArgs += "--all-workspace-nc"
} elseif (-not [string]::IsNullOrWhiteSpace($NcPath)) {
    $CliArgs += @("--nc", $NcPath)
} else {
    throw "Provide either -NcPath <path.nc> or -AllWorkspaceNc."
}

if (-not [string]::IsNullOrWhiteSpace($WheelRecipe)) {
    $CliArgs += @("--wheel-recipe", $WheelRecipe)
}
if (-not [string]::IsNullOrWhiteSpace($FluteCAngles)) {
    $CliArgs += @("--flute-c-angles", $FluteCAngles)
}
if ($NoSecondaryTarget) {
    $CliArgs += "--no-secondary-target"
}
if ($RequirePass) {
    $CliArgs += "--require-pass"
}

$PrevPyPath = $env:PYTHONPATH
try {
    $env:PYTHONPATH = Join-Path $StudioRoot "backend\src"
    & $PythonExe @CliArgs
    exit $LASTEXITCODE
} finally {
    $env:PYTHONPATH = $PrevPyPath
}

