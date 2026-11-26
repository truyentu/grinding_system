[CmdletBinding()]
param(
    [int]$Port = 8000,
    [string]$BindHost = "127.0.0.1",
    [switch]$RebuildFrontend,
    [switch]$DryRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = "Stop"

# Refresh PATH from Machine + User Registry so node/npm/uv/python resolve cleanly in fresh shells
$machinePath = [Environment]::GetEnvironmentVariable("Path", "Machine")
$userPath = [Environment]::GetEnvironmentVariable("Path", "User")
$env:Path = "$machinePath;$userPath"

$StudioRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$BackendDir = Join-Path $StudioRoot "backend"
$BackendSrcDir = Join-Path $BackendDir "src"
$FrontendDir = Join-Path $StudioRoot "frontend"
$UvicornExe = Join-Path $BackendDir ".venv\Scripts\uvicorn.exe"
$DistIndex = Join-Path $FrontendDir "dist\index.html"

if (-not (Test-Path -LiteralPath $UvicornExe -PathType Leaf)) {
    Write-Error "Missing backend virtual environment uvicorn executable: $UvicornExe"
    exit 1
}

if ($Port -lt 1 -or $Port -gt 65535) {
    Write-Error "Invalid -Port $Port (expected 1..65535)"
    exit 1
}

$needsBuild = (-not (Test-Path -LiteralPath $DistIndex -PathType Leaf)) -or $RebuildFrontend.IsPresent
if ($needsBuild) {
    $npmCmd = Get-Command "npm.cmd" -ErrorAction SilentlyContinue
    if ($null -eq $npmCmd) {
        $npmCmd = Get-Command "npm" -ErrorAction SilentlyContinue
    }
    if ($null -eq $npmCmd) {
        Write-Error "Cannot build frontend SPA: 'npm.cmd' / 'npm' not found on PATH."
        exit 1
    }
    if ($DryRun.IsPresent) {
        Write-Host "[DRY-RUN] Would build frontend SPA via: $($npmCmd.Source) run build (in $FrontendDir)" -ForegroundColor Yellow
    } else {
        Write-Host "[INFO] Building frontend SPA in $FrontendDir ..." -ForegroundColor Cyan
        Push-Location $FrontendDir
        try {
            & $npmCmd.Source run build
            if ($LASTEXITCODE -ne 0) {
                Write-Error "Frontend build failed with exit code $LASTEXITCODE"
                exit $LASTEXITCODE
            }
        } finally {
            Pop-Location
        }
    }
}

$baseUrl = "http://${BindHost}:${Port}"
$studioUrl = "${baseUrl}/"
$embedUrl = "${baseUrl}/?embed=true&machine=electric_servo_pressbrake_7axis"
$docsUrl = "${baseUrl}/docs"

Write-Host "=== MachineSim Studio v1.1 Single-Port Launcher ===" -ForegroundColor Cyan
Write-Host "Studio Root : $StudioRoot"
Write-Host "Studio URL  : $studioUrl" -ForegroundColor Green
Write-Host "Embed URL   : $embedUrl" -ForegroundColor Green
Write-Host "API Docs    : $docsUrl" -ForegroundColor Green
Write-Host "Launch Cmd  : `"$UvicornExe`" machine_sim.server.app:app --host $BindHost --port $Port"

if ($DryRun.IsPresent) {
    Write-Host "[DRY-RUN] Preflight passed cleanly. Exiting 0." -ForegroundColor Yellow
    exit 0
}

$env:PYTHONPATH = $BackendSrcDir
Push-Location $BackendDir
try {
    & $UvicornExe machine_sim.server.app:app --host $BindHost --port $Port
    exit $LASTEXITCODE
} finally {
    Pop-Location
}
