<#
.SYNOPSIS
  One test run on a freshly started simulator.
.EXAMPLE
  .\scripts\run_experiment.ps1 -Scenario t3_static -RunId t3_run1
  .\scripts\run_experiment.ps1 -Scenario t3_static -RunId t5_m0.7 -SafetyMargin 0.7
  .\scripts\run_experiment.ps1 -Scenario t4_dynamic -RunId video_t4 -Rviz
#>
param(
    [Parameter(Mandatory = $true)][ValidateSet("t2_no_obstacle", "t3_static", "t4_dynamic")][string]$Scenario,
    [Parameter(Mandatory = $true)][string]$RunId,
    [double]$SafetyMargin = 0.8,
    [string]$Algorithm = "D",
    [string]$Smoothing = "until_converged",
    [double]$MaxSpeed = 0.6,
    [double]$ScreenInterval = 4.0,
    [int]$ReadyTimeout = 240,
    [switch]$Rviz
)
# Native tools (docker, ros2) write progress to stderr; check exit codes instead.
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$culture = [System.Globalization.CultureInfo]::InvariantCulture
$margin = $SafetyMargin.ToString($culture)
$speed = $MaxSpeed.ToString($culture)

Write-Host "[1/4] Restarting the simulator (clean start position)..."
cmd /c "docker compose up -d --force-recreate 2>&1" | Out-Host
if ($LASTEXITCODE -ne 0) { throw "docker compose failed" }
$deadline = (Get-Date).AddSeconds($ReadyTimeout)
do {
    Start-Sleep -Seconds 3
    $logs = cmd /c "docker logs fpv-kp 2>&1" | Out-String
    if ((Get-Date) -gt $deadline) { throw "Simulator did not become ready in $ReadyTimeout s" }
} until ($logs -match "MAG0 initial yaw alignment complete")

Write-Host "[2/4] Screenshots every $ScreenInterval s -> results/runs/$RunId/screens"
docker exec -d fpv-kp python3 /workspace/coursework/scripts/capture_screens.py "/workspace/coursework/results/runs/$RunId/screens" $ScreenInterval

Write-Host "[3/4] Mission: scenario=$Scenario margin=$margin algorithm=$Algorithm"
New-Item -ItemType Directory -Force "results/runs/$RunId" | Out-Null
docker exec fpv-kp bash /workspace/coursework/scripts/run_mission.sh `
    "scenario:=$Scenario" "run_id:=$RunId" "safety_margin:=$margin" `
    "algorithm:=$Algorithm" "smoothing_mode:=$Smoothing" "max_speed:=$speed" "rviz:=$(([string]$Rviz.IsPresent).ToLower())" |
    Tee-Object -FilePath "results/runs/$RunId/launch.log" | Out-Host

docker exec fpv-kp pkill -f capture_screens.py | Out-Null
Write-Host "[4/4] Result:"
if (-not (Test-Path "results/runs/$RunId/summary.json")) { throw "No summary.json, see results/runs/$RunId/launch.log" }
$summary = Get-Content "results/runs/$RunId/summary.json" -Raw | ConvertFrom-Json
$summary | Select-Object result, success, waypoints_reached, mission_time_s, replans, planned_length_m, waypoint_error_mean_m, min_lidar_m | Format-List
