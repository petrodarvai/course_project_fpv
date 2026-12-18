<#
.SYNOPSIS
  T1 system check and all mission runs of the coursework (T2-T5).
  T5 studies the safety margin 0.7 / 0.8 / 0.9 m on the T3 and T4 scenarios.
  *_run2 repeat T2-T4 with RViz2 to check repeatability.
#>
param([switch]$SkipExisting)
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

Write-Host "=== T1: system check ==="
cmd /c "docker compose up -d --force-recreate 2>&1" | Out-Host
do { Start-Sleep -Seconds 3; $logs = cmd /c "docker logs fpv-kp 2>&1" | Out-String } until ($logs -match "MAG0 initial yaw alignment complete")
Start-Sleep -Seconds 10
New-Item -ItemType Directory -Force results | Out-Null
docker exec fpv-kp bash /workspace/coursework/scripts/check_system.sh /workspace/coursework/results/t1_system_check.txt | Out-Host

$runs = @(
    @{ Scenario = "t2_no_obstacle"; RunId = "t2_run1"; Margin = 0.8 },
    @{ Scenario = "t3_static";      RunId = "t3_run1"; Margin = 0.8 },
    @{ Scenario = "t4_dynamic";     RunId = "t4_run1"; Margin = 0.8 },
    @{ Scenario = "t3_static";      RunId = "t5_t3_m0.7"; Margin = 0.7 },
    @{ Scenario = "t3_static";      RunId = "t5_t3_m0.9"; Margin = 0.9 },
    @{ Scenario = "t4_dynamic";     RunId = "t5_t4_m0.7"; Margin = 0.7 },
    @{ Scenario = "t4_dynamic";     RunId = "t5_t4_m0.9"; Margin = 0.9 },
    @{ Scenario = "t2_no_obstacle"; RunId = "t2_run2"; Margin = 0.8 },
    @{ Scenario = "t3_static";      RunId = "t3_run2"; Margin = 0.8; Rviz = $true },
    @{ Scenario = "t4_dynamic";     RunId = "t4_run2"; Margin = 0.8; Rviz = $true }
)
foreach ($run in $runs) {
    if ($SkipExisting -and (Test-Path "results/runs/$($run.RunId)/summary.json")) {
        Write-Host "=== $($run.RunId): already done ==="; continue
    }
    Write-Host "=== $($run.RunId) ==="
    & "$PSScriptRoot\run_experiment.ps1" -Scenario $run.Scenario -RunId $run.RunId -SafetyMargin $run.Margin -ScreenInterval 2 -Rviz:([bool]$run.Rviz)
}
Write-Host "Analysis: python analysis/analyze.py"
