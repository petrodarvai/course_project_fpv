<#
.SYNOPSIS
  Runs the test scenarios of the guidelines (table 5) by number.
.DESCRIPTION
  1    T1  system check (simulator, topics, services, TF, pre-arm)
  2    T2  route R07 without an additional obstacle
  3    T3  static obstacle created before take-off
  4    T4  static obstacle and one appearing in flight, both on the path
  5    T5  safety margin study: T3 and T4 with 0.7, 0.8 and 0.9 m (6 flights)
  5.1  T5 with 0.7 m only (T3 + T4), 5.2 - 0.8 m, 5.3 - 0.9 m
  Several numbers run one after another; every flight starts on a freshly
  restarted simulator. Results: results/runs/scen<N>_<time>/ and a line in
  results/experiments.csv. Runs used in the explanatory note are not touched.
.EXAMPLE
  .\scripts\scenario.ps1 1
  .\scripts\scenario.ps1 4 -Rviz
  .\scripts\scenario.ps1 2,3,4
  .\scripts\scenario.ps1 5.3
  .\scripts\scenario.ps1 5 -DryRun
#>
param(
    [Parameter(Mandatory = $true, Position = 0)][string[]]$Number,
    [switch]$Rviz,
    [switch]$DryRun
)
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
$stamp = Get-Date -Format "MMdd_HHmmss"

$margins = @{ "5.1" = @(0.7); "5.2" = @(0.8); "5.3" = @(0.9); "5" = @(0.7, 0.8, 0.9) }
$flights = @()

foreach ($item in ($Number -split "[,\s]+" | Where-Object { $_ })) {
    switch ($item) {
        "1" { $flights += @{ Check = $true; RunId = "scen1_$stamp" } }
        "2" { $flights += @{ Scenario = "t2_no_obstacle"; Margin = 0.8; RunId = "scen2_$stamp" } }
        "3" { $flights += @{ Scenario = "t3_static"; Margin = 0.8; RunId = "scen3_$stamp" } }
        "4" { $flights += @{ Scenario = "t4_dynamic"; Margin = 0.8; RunId = "scen4_$stamp" } }
        { $margins.ContainsKey($_) } {
            foreach ($m in $margins[$item]) {
                foreach ($base in @("t3_static", "t4_dynamic")) {
                    $short = $base.Substring(0, 2)
                    $flights += @{ Scenario = $base; Margin = $m; T5 = $true
                                   RunId = "scen5_${short}_m$($m.ToString('0.0', [Globalization.CultureInfo]::InvariantCulture))_$stamp" }
                }
            }
        }
        default { throw "Unknown scenario '$item'. Use 1, 2, 3, 4, 5, 5.1, 5.2 or 5.3." }
    }
}

Write-Host "Plan ($($flights.Count) step(s)):"
foreach ($f in $flights) {
    if ($f.Check) { Write-Host "  T1 system check -> results/runs/$($f.RunId)/t1_system_check.txt" }
    else { Write-Host "  $($f.Scenario), margin $($f.Margin) m -> results/runs/$($f.RunId)" }
}
if ($DryRun) { return }

$done = @()
$index = 0
foreach ($f in $flights) {
    $index++
    Write-Host ""
    if ($f.Check) {
        Write-Host "=== [$index/$($flights.Count)] T1: system check ==="
        cmd /c "docker compose up -d --force-recreate 2>&1" | Out-Host
        $deadline = (Get-Date).AddSeconds(240)
        do {
            Start-Sleep -Seconds 3
            $logs = cmd /c "docker logs fpv-kp 2>&1" | Out-String
            if ((Get-Date) -gt $deadline) { Write-Host "Simulator is not ready after 240 s"; break }
        } until ($logs -match "MAG0 initial yaw alignment complete")
        Start-Sleep -Seconds 10
        New-Item -ItemType Directory -Force "results/runs/$($f.RunId)" | Out-Null
        docker exec fpv-kp bash /workspace/coursework/scripts/check_system.sh `
            "/workspace/coursework/results/runs/$($f.RunId)/t1_system_check.txt" | Out-Host
        continue
    }
    Write-Host "=== [$index/$($flights.Count)] $($f.Scenario), margin $($f.Margin) m ==="
    & "$PSScriptRoot\run_experiment.ps1" -Scenario $f.Scenario -RunId $f.RunId -SafetyMargin $f.Margin -Rviz:$Rviz
    $summaryFile = "results/runs/$($f.RunId)/summary.json"
    if (Test-Path $summaryFile) {
        $s = Get-Content $summaryFile -Raw | ConvertFrom-Json
        $done += [pscustomobject]@{
            Run = $f.RunId; Scenario = $f.Scenario; Margin = $f.Margin; Result = $s.result
            Points = $s.waypoints_reached; Length_m = $s.planned_length_m; Time_s = $s.mission_time_s
            Replans = $s.replans; Error_m = $s.waypoint_error_mean_m; MinLidar_m = $s.min_lidar_m
        }
    }
}

if ($done.Count -gt 0) {
    Write-Host ""
    Write-Host "=== Summary ==="
    $done | Format-Table -AutoSize | Out-Host
}
