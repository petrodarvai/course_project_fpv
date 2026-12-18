# Adds a box obstacle to the running simulation (for the defence demo).
#   .\scripts\spawn_obstacle.ps1 -X 5.8 -Y 1.4
param([Parameter(Mandatory = $true)][double]$X, [Parameter(Mandatory = $true)][double]$Y,
      [string]$Name = "", [double]$Size = 0.4)
$c = [System.Globalization.CultureInfo]::InvariantCulture
$dockerArgs = @("exec", "fpv-kp", "bash", "/workspace/coursework/scripts/spawn_obstacle.sh",
          $X.ToString($c), $Y.ToString($c))
if ($Name) { $dockerArgs += $Name } else { $dockerArgs += "demo_box_$([int](Get-Date -UFormat %s))" }
$dockerArgs += $Size.ToString($c)
& docker @dockerArgs
