# Defence demo: clean simulator start and the base mission without scripted
# obstacles. While the drone flies, add an obstacle where the supervisor says:
#   .\scripts\spawn_obstacle.ps1 -X 5.8 -Y 1.4
# Gazebo GUI: http://localhost:6080/vnc.html
# RViz2 (map, C-space, scan, planned and flown path) opens next to Gazebo;
# use -NoRviz to show only Gazebo.
param([string]$RunId = "demo_$(Get-Date -Format yyyyMMdd_HHmmss)", [switch]$NoRviz)
& "$PSScriptRoot\run_experiment.ps1" -Scenario t2_no_obstacle -RunId $RunId -Rviz:(-not $NoRviz)
