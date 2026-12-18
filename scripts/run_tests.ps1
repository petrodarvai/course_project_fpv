# Unit tests with coverage in the coursework container (one command).
#   .\scripts\run_tests.ps1
$ErrorActionPreference = "Continue"
Set-Location (Split-Path -Parent $PSScriptRoot)
$running = docker ps --filter "name=^fpv-kp$" --format "{{.Names}}"
if ($running) {
    docker exec fpv-kp bash /workspace/coursework/scripts/run_tests.sh
} else {
    docker compose run --rm --no-deps simulation bash /workspace/coursework/scripts/run_tests.sh
}
exit $LASTEXITCODE
