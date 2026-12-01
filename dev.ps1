# Windows convenience wrapper: forwards to dev.sh inside WSL2.
# Usage (PowerShell):  .\dev.ps1 [shell|build|up|down|exec|doctor] [args]
# Tip: keep this repo inside the WSL filesystem (~/amr-dev), not under C:\ (builds are far slower).
$ErrorActionPreference = "Stop"
if (-not (Get-Command wsl -ErrorAction SilentlyContinue)) {
    Write-Error "WSL is not installed. Run 'wsl --install -d Ubuntu-24.04' in an admin PowerShell, reboot, then retry."
}
$here = (Get-Location).Path
$wslPath = (wsl wslpath -a "$here").Trim()
$cmdArgs = ($args | ForEach-Object { "'" + ($_ -replace "'", "'\''") + "'" }) -join " "
wsl bash -lc "cd '$wslPath' && ./dev.sh $cmdArgs"
exit $LASTEXITCODE
