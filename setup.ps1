# One-time setup: environment, packages, tests. Unpacks the nuScenes files if they are in Downloads.
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
function Check($what) { if ($LASTEXITCODE -ne 0) { throw "$what failed" } }

if (-not (Test-Path venv)) { py -3.11 -m venv venv; Check "Creating the environment" }
$python = ".\venv\Scripts\python.exe"
& $python -m pip install -r requirements.txt; Check "Installing packages"
& $python -m pip install -e .; Check "Installing brakeguard"
& $python -m pytest; Check "Tests"

$data = (& $python -c "from brakeguard.config import load_data_config; print(load_data_config()[0])")
$mini = "$HOME\Downloads\v1.0-mini.tgz"
$can = "$HOME\Downloads\can_bus.zip"
if ((Test-Path $mini) -and -not (Test-Path "$data\samples\RADAR_FRONT")) { tar -xf $mini -C $data; Check "Unpacking mini" }
if ((Test-Path $can) -and -not (Test-Path "$data\can_bus")) { Expand-Archive $can -DestinationPath $data }

& $python scripts/run_bench.py; Check "Bench"
if (Test-Path outputs\report.html) { Start-Process outputs\report.html } else { Start-Process docs\report.html }
