<#
.SYNOPSIS
One-command SS Drone OS demonstration (laptop only).

.EXAMPLE
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode simulation
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode ardupilot
powershell -ExecutionPolicy Bypass -File tools/demo/quickstart.ps1 -Mode px4
#>
param(
    [ValidateSet("simulation", "ardupilot", "px4")]
    [string]$Mode = "simulation",
    [int]$Duration = 180
)

$ErrorActionPreference = "Stop"
$Project = "C:\Users\surya\Downloads\SS drone OS"
Set-Location $Project
$RunId = Get-Date -Format "yyyyMMdd_HHmmss"
$Out = "runs\phase2_$Mode`_$RunId"

function Invoke-Sitl($Wrapper, $Vehicles, $Arguments) {
    $cmd = "bash '$Project/tools/sitl/$Wrapper' --vehicles $Vehicles -- $Arguments"
    wsl -d Ubuntu-22.04 -u root -- bash -c $cmd
    if ($LASTEXITCODE -ne 0) { throw "$Mode demonstration failed with exit $LASTEXITCODE" }
}

switch ($Mode) {
    "simulation" {
        python -m pytest
        python -m drone_os.ui.cli run --scenario scenarios/disaster_response.yaml --out $Out
    }
    "ardupilot" {
        Invoke-Sitl "with_sitl.sh" 1 "/opt/ss-drone-venv/bin/python -m drone_os.ui.cli run --scenario scenarios/sitl_flight.yaml --arm-at 60 --rtl-at 150 --duration $Duration --out $Out"
    }
    "px4" {
        Invoke-Sitl "with_px4.sh" 1 "/opt/ss-drone-venv/bin/python tools/sitl/phase2/px4_mission_probe.py"
    }
}

python -m drone_os.ui.cli verify --audit "$Out\audit.jsonl"
"Run output: $Out"
