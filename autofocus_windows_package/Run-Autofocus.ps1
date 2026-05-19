param(
    [switch]$Install,
    [string]$Port = "",
    [int]$CameraIndex = 0,
    [switch]$SimulateStage,
    [switch]$SimulateCamera
)

$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ProjectRoot

if (-not (Test-Path ".\.venv\Scripts\python.exe")) {
    Write-Host "Virtual environment not found. Creating .venv"
    py -3 -m venv .venv
    $Install = $true
}

. .\.venv\Scripts\Activate.ps1

if ($Install) {
    python -m pip install --upgrade pip
    python -m pip install -r requirements.txt
}

$ArgsList = @()
if ($Port) {
    $ArgsList += "--port"
    $ArgsList += $Port
}
if ($PSBoundParameters.ContainsKey("CameraIndex")) {
    $ArgsList += "--camera-index"
    $ArgsList += "$CameraIndex"
}
if ($SimulateStage) {
    $ArgsList += "--simulate-stage"
}
if ($SimulateCamera) {
    $ArgsList += "--simulate-camera"
}
if ($ArgsList.Count -gt 0) {
    $ArgsList += "--skip-dialog"
}
python .\autofocus_probe_station_gui.py @ArgsList
