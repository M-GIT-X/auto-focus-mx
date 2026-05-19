param(
    [string]$Python = "py",
    [string]$Port = "",
    [int]$CameraIndex = 0,
    [switch]$SimulateStage,
    [switch]$SimulateCamera
)

$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
Set-Location $ProjectRoot

if (-not (Test-Path ".\.venv\Scripts\python.exe")) {
    Write-Host "Creating virtual environment: .venv"
    & $Python -3 -m venv .venv
}

Write-Host "Activating virtual environment"
. .\.venv\Scripts\Activate.ps1

Write-Host "Upgrading pip"
python -m pip install --upgrade pip

Write-Host "Installing requirements"
python -m pip install -r requirements.txt

Write-Host "Starting autofocus GUI"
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
