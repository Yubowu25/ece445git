param(
    [string]$Port = '',
    [ValidateSet('usb','uart')][string]$Transport = 'usb',
    [switch]$Coarse,
    [switch]$Pretuned,
    [switch]$Upload,
    [string]$ArduinoCli = 'arduino-cli'
)
# Build (and optionally upload) arm_tracker for mainboard v4.
#   .\arm_tracker\build.ps1 -Upload -Port COM5            normal build
#   .\arm_tracker\build.ps1 -Coarse -Upload -Port COM5    damaged-elbow-servo build
#   .\arm_tracker\build.ps1 -Pretuned -Upload -Port COM5  pre-tuned build (no calibration)
# -Transport uart puts the optional text log on J10 instead of USB.
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
if ($Coarse -and $Pretuned) { throw 'Use -Coarse or -Pretuned, not both.' }
$name = if ($Pretuned) { 'arm_tracker_pretuned' } elseif ($Coarse) { 'arm_tracker_coarse_elbow' } else { 'arm_tracker' }
$sketch = Join-Path $repoRoot $name
$buildPath = Join-Path $repoRoot ".build\$name-$Transport"
$cdc = if ($Transport -eq 'usb') { 'cdc' } else { 'default' }
$fqbn = "esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=$cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled"
& $ArduinoCli compile --fqbn $fqbn --build-path $buildPath $sketch
if ($LASTEXITCODE -ne 0) { throw 'Firmware compilation failed.' }
if ($Upload) {
    if (-not $Port) { throw 'Use -Port COM5 (your actual board port) with -Upload.' }
    & $ArduinoCli upload --fqbn $fqbn --input-dir $buildPath --port $Port $sketch
    if ($LASTEXITCODE -ne 0) { throw 'Firmware upload failed.' }
}
