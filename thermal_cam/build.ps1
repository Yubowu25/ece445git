param(
    [string]$Port = '',
    [ValidateSet('s3','c6')][string]$Board = 's3',
    [ValidateSet('uart','usb')][string]$Transport = 'uart',
    [switch]$Upload,
    [string]$ArduinoCli = 'arduino-cli',
    [string]$ConfigFile = ''
)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$buildPath = Join-Path $repoRoot ".build\$Board-$Transport"
if ($Board -eq 's3') {
    $cdc = if ($Transport -eq 'usb') { 'cdc' } else { 'default' }
    $fqbn = "esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=$cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled"
} else {
    $fqbn = 'esp32:esp32:esp32c6:CDCOnBoot=cdc,FlashSize=8M,PartitionScheme=default_8MB'
}
$cliArgs = @()
if ($ConfigFile) { $cliArgs += @('--config-file', $ConfigFile) }
& $ArduinoCli @cliArgs compile --fqbn $fqbn --build-path $buildPath $PSScriptRoot
if ($LASTEXITCODE -ne 0) { throw 'Firmware compilation failed.' }
if ($Upload) {
    if (-not $Port) { throw 'Use -Port COM5 (your actual board port) with -Upload.' }
    & $ArduinoCli @cliArgs upload --fqbn $fqbn --input-dir $buildPath --port $Port $PSScriptRoot
    if ($LASTEXITCODE -ne 0) { throw 'Firmware upload failed.' }
}
