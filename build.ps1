param(
    [ValidateRange(-1,48)][int]$EnablePin = -1,
    [string]$ArduinoCli = 'F:/ARM/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe'
)
$ErrorActionPreference = 'Stop'
if ($EnablePin -ge 0) {
    $config = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'Config.h') -Raw
    $assigned = [regex]::Matches($config,'(?m)^#define\s+PIN_\w+\s+(\d+)') |
        ForEach-Object { [int]$_.Groups[1].Value }
    if ($EnablePin -in $assigned) { throw "GPIO $EnablePin is already assigned in Config.h" }
}
$stageRoot = Join-Path (Split-Path $PSScriptRoot -Parent) ".build-upper4-gateway-$EnablePin"
$sketchPath = Join-Path $stageRoot 'Upper4'
New-Item -ItemType Directory -Force -Path $sketchPath | Out-Null
Get-ChildItem -LiteralPath $PSScriptRoot -File |
    Where-Object { $_.Extension -in '.ino', '.h' } |
    ForEach-Object {
        $destination = Join-Path $sketchPath $_.Name
        if (!(Test-Path -LiteralPath $destination) -or
            (Get-FileHash -LiteralPath $_.FullName).Hash -ne
            (Get-FileHash -LiteralPath $destination).Hash) {
            Copy-Item -LiteralPath $_.FullName -Destination $destination -Force
        }
    }
& $ArduinoCli compile --jobs 6 --fqbn 'esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled' `
    --build-property "compiler.cpp.extra_flags=-DUPPER4_ENABLE_PIN=$EnablePin" `
    --libraries (Join-Path $PSScriptRoot 'libraries') `
    --build-property 'compiler.c.elf.extra_flags=-Wl,--wrap=xTaskCreatePinnedToCore' `
    --build-path (Join-Path $stageRoot 'build') $sketchPath
if ($LASTEXITCODE -ne 0) { throw "Firmware build failed: $LASTEXITCODE" }
