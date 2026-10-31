param(
    [string]$ArduinoCli = 'F:/ARM/Arduino IDE/resources/app/lib/backend/resources/arduino-cli.exe'
)
$ErrorActionPreference = 'Stop'
$stageRoot = Join-Path (Split-Path $PSScriptRoot -Parent) '.build-upper3-a'
$sketchPath = Join-Path $stageRoot 'Upper3.0'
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
& $ArduinoCli compile --fqbn 'esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,PSRAM=disabled' `
    --libraries (Join-Path $PSScriptRoot 'libraries') `
    --build-property 'compiler.c.elf.extra_flags=-Wl,--wrap=xTaskCreatePinnedToCore' `
    --build-path (Join-Path $stageRoot 'build') $sketchPath
if ($LASTEXITCODE -ne 0) { throw "Firmware build failed: $LASTEXITCODE" }
