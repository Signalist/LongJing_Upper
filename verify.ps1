param(
    [Parameter(Mandatory=$true)][string]$JUnitJar,
    [Parameter(Mandatory=$true)][string]$HamcrestJar
)
$ErrorActionPreference='Stop'
$board = $PSScriptRoot
$workspace = Split-Path $PSScriptRoot -Parent
$src = Join-Path $workspace 'android/app/src/main/java/com/coolrobo/arm'
$tests = Join-Path $workspace 'android/app/src/test/java/com/coolrobo/arm'
$out = Join-Path $workspace '.build-upper4-verify'
New-Item -ItemType Directory -Path $out -Force | Out-Null
$cp = $out, (Resolve-Path -LiteralPath $JUnitJar).Path, (Resolve-Path -LiteralPath $HamcrestJar).Path -join ';'
$fixture = Join-Path $out 'gateway.exe'
& g++ -std=c++17 -Wall -Wextra -Werror (Join-Path $board 'tests/gateway_fixture.cpp') -o $fixture
if ($LASTEXITCODE) {throw 'Gateway fixture build failed'}
$models = Get-ChildItem -LiteralPath $src -Filter '*.java' | Where-Object Name -notin 'BoardLink.java','MainActivity.java'
$cases = Get-ChildItem -LiteralPath $tests -Filter '*Test.java'
& javac -encoding UTF-8 --release 8 -Xlint:-options -classpath $cp -d $out $models.FullName $cases.FullName
if ($LASTEXITCODE) {throw 'Java test build failed'}
$names = $cases | ForEach-Object { 'com.coolrobo.arm.' + $_.BaseName }
& java "-Dgateway=$fixture" -cp $cp org.junit.runner.JUnitCore $names
if ($LASTEXITCODE) {throw 'Android or cross-language tests failed'}
& python -B -m unittest discover -s (Join-Path $board 'tests') -p 'test*.py'
if ($LASTEXITCODE) {throw 'Upper regressions failed'}
