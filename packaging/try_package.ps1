# Runs an unpacked Windows package as a new operator's machine would: with a path that leads to
# Windows alone. No sound card and no serial port is opened. Where there is a screen, -Window also
# opens the real window, which reads its own picture back.
#
#   powershell -File packaging\try_package.ps1 FOLDER [-Window]
param([Parameter(Mandatory)][string]$Folder, [switch]$Window)
$ErrorActionPreference = 'Stop'

$package = (Resolve-Path $Folder).Path
$env:Path = "$env:SystemRoot\System32;$env:SystemRoot"
$said = [IO.Path]::GetTempFileName()
$errors = [IO.Path]::GetTempFileName()

# It must succeed and say $Words. The window has no console: its words are read from a file.
function Test-Program([string]$Words, [string]$Program, [string]$Argument) {
    $run = Start-Process -FilePath "$package\$Program" -ArgumentList $Argument -PassThru -NoNewWindow `
        -RedirectStandardOutput $said -RedirectStandardError $errors
    $null = $run.Handle  # or the exit code is lost with the process
    if (-not $run.WaitForExit(60000)) {
        $run.Kill()
        throw "$Program $Argument did not end"
    }
    $text = "$(Get-Content -Raw $said)$(Get-Content -Raw $errors)"
    if ($run.ExitCode -ne 0 -or -not $text.Contains($Words)) {
        throw "$Program $Argument ended with $($run.ExitCode), expected `"$Words`", and said: $text"
    }
    Write-Output "ok      $Program $Argument"
}

$version = (Get-Content "$package\PARTS.txt" -TotalCount 1) -replace '^ProjectUltra ([^,]*),.*', '$1'
foreach ($program in Get-ChildItem "$package\*.exe") {
    Test-Program $version $program.Name '--version'
}
Test-Program 'Output devices' 'station_live.exe' '--list'
Test-Program 'Yaesu FT-891' 'station_live.exe' '--radios'
Test-Program '' 'station_live.exe' '--self-test'
Test-Program '' 'ultra_gui.exe' '--self-test'
Test-Program 'Output devices' 'ultra_tnc.exe' '--list'
if ($Window) { Test-Program '' 'ultra_gui.exe' '--check-window' }
foreach ($file in 'GUIDE.txt', 'LICENSE.txt', 'licences\LGPL-2.1.txt') {
    if (-not (Get-Content -Raw "$package\$file")) { throw "$file is empty" }
}
Write-Output 'The package runs.'
