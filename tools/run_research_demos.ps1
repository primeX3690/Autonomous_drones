$ErrorActionPreference = 'Stop'
$ProjectRoot = Split-Path -Parent $PSScriptRoot
$BuildDir = Join-Path $ProjectRoot 'build'

function Invoke-Checked([string]$File, [string[]]$Arguments) {
    Write-Host "`n>>> $File $($Arguments -join ' ')" -ForegroundColor Cyan
    & $File @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "Command failed with exit code $LASTEXITCODE : $File"
    }
}

if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
    throw 'CMake 3.22+ not found. Install CMake and reopen PowerShell.'
}
if (-not (Get-Command py -ErrorAction SilentlyContinue)) {
    throw 'Python launcher (py) not found. Install Python 3.10+.'
}

$ConfigureArgs = @('-S', $ProjectRoot, '-B', $BuildDir, '-DBUILD_TESTING=ON')
if ($env:VCPKG_ROOT) {
    $Toolchain = Join-Path $env:VCPKG_ROOT 'scripts/buildsystems/vcpkg.cmake'
    if (Test-Path $Toolchain) {
        $ConfigureArgs += "-DCMAKE_TOOLCHAIN_FILE=$Toolchain"
    }
}
Invoke-Checked 'cmake' $ConfigureArgs
Invoke-Checked 'cmake' @('--build', $BuildDir, '--config', 'Release', '--parallel', '2')
Invoke-Checked 'ctest' @('--test-dir', $BuildDir, '-C', 'Release', '--output-on-failure')
Invoke-Checked 'py' @('-3', '-m', 'unittest', 'discover', '-s', (Join-Path $ProjectRoot 'dashboard_visualizer'), '-p', 'test_*.py', '-v')
Invoke-Checked 'py' @('-3', '-m', 'unittest', 'discover', '-s', (Join-Path $ProjectRoot 'tests/sil'), '-p', 'test_airframe_sizing.py', '-v')
Invoke-Checked 'py' @((Join-Path $ProjectRoot 'tools/airframe_sizing.py'), '--input', (Join-Path $ProjectRoot 'config/airframe_sizing_example.json'), '--output', (Join-Path $BuildDir 'airframe_sizing_result.json'))

$Candidates = @(
    (Join-Path $BuildDir 'Release/aerospace_demo.exe'),
    (Join-Path $BuildDir 'aerospace_demo.exe'),
    (Join-Path $BuildDir 'aerospace_demo')
)
foreach ($Name in @('aerospace_demo', 'mission_demo', 'maritime_patrol_demo')) {
    $Executable = $null
    foreach ($Candidate in $Candidates) {
        $Path = $Candidate -replace 'aerospace_demo', $Name
        if (Test-Path $Path) { $Executable = $Path; break }
    }
    if (-not $Executable) { throw "Could not locate built executable: $Name" }
    Invoke-Checked $Executable @()
}

Write-Host "`nAll builds, tests and software-in-the-loop demos completed." -ForegroundColor Green
Write-Host 'These outputs are research simulations only; no flight hardware is controlled.' -ForegroundColor Yellow
