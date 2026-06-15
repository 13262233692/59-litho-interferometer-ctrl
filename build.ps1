$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$BuildDir = Join-Path $ProjectRoot "build"
$RustTarget = "x86_64-unknown-linux-gnu"

Write-Host "=== Litho Interferometer Control - Build System ===" -ForegroundColor Cyan

Write-Host "[1/3] Building Rust EKF core (cdylib + staticlib)..." -ForegroundColor Yellow
Push-Location (Join-Path $ProjectRoot "rust\ekf_core")
cargo build --release --target $RustTarget 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "Rust EKF core build FAILED" -ForegroundColor Red
    Pop-Location
    exit 1
}
Pop-Location

Write-Host "[2/3] Building Rust service binary..." -ForegroundColor Yellow
Push-Location (Join-Path $ProjectRoot "rust\service")
cargo build --release --target $RustTarget 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "Rust service build FAILED" -ForegroundColor Red
    Pop-Location
    exit 1
}
Pop-Location

$RustLibDir = Join-Path $ProjectRoot "rust\target\$RustTarget\release"
$EKFStaticLib = Join-Path $RustLibDir "libekf_core.a"

Write-Host "[3/3] Building C++ PCIe DMA capture service..." -ForegroundColor Yellow
if (-not (Test-Path $BuildDir)) {
    New-Item -ItemType Directory -Path $BuildDir | Out-Null
}

Push-Location $BuildDir
cmake .. -DCMAKE_BUILD_TYPE=Release `
         -DEKF_STATIC_LIB="$EKFStaticLib" `
         -DRUST_INCLUDE_DIR="$RustLibDir\..\.." 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "CMake configure FAILED" -ForegroundColor Red
    Pop-Location
    exit 1
}

cmake --build . --config Release -j 2>&1
if ($LASTEXITCODE -ne 0) {
    Write-Host "C++ build FAILED" -ForegroundColor Red
    Pop-Location
    exit 1
}
Pop-Location

Write-Host ""
Write-Host "=== Build Complete ===" -ForegroundColor Green
Write-Host "  C++ Capture:  $BuildDir\cpp\interferometer_capture"
Write-Host "  Rust Service: $RustLibDir\interferometer_service"
Write-Host ""
Write-Host "Run simulation:" -ForegroundColor Cyan
Write-Host "  ./build/cpp/interferometer_capture sim"
Write-Host "  ./rust/target/$RustTarget/release/interferometer_service config/default.toml sim"
