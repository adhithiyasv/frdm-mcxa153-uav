param(
    [ValidateSet("HIL")]
    [string]$Mode = "HIL",
    [switch]$Clean
)

$ErrorActionPreference = "Stop"
$Bringup = Join-Path $PSScriptRoot "..\firmware\flight_controller\bringup"

function Require-Environment {
    param([string]$Name)
    $value = [Environment]::GetEnvironmentVariable($Name, "Process")
    if ([string]::IsNullOrWhiteSpace($value)) {
        throw "Missing required environment variable $Name."
    }
    if (-not (Test-Path -LiteralPath $value)) {
        throw "$Name points to a missing path: $value"
    }
}

Require-Environment "MCUX_SDK_ROOT"
Require-Environment "ARMGCC_DIR"

$python = if ($env:PYTHON_EXE) { $env:PYTHON_EXE } else { "python" }
& $python -c "import yaml" 2>$null
if ($LASTEXITCODE -ne 0) {
    throw "PyYAML is missing from $python. Install it with: & $python -m pip install PyYAML"
}

Push-Location $Bringup
try {
    if ($Clean) {
        cmake --fresh --preset debug "-DFC_MODE=$Mode"
    } else {
        cmake --preset debug "-DFC_MODE=$Mode"
    }
    if ($LASTEXITCODE -ne 0) { throw "CMake configure failed." }

    cmake --build debug --target frdm_mcxa153_uav
    if ($LASTEXITCODE -ne 0) { throw "Firmware build failed." }

    $elf = Join-Path $Bringup "debug\frdm_mcxa153_uav.elf"
    if (-not (Test-Path -LiteralPath $elf)) {
        throw "Build completed but ELF was not found: $elf"
    }

    $hash = (Get-FileHash -LiteralPath $elf -Algorithm SHA256).Hash
    Write-Host "ELF: $elf"
    Write-Host "SHA-256: $hash"
} finally {
    Pop-Location
}
