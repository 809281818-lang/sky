param(
    [string]$Target = "STM32F407 Flash"
)

$ErrorActionPreference = "Stop"
$project = Join-Path $PSScriptRoot "Project\MDK-ARM\Color_Filter_Turntable.uvprojx"

function Find-Uv4Path {
    $candidates = @()

    if ($env:KEIL_UV4 -and $env:KEIL_UV4.Trim().Length -gt 0) {
        $candidates += $env:KEIL_UV4
    }
    if ($env:KEIL_ROOT -and $env:KEIL_ROOT.Trim().Length -gt 0) {
        $candidates += (Join-Path $env:KEIL_ROOT "UV4\UV4.exe")
    }

    $candidates += @(
        "C:\Keil_v5\UV4\UV4.exe",
        "C:\Keil\UV4\UV4.exe"
    )

    $regKeys = @(
        "HKLM:\SOFTWARE\WOW6432Node\Keil\Products\UV4",
        "HKLM:\SOFTWARE\Keil\Products\UV4"
    )
    foreach ($key in $regKeys) {
        try {
            $p = (Get-ItemProperty -Path $key -ErrorAction Stop).Path
            if ($p) {
                $candidates += (Join-Path $p "UV4.exe")
            }
        } catch {
        }
    }

    foreach ($path in $candidates) {
        if ($path -and (Test-Path $path)) {
            return $path
        }
    }
    return $null
}

$uv4 = Find-Uv4Path
if (-not $uv4) {
    throw "Keil UV4 not found. Set env KEIL_UV4 to full path of UV4.exe or install MDK. Example: `$env:KEIL_UV4 = 'C:\Keil_v5\UV4\UV4.exe'"
}

if (-not (Test-Path $project)) {
    throw "Project file not found: $project"
}

& $uv4 -j0 -b $project -t $Target
exit $LASTEXITCODE
