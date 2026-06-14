$ErrorActionPreference = "Stop"

$paths = @(
    (Join-Path $PSScriptRoot "project\\mdk-arm\\.eide")
    (Join-Path $PSScriptRoot "project\\mdk-arm\\build")
    (Join-Path $PSScriptRoot "Project\\MDK-ARM\\build")
    (Join-Path $PSScriptRoot "Project\\MDK-ARM\\.eide")
)

foreach ($p in $paths) {
    if (Test-Path $p) {
        Write-Host ("Removing: {0}" -f $p)
        Remove-Item -Path $p -Recurse -Force -ErrorAction Stop
    }
}

Write-Host "Done."
