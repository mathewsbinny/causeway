# causeway's checks (also run on GitHub by .github/workflows/ci.yml). Run from anywhere:
#   powershell -File scripts\ci.ps1
# Set CARGO_TARGET_DIR to your own build folder first if you share the machine with other builds.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
if (-not $env:CARGO_INCREMENTAL) { $env:CARGO_INCREMENTAL = '0' }

function Invoke-Step([string]$name, [scriptblock]$cmd) {
    Write-Host "== $name"
    & $cmd
    if ($LASTEXITCODE -ne 0) { throw "step failed: $name" }
}

Invoke-Step 'fmt' { cargo fmt --all -- --check }
Invoke-Step 'clippy x86_64' { cargo clippy --workspace --all-targets --all-features -- -D warnings }
Invoke-Step 'test x86_64' { cargo test --workspace }
Invoke-Step 'test parallel bake' { cargo test -p causeway-build --features parallel }
# The run-time crates are linked into the 32-bit game host: build and test them for i686 too.
Invoke-Step 'test i686 (run-time crates)' {
    cargo test --target i686-pc-windows-msvc -p causeway-format -p causeway-runtime -p causeway-steer -p causeway-nemesis
}
Invoke-Step 'test i686 (bake goldens)' { cargo test --target i686-pc-windows-msvc -p causeway-build }
Write-Host 'all checks passed'
