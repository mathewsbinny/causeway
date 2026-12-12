# causeway's checks (also run on GitHub by .github/workflows/ci.yml). Run from anywhere:
#   powershell -File scripts\ci.ps1
# Set CARGO_TARGET_DIR to your own build folder first if you share the machine with other builds.
# The toolchain is rust-toolchain.toml's; tests build with [profile.test] (opt-level 2, debug assertions on).
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root
if (-not $env:CARGO_INCREMENTAL) { $env:CARGO_INCREMENTAL = '0' }

# The committed Cargo.lock is used as is (--locked). A gitignored .cargo/config.toml with a local [patch] (README)
# rewrites the lock, so such a checkout runs without --locked; GitHub's run never has one (ci.yml checks).
$locked = @('--locked')
if ((Test-Path .cargo/config.toml) -or (Test-Path .cargo/config)) {
    Write-Host 'note: a local .cargo config is present, so the checks run without --locked'
    $locked = @()
}

function Invoke-Step([string]$name, [scriptblock]$cmd) {
    Write-Host "== $name"
    $sw = [Diagnostics.Stopwatch]::StartNew()
    & $cmd
    if ($LASTEXITCODE -ne 0) { throw "step failed: $name" }
    Write-Host "== ${name}: $([int]$sw.Elapsed.TotalSeconds) s"
}

Invoke-Step 'fmt' { cargo fmt --all -- --check }
Invoke-Step 'clippy x86_64' { cargo clippy @locked --workspace --all-targets --all-features -- -D warnings }
Invoke-Step 'test x86_64' { cargo test @locked --workspace }
# Only these three test targets bake with threads > 1 (BakeOptions::default() is single-threaded and par_map runs
# rayon only above one thread); every other test runs the same single-threaded path as the x86_64 step above.
Invoke-Step 'test parallel bake' {
    cargo test @locked -p causeway-build --features parallel --test corpus --test air --test tactical
}
# The run-time crates are linked into the 32-bit game host, and the bake goldens are recorded on x86_64 and checked
# on i686: build and test them for i686 too, in one cargo run.
Invoke-Step 'test i686 (run-time crates, bake goldens)' {
    cargo test @locked --target i686-pc-windows-msvc -p causeway-format -p causeway-runtime -p causeway-steer `
        -p causeway-nemesis -p causeway-build
}
# The documentation standard (CONTRIBUTING.md, "Documentation"): battlefield-opfor's docs-check, which CI installs
# at the pinned DOCS_CHECK_REV (.github/workflows/ci.yml). Locally it runs when docs-check is on PATH.
if (Get-Command docs-check -ErrorAction SilentlyContinue) {
    Invoke-Step 'docs-check' { docs-check --hygiene docs README.md CONTRIBUTING.md }
} else {
    Write-Host 'note: docs-check is not installed, so the docs step is skipped (CONTRIBUTING.md, "Documentation")'
}
Write-Host 'all checks passed'
