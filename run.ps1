if (Test-Path "$PSScriptRoot\.local\cargo\bin\cargo.exe") {
    $env:CARGO_HOME="$PSScriptRoot\.local\cargo"
    $env:RUSTUP_HOME="$PSScriptRoot\.local\rustup"
    $env:Path="$env:CARGO_HOME\bin;$env:Path"
}
Push-Location $PSScriptRoot
try {
    cargo run --release -- @args
} finally {
    Pop-Location
}
