param(
    [ValidateSet('baseline', 'optimized')]
    [string[]]$Variant = @('baseline', 'optimized')
)

$ErrorActionPreference = 'Stop'
$clang = (Get-Command clang -CommandType Application).Source
$tests = @('test_image', 'test_curve', 'test_junction', 'test_exit', 'test_events')

foreach ($version in $Variant) {
    $project = Join-Path $PSScriptRoot $version
    $output = Join-Path $project 'bin/tests'
    New-Item -ItemType Directory -Force -Path $output | Out-Null

    foreach ($test in $tests) {
        $source = Join-Path $project "validation/$test.c"
        $executable = Join-Path $output "$test.exe"
        Write-Host "$version/$test"
        & $clang -fuse-ld=lld -std=c11 -O2 -I $project (Join-Path $project 'image.c') $source -o $executable
        if ($LASTEXITCODE) { throw "Compilation failed for $version/$test" }
        & $executable
        if ($LASTEXITCODE) { throw "Test failed for $version/$test" }
    }
}
