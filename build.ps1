[CmdletBinding()]
param(
    [ValidateSet('Debug', 'Release', '--clean')]
    [string] $Configuration = 'Release',

    [switch] $Clean,

    [string] $GccBin = $env:ARM_GCC_BIN,

    [Parameter(ValueFromRemainingArguments = $true)]
    [ValidateSet('--clean')]
    [string[]] $AdditionalArguments
)

$ErrorActionPreference = 'Stop'

# PowerShell passes GNU-style --clean as a positional argument.
$Clean = $Clean -or ($Configuration -eq '--clean') -or ($AdditionalArguments -contains '--clean')
if ($Configuration -eq '--clean') {
    $Configuration = 'Release'
}

if (-not $GccBin -and -not (Get-Command arm-none-eabi-gcc.exe -CommandType Application -ErrorAction SilentlyContinue)) {
    $GccBin = Join-Path $env:LOCALAPPDATA 'ArmGNU/bin'
}
if ($GccBin) {
    foreach ($tool in 'gcc', 'objcopy') {
        if (-not (Test-Path -LiteralPath (Join-Path $GccBin "arm-none-eabi-${tool}.exe") -PathType Leaf)) {
            throw "Set ARM_GCC_BIN or -GccBin to the Arm GNU Toolchain bin directory. Missing arm-none-eabi-${tool}.exe."
        }
    }
    $GccBin = (Resolve-Path -LiteralPath $GccBin).Path
}

$cmake = Get-Command cmake.exe -ErrorAction SilentlyContinue
if (-not $cmake) {
    $cmake = Get-Command 'D:/workforce/matlab/bin/win64/cmake/bin/cmake.exe' -ErrorAction SilentlyContinue
}
if (-not $cmake) { throw 'CMake 3.22 or newer is required on PATH.' }

$ninjaBin = $null
if (-not (Get-Command ninja.exe -CommandType Application -ErrorAction SilentlyContinue)) {
    $ninjaBin = 'D:/workforce/matlab/toolbox/shared/coder/ninja/win64'
    if (-not (Test-Path (Join-Path $ninjaBin 'ninja.exe') -PathType Leaf)) {
        throw 'Ninja is required on PATH.'
    }
}

$originalPath = $env:Path
Push-Location -LiteralPath $PSScriptRoot
try {
    $env:Path = (@($GccBin, $ninjaBin, $originalPath) | Where-Object { $_ }) -join [IO.Path]::PathSeparator
    & $cmake.Source --preset $Configuration
    if ($LASTEXITCODE) { throw "CMake configuration failed ($LASTEXITCODE)." }

    $buildArguments = @('--build', '--preset', $Configuration)
    if ($Clean) {
        $buildArguments += '--clean-first'
    }
    & $cmake.Source @buildArguments
    if ($LASTEXITCODE) { throw "Firmware build failed ($LASTEXITCODE)." }
} finally {
    $env:Path = $originalPath
    Pop-Location
}

$buildDir = Join-Path $PSScriptRoot "build/$Configuration"
$artifacts = foreach ($extension in 'elf', 'hex', 'bin') {
    Get-Item -LiteralPath (Join-Path $buildDir "RM_007.$extension")
}

Write-Host "Build succeeded ($Configuration). Firmware files are ready:"
foreach ($artifact in $artifacts) {
    Write-Host ("  {0} ({1} bytes)" -f $artifact.FullName, $artifact.Length)
}
