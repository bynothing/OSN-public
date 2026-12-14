# ControlLab 自测（Windows）：先 build.ps1，再跑这里。
#   ./controllab/test.ps1 [-Package <ControlLab 目录>]
# 1. 通道导引的规则检查（ControlLabGuidanceTests，纯 C#，不连平台）
# 2. 命令行对着迷你平台闭环跑一次（tests/test_cli_mini_platform.py，要水动力插件）
param([string]$Package)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (-not $Package) { $Package = Join-Path $root 'build/controllab/ControlLab' }
$Package = [IO.Path]::GetFullPath($Package)
$csc = (Get-Command csc -ErrorAction SilentlyContinue).Source
if (-not $csc) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    $csc = & $vswhere -products * -property installationPath | ForEach-Object { Join-Path $_ 'MSBuild\Current\Bin\Roslyn\csc.exe' } |
        Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
}
if (-not $csc) { throw '找不到 Roslyn 编译器 csc.exe' }
$fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
$refs = @('mscorlib.dll', 'System.dll', 'System.Core.dll', 'System.Web.Extensions.dll') | ForEach-Object { "/r:$(Join-Path $fx $_)" }
$work = Join-Path ([IO.Path]::GetTempPath()) ("controllab-test-" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $work | Out-Null
try {
    Copy-Item -LiteralPath (Join-Path $Package 'OceanSim.ControlLab.Core.dll') -Destination $work
    $exe = Join-Path $work 'ControlLabGuidanceTests.exe'
    & $csc /nologo /noconfig /nostdlib /langversion:9 /platform:x64 /warnaserror /target:exe "/out:$exe" @refs "/r:$(Join-Path $work 'OceanSim.ControlLab.Core.dll')" (Join-Path $PSScriptRoot 'tests\ControlLabGuidanceTests.cs')
    if ($LASTEXITCODE -ne 0) { throw '导引检查编译失败' }
    & $exe $Package
    if ($LASTEXITCODE -ne 0) { throw '导引检查没通过' }
} finally {
    Remove-Item -LiteralPath $work -Recurse -Force -ErrorAction SilentlyContinue
}
$env:OSN_CONTROLLAB = $Package
$python = if ($env:OCEANSIM_PYTHON) { $env:OCEANSIM_PYTHON } else { 'python' }
& $python -m pytest -q (Join-Path $PSScriptRoot 'tests')
if ($LASTEXITCODE -ne 0) { throw 'ControlLab 闭环测试没通过' }
