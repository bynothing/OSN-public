# 不装 .NET SDK 也能编译 C# 客户端和示例：用 Visual Studio（或 Build Tools）自带的 Roslyn 编译器，目标 .NET Framework 4.8（Windows 自带）。
# 装了 .NET 8 SDK 的话更简单：dotnet run --project DepthHeading -- --port <端口> --depth-m 5
#   ./build.ps1 [-Output <目录>]      → <目录>/DepthHeading.exe
param([string]$Output = (Join-Path $PSScriptRoot 'build'))
$ErrorActionPreference = 'Stop'
$candidates = @()
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
if (Test-Path -LiteralPath $vswhere) {
    foreach ($path in & $vswhere -products * -property installationPath) { $candidates += Join-Path $path 'MSBuild\Current\Bin\Roslyn\csc.exe' }
}
$candidates += 'C:\Program Files (x86)\Microsoft Visual Studio\2019\BuildTools\MSBuild\Current\Bin\Roslyn\csc.exe'
$csc = $candidates | Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
if (-not $csc) { throw '找不到 Roslyn 编译器 csc.exe：请装 Visual Studio Build Tools（勾“.NET 桌面生成工具”），或装 .NET 8 SDK 后用 dotnet run。' }
$fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
New-Item -ItemType Directory -Force -Path $Output | Out-Null
$refs = 'mscorlib.dll', 'System.dll', 'System.Core.dll' | ForEach-Object { "/r:$(Join-Path $fx $_)" }
$sources = (Join-Path $PSScriptRoot 'LinkClient.cs'), (Join-Path $PSScriptRoot 'DepthHeading\Program.cs')
& $csc /nologo /noconfig /nostdlib /langversion:9 /platform:x64 /warnaserror /target:exe "/out:$(Join-Path $Output 'DepthHeading.exe')" @refs @sources
if ($LASTEXITCODE -ne 0) { throw 'C# 示例编译失败' }
Write-Output (Join-Path $Output 'DepthHeading.exe')
