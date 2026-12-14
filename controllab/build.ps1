# ControlLab（通道 PID 外部控制工具）从源码构建，只支持 Windows x64。
#   ./controllab/build.ps1 [-Output <目录>]          缺省输出 build/controllab/ControlLab（每次先清空）
# 需要：CMake 3.16+、Visual Studio 2019/2022 或 Build Tools（C++ 桌面开发 + .NET 桌面生成工具）、Python 3.9+。
# 运行时 ControlLab 用环境变量 OCEANSIM_PYTHON 指定的 python.exe 起接入进程（包里不带 Python）。
param([string]$Output, [string]$BuildDirectory)
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$root = Split-Path -Parent $here
if (-not $BuildDirectory) { $BuildDirectory = Join-Path $root 'build/controllab' }
if (-not $Output) { $Output = Join-Path $BuildDirectory 'ControlLab' }
$Output = [IO.Path]::GetFullPath($Output)

function Find-Tool([string]$name, [string[]]$relative) {
    $found = Get-Command $name -ErrorAction SilentlyContinue
    if ($found) { return $found.Source }
    $roots = @()
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (Test-Path -LiteralPath $vswhere) { $roots += & $vswhere -products * -property installationPath }
    foreach ($r in $roots) { foreach ($rel in $relative) { $p = Join-Path $r $rel; if (Test-Path -LiteralPath $p) { return $p } } }
    throw "找不到 $name：请装 Visual Studio 或 Build Tools（C++ 桌面开发、.NET 桌面生成工具）。"
}
$cmake = Find-Tool 'cmake' @('Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe')
$csc = Find-Tool 'csc' @('MSBuild\Current\Bin\Roslyn\csc.exe')
$python = if ($env:OCEANSIM_PYTHON) { $env:OCEANSIM_PYTHON } else { (Get-Command python -ErrorAction Stop).Source }

# 1. 原生部分：控制插件 + ControlRuntime
$native = Join-Path $BuildDirectory 'native'
& $cmake -S $here -B $native -A x64
if ($LASTEXITCODE -ne 0) { throw 'CMake 配置失败' }
& $cmake --build $native --config Release --parallel
if ($LASTEXITCODE -ne 0) { throw '原生部分编译失败' }

# 2. C#：Core 库、命令行、界面（.NET Framework 4.8，Windows 自带）
if (Test-Path -LiteralPath $Output) { Remove-Item -LiteralPath $Output -Recurse -Force }
New-Item -ItemType Directory -Force -Path $Output | Out-Null
$fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
$managed = Join-Path $here 'managed'
$core = Join-Path $Output 'OceanSim.ControlLab.Core.dll'
$refs = @('mscorlib.dll', 'System.dll', 'System.Core.dll', 'System.Web.Extensions.dll') | ForEach-Object { "/r:$(Join-Path $fx $_)" }
$sources = @(Get-ChildItem -LiteralPath (Join-Path $managed 'Core') -Filter '*.cs' | Select-Object -ExpandProperty FullName)
& $csc /nologo /noconfig /nostdlib /langversion:9 /platform:x64 /warnaserror /target:library "/out:$core" @refs @sources
if ($LASTEXITCODE -ne 0) { throw 'ControlLab.Core 编译失败' }
$sources = @(Get-ChildItem -LiteralPath (Join-Path $managed 'Cli') -Filter '*.cs' | Select-Object -ExpandProperty FullName)
& $csc /nologo /noconfig /nostdlib /langversion:9 /platform:x64 /warnaserror /target:exe /main:OceanSim.ControlLab.Cli.Program "/out:$(Join-Path $Output 'ControlLab.Cli.exe')" @refs "/r:$core" @sources
if ($LASTEXITCODE -ne 0) { throw 'ControlLab 命令行编译失败' }
$refs += @('System.Xml.dll', 'System.Xaml.dll', 'System.Security.dll', 'WPF\PresentationFramework.dll', 'WPF\PresentationCore.dll', 'WPF\WindowsBase.dll') | ForEach-Object { "/r:$(Join-Path $fx $_)" }
$sources = @(Get-ChildItem -LiteralPath (Join-Path $managed 'Ui') -Filter '*.cs' | Select-Object -ExpandProperty FullName)
$sources += @('WindowCaption.cs', 'ScreenPlacement.cs') | ForEach-Object { Join-Path $managed "Shell\$_" }
& $csc /nologo /noconfig /nostdlib /langversion:9 /platform:x64 /warnaserror /target:winexe /main:OceanSim.ControlLab.Ui.Program "/win32manifest:$(Join-Path $managed 'Shell\app.manifest')" "/out:$(Join-Path $Output 'ControlLab.exe')" @refs "/r:$core" @sources
if ($LASTEXITCODE -ne 0) { throw 'ControlLab 界面编译失败' }

# 3. 排出可运行的目录
$runtime = Join-Path $Output 'runtime'
foreach ($d in 'runtime', 'bridge', 'sdk', 'channels', 'templates') { New-Item -ItemType Directory -Force -Path (Join-Path $Output $d) | Out-Null }
Copy-Item -LiteralPath (Join-Path $native 'Release\ControlRuntime.exe') -Destination $runtime
$plugin = Join-Path $runtime 'oceansim_control.dll'
Copy-Item -LiteralPath (Join-Path $native 'Release\oceansim_control.dll') -Destination $plugin
Copy-Item -Path (Join-Path $here 'bridge\*.py') -Destination (Join-Path $Output 'bridge')
Copy-Item -Path (Join-Path $here 'channels\*.json') -Destination (Join-Path $Output 'channels')
Copy-Item -LiteralPath (Join-Path $root 'docs\协议\schemas\oceansim-control-quantities-v1.json') -Destination (Join-Path $Output 'channels')
Copy-Item -LiteralPath (Join-Path $root 'sdk\python\linkfw.py') -Destination (Join-Path $Output 'sdk')
Copy-Item -LiteralPath (Join-Path $here '使用说明.md') -Destination $Output
$env:OSN_CONTROL_PLUGIN = $plugin
& $python -B (Join-Path $here 'tools\make_templates.py') --output (Join-Path $Output 'templates')
if ($LASTEXITCODE -ne 0) { throw '算法模板生成失败' }
$source = ''
$sourceFile = Join-Path $root 'SOURCE.json'
if (Test-Path -LiteralPath $sourceFile) { $source = ((Get-Content -LiteralPath $sourceFile -Raw -Encoding UTF8 | ConvertFrom-Json).sources | Select-Object -First 1).commit }
$manifest = [ordered]@{ schemaVersion = 1; product = 'controllab'; version = 'osn-public'; build = "$source" }
[IO.File]::WriteAllText((Join-Path $Output 'controllab-release.json'), ($manifest | ConvertTo-Json), (New-Object Text.UTF8Encoding($false)))
Write-Output "ControlLab 已构建：$Output"
if (-not $env:OCEANSIM_PYTHON) { Write-Output '运行前设环境变量 OCEANSIM_PYTHON 为 python.exe 的完整路径（ControlLab 用它起接入进程）。' }
