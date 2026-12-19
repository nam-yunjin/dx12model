# Builds build\dx12model.lib and the tools build\dxmdump.exe and build\dxmview.exe.
param([switch]$Debug)

$root = $PSScriptRoot
$out = Join-Path $root 'build'
New-Item -ItemType Directory -Force $out | Out-Null

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'Visual Studio with C++ tools not found' }
$vcvars = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'

$opt = if ($Debug) { '/Od /Zi /RTC1 /MDd' } else { '/O2 /DNDEBUG /MD' }
$flags = "/nologo /std:c++17 /utf-8 /EHsc /W4 /permissive- /MP $opt /Iinclude /Fo`"$out\\`""
$sources = (Get-ChildItem (Join-Path $root 'src') -Filter *.cpp | ForEach-Object { "src\$($_.Name)" }) -join ' '
$objs = (Get-ChildItem (Join-Path $root 'src') -Filter *.cpp | ForEach-Object { "`"$out\$($_.BaseName).obj`"" }) -join ' '
$lib = "`"$out\dx12model.lib`""
$cmd = "`"$vcvars`" >nul 2>nul && cd /d `"$root`"" +
    " && cl $flags /c $sources" +
    " && lib /nologo /out:$lib $objs" +
    " && cl $flags tools\dxmdump.cpp /Fe`"$out\dxmdump.exe`" /link $lib ole32.lib windowscodecs.lib" +
    " && cl $flags tools\dxmview.cpp /Fe`"$out\dxmview.exe`" /link $lib d3d12.lib dxgi.lib d3dcompiler.lib user32.lib ole32.lib windowscodecs.lib"
cmd /c $cmd
exit $LASTEXITCODE
