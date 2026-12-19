param([switch]$Debug)

$root = $PSScriptRoot
$out = Join-Path $root 'build'
New-Item -ItemType Directory -Force $out | Out-Null

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vs = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vs) { throw 'Visual Studio with C++ tools not found' }
$vcvars = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'

$opt = if ($Debug) { '/Od /Zi /RTC1 /MDd' } else { '/O2 /DNDEBUG /MD' }
$flags = "/nologo /std:c++17 /utf-8 /EHsc /W4 /permissive- /MP $opt /Iinclude"
$core = 'src\inflate.cpp src\fbx_reader.cpp src\model.cpp src\mesh_builder.cpp src\json.cpp src\glb.cpp src\image.cpp src\texture.cpp'
$objs = "`"$out\inflate.obj`" `"$out\fbx_reader.obj`" `"$out\model.obj`" `"$out\mesh_builder.obj`" `"$out\json.obj`" `"$out\glb.obj`" `"$out\image.obj`" `"$out\texture.obj`""
$cmd = "`"$vcvars`" >nul 2>nul && cd /d `"$root`"" +
    " && cl $flags $core tools\dxmdump.cpp /Fo`"$out\\`" /Fe`"$out\dxmdump.exe`" /link ole32.lib windowscodecs.lib" +
    " && cl $flags src\dx12_upload.cpp tools\dxmview.cpp $objs /Fo`"$out\\`" /Fe`"$out\dxmview.exe`" /link d3d12.lib dxgi.lib d3dcompiler.lib user32.lib ole32.lib windowscodecs.lib"
cmd /c $cmd
exit $LASTEXITCODE
