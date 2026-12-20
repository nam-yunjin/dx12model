# Runs every test. Build first with build.ps1.
#   test.ps1                       synthetic cases only
#   test.ps1 a.fbx b.glb ...       also checks these models triangle by triangle
#   test.ps1 tests\data\windmill.json  also checks an animated scene against Blender, see tests\blender_reference.py
param([Parameter(ValueFromRemainingArguments)][string[]]$Models)

$root = $PSScriptRoot
$dump = Join-Path $root 'build\dxmdump.exe'
$view = Join-Path $root 'build\dxmview.exe'
if (-not (Test-Path $dump) -or -not (Test-Path $view)) { throw 'run build.ps1 first' }

$fbx = @($Models | Where-Object { $_ -like '*.fbx' })
$glb = @($Models | Where-Object { $_ -like '*.glb' })
$failed = @()

function Run($name, $script, $exe, $more) {
    Write-Host "== $name"
    & python -I (Join-Path $root "tests\$script") $exe @more
    if ($LASTEXITCODE -ne 0) { $script:failed += $name }
}

Run 'mesh' 'mesh_test.py' $dump $fbx
Run 'glb' 'glb_test.py' $dump $glb
Run 'texture' 'texture_test.py' $view @()
# movable parts and animation; a .json next to an FBX is what Blender says about that file
Run 'animation' 'animation_test.py' $dump @($Models | Where-Object { $_ -like '*.json' })

# the public API from a C++14 program linked against the single-file build; needs a model to load
$api = Join-Path $root 'build\cpp14_test.exe'
foreach ($m in @($fbx) + @($glb)) {
    Write-Host "== C++14 API: $m"
    & $api $m
    if ($LASTEXITCODE -ne 0) { $failed += "C++14 API: $m" }
}

# collision: cases worked out by hand, then each model against a search through every triangle
Write-Host '== collision'
& (Join-Path $root 'build\collide_test.exe') @($fbx + $glb)
if ($LASTEXITCODE -ne 0) { $failed += 'collision' }

# once more through dxm::LoadMemory
$env:DXM_LOAD_MEMORY = '1'
try {
    Run 'mesh, from memory' 'mesh_test.py' $dump $fbx
    Run 'glb, from memory' 'glb_test.py' $dump $glb
} finally {
    Remove-Item Env:DXM_LOAD_MEMORY
}

# the reader against Python's zlib
foreach ($m in $fbx) {
    Write-Host "== reader: $m"
    $ours = & $dump $m --canon
    $ref = & python -I (Join-Path $root 'tests\fbx_ref_dump.py') $m
    if ($LASTEXITCODE -ne 0 -or (Compare-Object $ours $ref)) { $failed += "reader: $m" } else { Write-Host 'ok' }
}

if ($failed) {
    Write-Host "FAILED: $($failed -join '; ')" -ForegroundColor Red
    exit 1
}
Write-Host 'all tests passed' -ForegroundColor Green
