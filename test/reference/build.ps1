# Builds harness.c against a Chipmunk2D checkout with MSVC and regenerates expected.txt, plus
# math.log, the record of every transcendental math call the C library made (not committed).
# expected.txt was generated from slembcke/Chipmunk2D commit f2f3d66220b8bb1568b8402c6d194d73d4e477d1.
param(
	[Parameter(Mandatory = $true)][string]$ChipmunkDir
)

$ErrorActionPreference = 'Stop'

$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$vcvars = & $vswhere -latest -products * -find 'VC\Auxiliary\Build\vcvars64.bat' | Select-Object -First 1
if (-not $vcvars) { throw 'MSVC (vcvars64.bat) not found.' }

$outDir = Join-Path ([System.IO.Path]::GetTempPath()) 'chipmunk2d-ts-reference'
New-Item -ItemType Directory -Force $outDir | Out-Null

# cpHastySpace.c needs pthreads and isn't part of the port.
$sources = Get-ChildItem (Join-Path $ChipmunkDir 'src\*.c') | Where-Object Name -ne 'cpHastySpace.c' | ForEach-Object { "`"$($_.FullName)`"" }
$harness = Join-Path $PSScriptRoot 'harness.c'
$mathlog = Join-Path $PSScriptRoot 'mathlog.c'
$include = Join-Path $ChipmunkDir 'include'
$exe = Join-Path $outDir 'harness.exe'

# /fp:precise without /arch keeps SSE2 doubles with no FMA contraction, the same IEEE operations
# JavaScript performs. mathlog.c is compiled without the renames so it calls the real functions.
$renames = '/Dcos=logcos /Dsin=logsin /Dpow=logpow /Dexp=logexp /Dacos=logacos /Datan2=logatan2'
$flags = '/nologo /O2 /fp:precise'
$compileLog = "cl $flags /c `"$mathlog`" /Fo`"$outDir\mathlog.obj`""
$compileHarness = "cl $flags /DNDEBUG $renames /I`"$include`" `"$harness`" $($sources -join ' ') `"$outDir\mathlog.obj`" /Fo`"$outDir\\`" /Fe`"$exe`""

# vcvars looks vswhere up on PATH, and Windows PowerShell turns any stderr line into an error.
$env:PATH = "$(Split-Path $vswhere);$env:PATH"
$ErrorActionPreference = 'Continue'
cmd /c "`"$vcvars`" >nul 2>&1 && $compileLog 2>&1 && $compileHarness 2>&1"
if ($LASTEXITCODE -ne 0) { throw "cl failed with exit code $LASTEXITCODE" }
$ErrorActionPreference = 'Stop'

$env:CP_MATHLOG = Join-Path $PSScriptRoot 'math.log'
& $exe | Set-Content -Encoding ascii (Join-Path $PSScriptRoot 'expected.txt')
if ($LASTEXITCODE -ne 0) { throw "harness failed with exit code $LASTEXITCODE" }
