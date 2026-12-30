param(
    [switch]$SkipInstaller,
    [switch]$TwinPortable
)

$ErrorActionPreference = 'Stop'
$desktopDir = $PSScriptRoot
$linkhubDir = Join-Path $desktopDir '..'
$gcsDir = Join-Path $linkhubDir '..'
$tauriDir = Join-Path $desktopDir 'src-tauri'
$serviceDir = Join-Path $tauriDir 'resources/linkhub-service'
$distDir = Join-Path $desktopDir 'release'
$workDir = Join-Path $desktopDir 'build/service'

$desktopDir = [System.IO.Path]::GetFullPath($desktopDir)
$linkhubDir = [System.IO.Path]::GetFullPath($linkhubDir)
$gcsDir = [System.IO.Path]::GetFullPath($gcsDir)
$repoDir = [System.IO.Path]::GetFullPath((Join-Path $gcsDir '../..'))
$tauriDir = [System.IO.Path]::GetFullPath($tauriDir)
$serviceDir = [System.IO.Path]::GetFullPath($serviceDir)
$distDir = [System.IO.Path]::GetFullPath($distDir)
$workDir = [System.IO.Path]::GetFullPath($workDir)
$tauriConfig = Get-Content -LiteralPath (Join-Path $tauriDir 'tauri.conf.json') -Raw | ConvertFrom-Json
$portableDir = Join-Path $distDir "UniGNC-LinkHub-Portable-$($tauriConfig.version)"
$appExe = Join-Path $tauriDir 'target/release/linkhub-desktop.exe'

# 独立便携测试包复用已构建的 Tauri 壳，所有输出均使用新目录，保持已有发行版可运行。
if ($TwinPortable) {
    $suffix = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
    $portableDir = Join-Path $distDir "LinkHub-Twin-$suffix"
    $workDir = Join-Path $repoDir "tmp/linkhub-twin-package-$suffix"
    $serviceDir = Join-Path $portableDir 'resources/linkhub-service'
    if ((Test-Path -LiteralPath $portableDir) -or !(Test-Path -LiteralPath $appExe)) {
        throw 'A new output directory and an existing Tauri shell are required.'
    }
    Push-Location $gcsDir
    try {
        & py -3.12 -B -c "from linkhub.twin_sil import sil_status; from linkhub.twin_planner import plan_status; import sys; sys.exit(0 if len(sil_status()['vehicles']) == 3 and 'convex' in plan_status()['planners'] and 'mpc' in plan_status()['trackers'] else 1)"
        if ($LASTEXITCODE -ne 0) { throw 'Build all three SIL programs and install planner dependencies first.' }
    } finally {
        Pop-Location
    }
}

# Keep the previous release available while its desktop and service are running.
$portableExe = Join-Path $portableDir 'linkhub-desktop.exe'
if (!$TwinPortable -and (Get-Process -Name linkhub-desktop -ErrorAction SilentlyContinue |
        Where-Object { $_.Path -eq $portableExe -or $_.Path -eq $appExe })) {
    throw "Close the running copy of this build before replacing it: $portableExe"
}

if (-not (Test-Path -LiteralPath (Join-Path $gcsDir 'server/anocom.py'))) {
    throw "GCS source directory is incomplete: $gcsDir"
}
if (-not (Test-Path -LiteralPath (Join-Path $desktopDir 'service_entry.py'))) {
    throw 'The LinkHub PyInstaller entry point is missing.'
}

$serverModules = @(
    'anocom', 'params', 'alarms', 'datalog', 'calibration', 'blackbox',
    'spectrum', 'stats', 'stepresponse', 'nand_log', 'flight_ulog', 'pyulog', 'mavlink_service'
) | ForEach-Object { "--hidden-import"; $_ }

Write-Host 'Building the bundled LinkHub service with Python 3.12...'
& py -3.12 -m PyInstaller --version | Out-Host
if ($LASTEXITCODE -ne 0) {
    throw 'PyInstaller is missing. Install it with py -3.12 -m pip install pyinstaller.'
}

if (!$TwinPortable -and (Test-Path -LiteralPath $serviceDir)) {
    $resolvedServiceDir = (Resolve-Path -LiteralPath $serviceDir).Path
    if (-not $resolvedServiceDir.StartsWith($tauriDir, [StringComparison]::OrdinalIgnoreCase)) {
        throw "Refusing to replace a path outside the Tauri project: $resolvedServiceDir"
    }
    Remove-Item -LiteralPath $resolvedServiceDir -Recurse -Force
}
New-Item -ItemType Directory -Path (Split-Path -Parent $serviceDir) -Force | Out-Null
New-Item -ItemType Directory -Path $workDir -Force | Out-Null

# 打包天枢智能助手引擎（官方 SDK 单文件 bundle + 本机 Node 运行时），桌面端无需预装 Node/npm。
# 在独立打包目录安装锁定版本，避免 npm ci 移除开发环境和并行回归使用的依赖。
$piDir = Join-Path $workDir 'tianshu-build'
New-Item -ItemType Directory -Path $piDir -Force | Out-Null
foreach ($inputName in 'package.json','package-lock.json','worker.mjs','bundle.mjs') {
    Copy-Item -LiteralPath (Join-Path $linkhubDir "pi/$inputName") -Destination $piDir -Force
}
$piBundleDir = Join-Path $workDir 'tianshu-engine'
Push-Location $piDir
try {
    & npm.cmd ci --ignore-scripts --no-audit --no-fund
    if ($LASTEXITCODE -ne 0) {
        throw "npm ci for Tianshu engine failed with exit code $LASTEXITCODE."
    }
    & node (Join-Path $piDir 'bundle.mjs') $piBundleDir
    if ($LASTEXITCODE -ne 0) {
        throw "Tianshu engine bundle failed with exit code $LASTEXITCODE."
    }
} finally {
    Pop-Location
}
$nodeExe = (Get-Command node.exe -ErrorAction Stop).Source

# 和宿主回归复用同一共轴 6DOF，打包时构建，用户侧不需要 C++ 环境。
& py -3.12 (Join-Path $linkhubDir 'build_pilot_plant.py')
if ($LASTEXITCODE -ne 0) { throw 'Pilot HIL model build failed.' }
$pilotModel = Join-Path $repoDir 'tmp/linkhub-sil/coaxial_plant.dll'

$arguments = @(
    '--noconfirm', '--onedir', '--console',
    '--name', 'linkhub-service',
    '--distpath', (Split-Path -Parent $serviceDir),
    '--workpath', $workDir,
    '--specpath', $workDir,
    '--paths', $gcsDir,
    '--paths', $repoDir,
    '--hidden-import', 'tools.hil.pilot_bench',
    '--hidden-import', 'tools.hil.mission_bench',
    '--add-binary', "$pilotModel;linkhub/hil",
    '--paths', (Join-Path $gcsDir 'server'),
    '--add-data', "$(Join-Path $linkhubDir 'web');linkhub/web",
    '--add-data', "$(Join-Path $linkhubDir 'plugins');linkhub/plugins",
    '--add-data', "$(Join-Path $gcsDir 'web/vendor/three-r170');linkhub/twin-assets/three",
    '--add-data', "$(Join-Path $repoDir 'simulations/vector-thrust-lab/src/core');linkhub/twin-assets/physics",
    '--add-data', "$(Join-Path $repoDir 'TandemVec_FCS/test_host/fw_sil/minsnap_planner.py');linkhub/planner_assets",
    '--add-data', "$(Join-Path $repoDir 'TandemVec_FCS/test_host/fw_sil/mpc_tracker.py');linkhub/planner_assets",
    '--hidden-import', 'scipy.optimize',
    '--hidden-import', 'scipy.sparse',
    '--hidden-import', 'clarabel',
    '--exclude-module', 'jax',
    '--exclude-module', 'jaxlib',
    '--exclude-module', 'sklearn',
    '--exclude-module', 'pytest',
    '--exclude-module', 'numba',
    '--exclude-module', 'sympy',
    '--add-data', "$piBundleDir;linkhub/pi",
    '--add-binary', "$nodeExe;linkhub/pi",
    '--collect-submodules', 'linkhub.assistant',
    '--collect-submodules', 'pyulog',
    '--hidden-import', 'scipy.signal',
    '--hidden-import', 'numpy',
    '--hidden-import', 'uvicorn.logging',
    '--hidden-import', 'uvicorn.loops.auto',
    '--hidden-import', 'uvicorn.protocols.http.auto',
    '--hidden-import', 'uvicorn.protocols.http.h11_impl',
    '--hidden-import', 'uvicorn.protocols.websockets.auto',
    '--hidden-import', 'uvicorn.protocols.websockets.websockets_impl',
    '--hidden-import', 'uvicorn.lifespan.on',
    '--hidden-import', 'serial.tools.list_ports_windows',
    '--hidden-import', 'pymavlink.dialects.v20.common',
    '--exclude-module', 'IPython',
    '--exclude-module', 'torch',
    '--exclude-module', 'tensorflow',
    '--exclude-module', 'torchvision',
    '--exclude-module', 'cv2',
    '--exclude-module', 'matplotlib',
    '--exclude-module', 'pandas',
    '--exclude-module', 'sklearn',
    '--exclude-module', 'pygame',
    '--exclude-module', 'tkinter',
    '--exclude-module', 'PyQt5',
    '--exclude-module', 'rich',
    (Join-Path $desktopDir 'service_entry.py')
)
$arguments = @($arguments[0..($arguments.Length - 2)] + $serverModules + $arguments[-1])

# 只收录指定机型的宿主程序。未构建的机型在孪生页显示为不可用。
foreach ($relative in 'tandem/fw_real.exe', 'coaxial/fw_coax.exe', 'edf/fw_sedf.exe') {
    if (Test-Path -LiteralPath (Join-Path $repoDir 'tmp/linkhub-sil/FAILED_OR_BUILDING')) {
        throw 'SIL build is incomplete. Finish build_twin_sil.sh before packaging.'
    }
    $binary = Join-Path $repoDir "tmp/linkhub-sil/$relative"
    if (Test-Path -LiteralPath $binary -PathType Leaf) {
        $arguments = @('--add-binary', "$binary;linkhub/sil_bin") + $arguments
    }
}

Push-Location $gcsDir
try {
    & py -3.12 -m PyInstaller @arguments
    if ($LASTEXITCODE -ne 0) {
        throw "PyInstaller failed with exit code $LASTEXITCODE."
    }
} finally {
    Pop-Location
}

if (-not (Test-Path -LiteralPath (Join-Path $serviceDir 'linkhub-service.exe'))) {
    throw 'The bundled LinkHub service executable was not produced.'
}

if ($TwinPortable) {
    Copy-Item -LiteralPath $appExe -Destination $portableDir
    Copy-Item -LiteralPath (Join-Path $linkhubDir '启动飞行数字孪生.bat') -Destination $portableDir
    Copy-Item -LiteralPath (Join-Path $linkhubDir '启动真遥控训练.bat') -Destination $portableDir
    Write-Host "Flight Twin portable app: $portableDir"
    return
}

Push-Location $desktopDir
try {
    if ($SkipInstaller) {
        & pnpm exec tauri build --no-bundle
    } else {
        & pnpm exec tauri build
    }
    if ($LASTEXITCODE -ne 0) {
        throw "Tauri build failed with exit code $LASTEXITCODE."
    }
} finally {
    Pop-Location
}

New-Item -ItemType Directory -Path $distDir -Force | Out-Null
if (-not (Test-Path -LiteralPath $appExe)) {
    throw "Tauri executable was not produced: $appExe"
}
if (Test-Path -LiteralPath $portableDir) {
    $resolvedPortableDir = (Resolve-Path -LiteralPath $portableDir).Path
    if (-not $resolvedPortableDir.StartsWith($distDir, [StringComparison]::OrdinalIgnoreCase)) {
        throw "Refusing to replace a path outside the release directory: $resolvedPortableDir"
    }
    Remove-Item -LiteralPath $resolvedPortableDir -Recurse -Force
}
New-Item -ItemType Directory -Path $portableDir -Force | Out-Null
Copy-Item -LiteralPath $appExe -Destination $portableDir
$portableResources = Join-Path $portableDir 'resources'
New-Item -ItemType Directory -Path $portableResources | Out-Null
Copy-Item -LiteralPath $serviceDir -Destination $portableResources -Recurse

$installer = $null
if (-not $SkipInstaller) {
    $installer = Get-ChildItem -LiteralPath (Join-Path $tauriDir 'target/release/bundle/nsis') `
        -Filter '*.exe' -File | Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $installer) { throw 'Tauri completed without producing the NSIS installer.' }
    Copy-Item -LiteralPath $installer.FullName -Destination $distDir -Force
}

Write-Host ''
Write-Host "Portable app: $(Join-Path $portableDir 'linkhub-desktop.exe')"
if ($installer) { Write-Host "Installer:    $(Join-Path $distDir $installer.Name)" }
Write-Host 'The LinkHub service uses the existing per-user AppData configuration.'
