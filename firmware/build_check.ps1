param(
    [string]$SdkRoot = $env:COM_TI_MSPM0_SDK_INSTALL_DIR,
    [string]$CcsRoot = $env:CCS_ROOT
)

$ErrorActionPreference = "Stop"
$project = $PSScriptRoot

if ([string]::IsNullOrWhiteSpace($SdkRoot)) {
    throw "Pass -SdkRoot or set COM_TI_MSPM0_SDK_INSTALL_DIR to the MSPM0 SDK 2.11.00.07 directory."
}
if ([string]::IsNullOrWhiteSpace($CcsRoot)) {
    throw "Pass -CcsRoot or set CCS_ROOT to the CCS directory containing tools and utils."
}

$SdkRoot = (Resolve-Path -LiteralPath $SdkRoot).ProviderPath
$CcsRoot = (Resolve-Path -LiteralPath $CcsRoot).ProviderPath
$compilerRoot = "$CcsRoot\tools\compiler\ti-cgt-armllvm_5.1.1.LTS"
$compiler = "$compilerRoot\bin\tiarmclang.exe"
$sysconfig = "$CcsRoot\utils\sysconfig_1.28.0\sysconfig_cli.bat"
$product = "$SdkRoot\.metadata\product.json"
$startup = "$SdkRoot\source\ti\devices\msp\m0p\startup_system_files\ticlang\startup_mspm0g350x_ticlang.c"
foreach ($file in @($compiler, $sysconfig, $product, $startup)) {
    if (-not (Test-Path -LiteralPath $file -PathType Leaf)) {
        throw "Missing build dependency: $file"
    }
}
$generated = "$project\Debug\syscfg"
$objectsDir = "$project\Debug\StandaloneBuild"

New-Item -ItemType Directory -Force $generated | Out-Null
New-Item -ItemType Directory -Force $objectsDir | Out-Null

& $sysconfig --product $product --script "$project\config\framework.syscfg" --output $generated --compiler ticlang
if ($LASTEXITCODE -ne 0) { throw "SysConfig generation failed" }

$sourceDirs = @("app", "bsp", "control", "drivers", "middleware")
$sources = @(
    foreach ($directory in $sourceDirs) {
        Get-ChildItem -LiteralPath (Join-Path $project $directory) -Filter "*.c" -File
    }
) + @(Get-Item -LiteralPath "$generated\ti_msp_dl_config.c")

$includeDirs = @($project, $generated)
foreach ($directory in $sourceDirs) {
    $candidate = Join-Path $project $directory
    if (Test-Path -LiteralPath $candidate) { $includeDirs += $candidate }
}
$common = @(
    "@$generated\device.opt", "-mcpu=cortex-m0plus",
    "-march=thumbv6m", "-mfloat-abi=soft", "-mthumb", "-Wall", "-Wextra",
    "-Werror", "-std=c11", "-O2"
)
$common += $includeDirs | ForEach-Object { "-I$_" }
$common += "-I$SdkRoot\source", "-I$SdkRoot\source\third_party\CMSIS\Core\Include"

$objects = @()
foreach ($source in $sources) {
    $object = "$objectsDir\$($source.Directory.Name)_$($source.BaseName).obj"
    & $compiler @common -c $source.FullName -o $object
    if ($LASTEXITCODE -ne 0) { throw "Compilation failed: $($source.FullName)" }
    $objects += $object
}

$startupObject = "$objectsDir\startup.obj"
& $compiler @common -c $startup -o $startupObject
if ($LASTEXITCODE -ne 0) { throw "Startup compilation failed" }
$objects += $startupObject

& $compiler "-mcpu=cortex-m0plus" "-march=thumbv6m" "-mfloat-abi=soft" "-mthumb" `
    @objects "-L$SdkRoot\source" "-L$generated" "-ldevice.cmd.genlibs" `
    "$generated\device_linker.cmd" "-Wl,-m,$objectsDir\car26.map" `
    "-Wl,--rom_model" "-Wl,--warn_sections" "-L$compilerRoot\lib" "-llibc.a" `
    -o "$objectsDir\car26.out"
if ($LASTEXITCODE -ne 0) { throw "Link failed" }

Write-Host "PASS: SysConfig + $($sources.Count - 1) project C files + generated config + SDK startup + full link"
Write-Host "Output: $objectsDir\car26.out"
