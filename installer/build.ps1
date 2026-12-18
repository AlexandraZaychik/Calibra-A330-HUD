$ErrorActionPreference = 'Stop'
if ($env:VSCMD_ARG_TGT_ARCH -ne 'x64' -or !(Get-Command rc.exe -ErrorAction SilentlyContinue)) {
    $vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
    $vs = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    if (!$vs) { throw 'Visual Studio C++ x64 build tools are required' }
    Import-Module (Join-Path $vs 'Common7/Tools/Microsoft.VisualStudio.DevShell.dll')
    Enter-VsDevShell -VsInstallPath $vs -SkipAutomaticLocation -DevCmdArguments '-arch=x64 -host_arch=x64'
}

$output = Join-Path $PSScriptRoot '../../hudInstaller'
$build = Join-Path ([IO.Path]::GetTempPath()) ('hud-native-' + [guid]::NewGuid())
New-Item -ItemType Directory -Path $build | Out-Null
Push-Location -LiteralPath $build
try {
    rc.exe /nologo "/I$PSScriptRoot" /fo hud.res "$PSScriptRoot/hud.rc"
    if ($LASTEXITCODE) { throw 'HUD resource compilation failed' }
    cl.exe /nologo /std:c++20 /EHsc /utf-8 /O2 /MT /DUNICODE /D_UNICODE /DWIN32_LEAN_AND_MEAN /DNOMINMAX /D_WIN32_WINNT=0x0A00 "$PSScriptRoot/native.cpp" "$PSScriptRoot/model.cpp" hud.res /Fe:HUDInstaller.exe /link /SUBSYSTEM:WINDOWS /MANIFEST:EMBED user32.lib gdi32.lib ole32.lib shell32.lib uuid.lib
    if ($LASTEXITCODE) { throw 'HUD installer compilation failed' }
    New-Item -ItemType Directory -Force -Path $output | Out-Null
    Copy-Item -LiteralPath HUDInstaller.exe -Destination $output -Force
} finally {
    Pop-Location
    Get-ChildItem -LiteralPath $build -File | Remove-Item -ErrorAction SilentlyContinue
    [IO.Directory]::Delete($build)
}
