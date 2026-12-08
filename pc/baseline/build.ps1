param([ValidateSet('Debug','Release')][string]$Configuration='Release')
$ErrorActionPreference='Stop'
$vswhere=Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
$msbuild=& $vswhere -latest -products * -requires Microsoft.Component.MSBuild -find 'MSBuild\**\Bin\MSBuild.exe' | Select-Object -First 1
if(!$msbuild){throw 'MSBuild not found. Install Visual Studio C++ desktop development.'}
& $msbuild (Join-Path $PSScriptRoot 'SmartCarImage.sln') /m /t:Build "/p:Configuration=$Configuration" /p:Platform=x64 /v:minimal /nologo
if($LASTEXITCODE -ne 0){throw "Build failed: $LASTEXITCODE"}
