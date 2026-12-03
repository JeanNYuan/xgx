param([string]$OutputDirectory=(Join-Path ([IO.Path]::GetTempPath()) ('xgx-newgroups-'+[guid]::NewGuid().ToString('N'))))
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& node (Join-Path $project 'Tests/AutoEnable/host-test.cjs')
if($LASTEXITCODE -ne 0){throw 'AutoEnable regression failed'}
& (Join-Path $project 'Tests/Mission/运行验证.ps1')
if($LASTEXITCODE -ne 0){throw 'Mission regression failed'}
& (Join-Path $project 'Tests/UnifiedHost/运行浏览器验证.ps1') -Project $project -OutputDirectory $OutputDirectory
