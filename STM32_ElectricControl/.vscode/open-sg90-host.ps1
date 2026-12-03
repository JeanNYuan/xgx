$ErrorActionPreference='Stop'
$page=Join-Path (Split-Path $PSScriptRoot -Parent) 'DebugHost\SG90\index.html'
$browser=Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft\Edge\Application\msedge.exe'
if(!(Test-Path -LiteralPath $browser)){$browser=Join-Path $env:ProgramFiles 'Google\Chrome\Application\chrome.exe'}
if(!(Test-Path -LiteralPath $browser)){throw 'Use desktop Edge or Chrome for Web Serial'}
Start-Process -FilePath $browser -ArgumentList ('"'+([Uri]::new($page)).AbsoluteUri+'"')
