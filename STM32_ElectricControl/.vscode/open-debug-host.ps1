param([ValidateSet("Manual","Mission")][string]$Mode="Manual")
$ErrorActionPreference = 'Stop'
$page = Join-Path (Split-Path $PSScriptRoot -Parent) 'DebugHost\index.html'
if (!(Test-Path -LiteralPath $page)) { throw ("Missing debug page: "+$page) }
$url=([Uri]::new($page)).AbsoluteUri
if($Mode -eq 'Mission'){$url+='#groups'}
$candidates = @(
    (Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft\Edge\Application\msedge.exe'),
    (Join-Path $env:ProgramFiles 'Microsoft\Edge\Application\msedge.exe'),
    (Join-Path $env:ProgramFiles 'Google\Chrome\Application\chrome.exe')
)
$browser = $candidates | Where-Object {Test-Path -LiteralPath $_ -PathType Leaf} | Select-Object -First 1
if (!$browser) { throw 'Install desktop Edge or Chrome to use the Web Serial debug host' }
Start-Process -FilePath $browser -ArgumentList ('"{0}"' -f $url)
