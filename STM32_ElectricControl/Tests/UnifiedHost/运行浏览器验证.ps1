param([string]$Project=(Split-Path (Split-Path $PSScriptRoot -Parent) -Parent),[string]$OutputDirectory=(Join-Path ([IO.Path]::GetTempPath()) ('xgx-unified-'+[guid]::NewGuid().ToString('N'))))
$ErrorActionPreference='Stop'
$edge=Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft\Edge\Application\msedge.exe'
if(!(Test-Path -LiteralPath $edge)){throw 'Edge not found'}
New-Item -ItemType Directory -Path $OutputDirectory -Force | Out-Null
$outputRoot=(Resolve-Path -LiteralPath $OutputDirectory).Path
$html=Get-Content -LiteralPath (Join-Path $Project 'DebugHost/index.html') -Raw
$fixture=Get-Content -LiteralPath (Join-Path $Project 'Tests/UnifiedHost/browser-fixture.js') -Raw
$base=([Uri]::new((Join-Path $Project 'DebugHost')+'\')).AbsoluteUri
$html=$html.Replace('<head>','<head><base href="'+$base+'">').Replace('</body>','<script>'+$fixture+'</script></body>')
$preview=Join-Path $outputRoot 'preview.html';$dom=Join-Path $outputRoot 'dom.html'
Set-Content -LiteralPath $preview -Value $html -Encoding utf8
$arguments=@('--headless','--disable-gpu','--no-first-run','--allow-file-access-from-files','--virtual-time-budget=20000',('--user-data-dir='+ (Join-Path $outputRoot 'edge-profile')),('--screenshot='+ (Join-Path $outputRoot 'preview.png')),'--window-size=1550,1700','--hide-scrollbars','--dump-dom',([Uri]::new($preview)).AbsoluteUri)
& $edge @arguments 2> (Join-Path $outputRoot 'edge.log') | Set-Content -LiteralPath $dom -Encoding utf8
$result=Get-Content -LiteralPath $dom -Raw
if($result -notmatch 'data-browser-checks="passed"' -or $result -match 'data-test-error='){throw ('Browser validation failed; see '+$dom)}
Write-Host 'PASS: one shared transport, four independent groups, position teach, group-only upload/hash readback, pause before group, heartbeat, manual-only resume and stop cancels pending run.'
Write-Host ('Preview -> '+(Join-Path $outputRoot 'preview.png'))
