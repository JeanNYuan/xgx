param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& node (Join-Path $PSScriptRoot 'host-test.cjs')
if($LASTEXITCODE -ne 0){throw 'Host regression failed'}
& node (Join-Path $PSScriptRoot 'device-monitor-test.cjs')
if($LASTEXITCODE -ne 0){throw 'Device monitor regression failed'}
if(!(Test-Path -LiteralPath $GccPath)){throw 'Supply -GccPath for a native GCC compiler'}
$tempRoot=Join-Path ([IO.Path]::GetTempPath()) ('xgx7-servo-check-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tempRoot | Out-Null
$outputs=@()
try{
 foreach($name in @('servo-test','uart-test')){
  $output=Join-Path $tempRoot ($name+'.exe');$outputs+=$output
  & $GccPath -std=c11 -Wall -Wextra -Werror -I $PSScriptRoot -I (Join-Path $project 'Core/Inc') -I (Join-Path $project 'Core/Src') (Join-Path $PSScriptRoot ($name+'.c')) -o $output
  if($LASTEXITCODE -ne 0){throw ('Compile failed: '+$name)}
  & $output
  if($LASTEXITCODE -ne 0){throw ('Test failed: '+$name)}
 }
}finally{
 foreach($output in $outputs){if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}}
 Remove-Item -LiteralPath $tempRoot -Force
}
