param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& node (Join-Path $PSScriptRoot 'protocol-test.cjs')
if($LASTEXITCODE -ne 0){throw 'Control protocol regression failed'}
$output=Join-Path ([IO.Path]::GetTempPath()) ('xgx-mode-'+[guid]::NewGuid().ToString('N')+'.exe')
try{
 & $GccPath -std=c11 -Wall -Wextra -Werror -DZDT42_VISION_TARGET -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') -I (Join-Path $project 'Core/Src') (Join-Path $PSScriptRoot 'mode-test.c') -lm -o $output
 if($LASTEXITCODE -ne 0){throw 'Mode driver test compile failed'}
 & $output
 if($LASTEXITCODE -ne 0){throw 'Mode driver regression failed'}
}finally{if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}}
