param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$output=Join-Path ([IO.Path]::GetTempPath()) ('xgx-dm-direct-'+[guid]::NewGuid().ToString('N')+'.exe')
try{
 & $GccPath -std=c11 -Wall -Wextra -Werror -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') -I (Join-Path $project 'Core/Src') (Join-Path $PSScriptRoot 'safety-test.c') -lm -o $output
 if($LASTEXITCODE -ne 0){throw 'Direct DM test compilation failed'}
 & $output
 if($LASTEXITCODE -ne 0){throw 'Direct DM regression failed'}
}finally{if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}}
