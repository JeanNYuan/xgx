param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& node (Join-Path $PSScriptRoot 'host-defaults-test.cjs')
if($LASTEXITCODE -ne 0){throw 'Default/zero host regression failed'}
if(!(Test-Path -LiteralPath $GccPath)){throw 'Supply -GccPath for a native GCC compiler'}
$output=Join-Path ([IO.Path]::GetTempPath()) ('xgx-zero-'+[guid]::NewGuid().ToString('N')+'.exe')
try{
 & $GccPath -std=c11 -Wall -Wextra -Werror -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') -I (Join-Path $project 'Core/Src') (Join-Path $PSScriptRoot 'dm-zero-test.c') (Join-Path $project 'Core/Src/dm_trajectory.c') -lm -o $output
 if($LASTEXITCODE -ne 0){throw 'Zero driver test compilation failed'}
 & $output
 if($LASTEXITCODE -ne 0){throw 'Zero driver regression failed'}
}finally{
 if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}
}
