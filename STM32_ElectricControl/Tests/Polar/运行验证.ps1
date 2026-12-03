param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& node (Join-Path $PSScriptRoot 'host-test.cjs')
if($LASTEXITCODE -ne 0){throw 'Host polar regression failed'}
$output=Join-Path ([IO.Path]::GetTempPath()) ('xgx-pose-'+[guid]::NewGuid().ToString('N')+'.exe')
try{
 & $GccPath -std=c11 -Wall -Wextra -Werror -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') -I (Join-Path $project 'Core/Src') (Join-Path $PSScriptRoot 'pose-test.c') (Join-Path $project 'Core/Src/robot_pose.c') -lm -o $output
 if($LASTEXITCODE -ne 0){throw 'Native polar compilation failed'}
 & $output
 if($LASTEXITCODE -ne 0){throw 'Native polar regression failed'}
}finally{if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}}
