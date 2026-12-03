param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$output=Join-Path ([IO.Path]::GetTempPath()) ('xgx-gripper-'+[guid]::NewGuid().ToString('N')+'.exe')
try{
 & $GccPath -std=c11 -Wall -Wextra -Werror -DGRIPPER_NATIVE_TEST -I (Join-Path $project 'Core/Inc') (Join-Path $project 'Core/Src/sg90_gripper.c') (Join-Path $PSScriptRoot 'driver-test.c') -o $output
 if($LASTEXITCODE -ne 0){throw 'Gripper driver compile failed'}
 & $output
 if($LASTEXITCODE -ne 0){throw 'Gripper driver regression failed'}
}finally{if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}}
