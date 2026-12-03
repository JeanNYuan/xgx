param(
 [string]$Python='C:\Users\29380\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe',
 [string]$Gcc='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe'
)
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& $Python -B -X utf8 (Join-Path $PSScriptRoot 'vision-test.py')
if($LASTEXITCODE -ne 0){throw 'Vision regression failed'}
$exe=Join-Path ([IO.Path]::GetTempPath()) ('xgx-flow-'+[guid]::NewGuid().ToString('N')+'.exe')
try{
 $src=Join-Path $project 'Core/Src'
 & $Gcc -std=c11 -Wall -Wextra -Werror -DZDT42_VISION_TARGET -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') (Join-Path $PSScriptRoot 'flow-test.c') (Join-Path $src 'control_mode.c') (Join-Path $src 'block_vision.c') (Join-Path $src 'vision_protocol.c') (Join-Path $src 'line_follow.c') (Join-Path $src 'pid.c') -lm -o $exe
 if($LASTEXITCODE -ne 0){throw 'Flow compilation failed'}
 & $exe
 if($LASTEXITCODE -ne 0){throw 'Flow integration regression failed'}
 & $Gcc -std=c11 -Wall -Wextra -Werror -DZDT42_VISION_TARGET -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') (Join-Path $PSScriptRoot 'pickup-test.c') (Join-Path $src 'pickup_cycle.c') -lm -o $exe
 if($LASTEXITCODE -ne 0){throw 'Pickup compilation failed'}
 & $exe
 if($LASTEXITCODE -ne 0){throw 'Pickup sequencing regression failed'}
}finally{if(Test-Path -LiteralPath $exe){Remove-Item -LiteralPath $exe -Force}}
