param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$project=Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
& node (Join-Path $PSScriptRoot 'protocol-test.cjs')
if($LASTEXITCODE -ne 0){throw 'Mission protocol test failed'}
$nativeTemp=Join-Path ([IO.Path]::GetTempPath()) ('xgx-mission-'+[guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $nativeTemp | Out-Null
$outputs=@()
try{
 foreach($name in @('mission-test','vision-test','line-test')){
  $output=Join-Path $nativeTemp ($name+'.exe');$outputs+=$output
  $extra=@();if($name -eq 'vision-test'){$extra=@((Join-Path $project 'Core/Src/vision_protocol.c'))};if($name -eq 'mission-test'){$extra=@('-DGRIPPER_NATIVE_TEST',(Join-Path $project 'Core/Src/sg90_gripper.c'))}
  & $GccPath @extra -std=c11 -Wall -Wextra -Werror -I (Join-Path $project 'Tests/Hiwonder') -I (Join-Path $project 'Core/Inc') -I (Join-Path $project 'Core/Src') (Join-Path $PSScriptRoot ($name+'.c')) -lm -o $output
  if($LASTEXITCODE -ne 0){throw "Compile failed: $name"}
  if($name -eq 'mission-test'){& $output (Join-Path $PSScriptRoot 'profile-commands.bin') (Join-Path $PSScriptRoot 'profile-hash.txt')}else{& $output}
  if($LASTEXITCODE -ne 0){throw "Test failed: $name"}
 }
}finally{
 foreach($output in $outputs){if(Test-Path -LiteralPath $output){Remove-Item -LiteralPath $output -Force}}
 Remove-Item -LiteralPath $nativeTemp -Force
}
