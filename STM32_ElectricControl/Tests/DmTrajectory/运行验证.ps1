param([string]$GccPath='D:\.stm32\clion-toolchain\clion-toolchain\clion工具链组件\mingw64\bin\gcc.exe')
Write-Host 'Acceleration planning retired; running current direct-target regression.'
& (Join-Path (Split-Path $PSScriptRoot -Parent) 'DmDirect/运行验证.ps1') -GccPath $GccPath
