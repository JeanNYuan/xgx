param(
    [string]$KeilExecutable = 'D:\Keil_v5\UV4\UV4.exe',
    [string]$Target = 'ROBOT_CAN',
    [switch]$Rebuild
)
$ErrorActionPreference = 'Stop'
$projectDirectory = Join-Path (Split-Path $PSScriptRoot -Parent) 'MDK-ARM'
$projectFile = Join-Path $projectDirectory 'xiaogongxun.uvprojx'
if (!(Test-Path -LiteralPath $KeilExecutable -PathType Leaf)) {
    throw "Keil compiler is missing at $KeilExecutable"
}
[xml]$project = Get-Content -LiteralPath $projectFile -Raw
$definition = @($project.Project.Targets.Target | Where-Object TargetName -CEQ $Target)
if ($definition.Count -ne 1) {
    throw "Unknown target '$Target'. Available targets: $($project.Project.Targets.Target.TargetName -join ', ')"
}
if ($Target -notmatch '^[A-Za-z0-9_]+$') { throw 'Invalid target name' }
$output = $definition[0].TargetOption.TargetCommonOption
if (!$output.OutputDirectory -or !$output.OutputName) { throw 'Missing output configuration' }
$outputDirectory = Join-Path $projectDirectory $output.OutputDirectory
$buildFlag = if ($Rebuild) { '-r' } else { '-b' }
$logPath = [IO.Path]::GetTempFileName()
$mutex = New-Object Threading.Mutex($false, ('Local\XgxKeil_' + [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($projectDirectory)).Replace('/','_').Replace('+','_')))
$locked = $false
try {
    try { $locked = $mutex.WaitOne(0) } catch [Threading.AbandonedMutexException] { $locked = $true }
    if (!$locked) { throw 'Another build is running for this project.' }
    $arguments = '{0} xiaogongxun.uvprojx -t {1} -j0 -o "{2}"' -f $buildFlag, $Target, $logPath
    $build = Start-Process -FilePath $KeilExecutable -WorkingDirectory $projectDirectory -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
    $text = Get-Content -LiteralPath $logPath -Raw
    Write-Host $text
    if ($build.ExitCode -notin 0, 1 -or $text -notmatch ' - 0 Error\(s\),') {
        throw "Build failed. EmberProbe launch is blocked. Exit $($build.ExitCode)"
    }
    foreach ($extension in 'axf', 'hex') {
        $artifact = Join-Path $outputDirectory "$($output.OutputName).$extension"
        if (!(Test-Path -LiteralPath $artifact -PathType Leaf)) { throw "Missing output $artifact" }
        Write-Host ("{0} -> {1}" -f $Target, $artifact)
    }
    $axf = Join-Path $outputDirectory "$($output.OutputName).axf"
    & (Join-Path $PSScriptRoot 'prepare-elf.ps1') -InputFile $axf
} finally {
    if ($locked) { $mutex.ReleaseMutex() }
    $mutex.Dispose()
    Remove-Item -LiteralPath $logPath -Force -ErrorAction SilentlyContinue
}
