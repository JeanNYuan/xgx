param(
    [string]$KeilExecutable = 'D:\Keil_v5\UV4\UV4.exe',
    [ValidateSet('ZDT42_CAN1', 'ZDT42_VISION')]
    [string]$Target = 'ZDT42_CAN1',
    [switch]$Rebuild
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $KeilExecutable -PathType Leaf)) {
    throw "Keil executable not found: $KeilExecutable"
}

$projectDirectory = Join-Path (Split-Path $PSScriptRoot -Parent) 'MDK-ARM'
$projectFile = Join-Path $projectDirectory 'xiaogongxun.uvprojx'
[xml]$project = Get-Content -LiteralPath $projectFile -Raw
$targetDefinition = $project.Project.Targets.Target | Where-Object TargetName -eq $Target
$output = $targetDefinition.TargetOption.TargetCommonOption
if (-not $output.OutputDirectory -or -not $output.OutputName) {
    throw "Missing Keil build output settings for $Target"
}
$outputDirectory = Join-Path $projectDirectory $output.OutputDirectory
$buildFlag = if ($Rebuild) { '-r' } else { '-b' }
$logPath = [IO.Path]::GetTempFileName()
try {
    $arguments = '{0} xiaogongxun.uvprojx -t {1} -j0 -o "{2}"' -f $buildFlag, $Target, $logPath
    $build = Start-Process -FilePath $KeilExecutable -WorkingDirectory $projectDirectory `
        -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
    $buildOutput = Get-Content -LiteralPath $logPath -Raw
    Write-Host $buildOutput
    if ($build.ExitCode -notin 0, 1 -or $buildOutput -notmatch ' - 0 Error\(s\),') {
        throw "Keil build failed (exit $($build.ExitCode))."
    }
    foreach ($extension in 'axf', 'hex') {
        $artifact = Join-Path $outputDirectory "$($output.OutputName).$extension"
        if (-not (Test-Path -LiteralPath $artifact -PathType Leaf)) {
            throw "Expected build artifact is missing: $artifact"
        }
        Write-Host "$Target output: $artifact"
    }
} finally {
    Remove-Item -LiteralPath $logPath -Force
}
