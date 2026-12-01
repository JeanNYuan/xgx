param(
    [Parameter(Mandatory=$true)][string]$InputFile,
    [string]$OutputFile
)
$ErrorActionPreference = 'Stop'
if (!$OutputFile) { $OutputFile = [IO.Path]::ChangeExtension($InputFile, '.elf') }
$source = [IO.Path]::GetFullPath($InputFile)
$destination = [IO.Path]::GetFullPath($OutputFile)
if ($source -ieq $destination) { throw 'Input AXF must be preserved.' }
[byte[]]$image = [IO.File]::ReadAllBytes($source)
function U16([int]$at) { [BitConverter]::ToUInt16($image, $at) }
function U32([int]$at) { [long][BitConverter]::ToUInt32($image, $at) }
function CheckRange([long]$start, [long]$size) {
    if ($start -lt 0 -or $size -lt 0 -or $start + $size -gt $image.LongLength) {
        throw 'ELF table or payload is outside the input file.'
    }
}
if ($image.Length -lt 52 -or (U32 0) -ne 0x464c457f -or
    $image[4] -ne 1 -or $image[5] -ne 1 -or (U16 18) -ne 40) {
    throw 'Expected a little-endian ARM ELF32 AXF.'
}
$phoff = U32 28; $phsize = U16 42; $phcount = U16 44
$shoff = U32 32; $shsize = U16 46; $shcount = U16 48
if ($phsize -lt 32 -or $shsize -lt 40 -or !$phcount -or !$shcount) {
    throw 'Unsupported ELF header tables.'
}
CheckRange $phoff ($phsize * $phcount)
CheckRange $shoff ($shsize * $shcount)
$loads = @(); $otherHeaders = @(); $sections = @()
for ($i = 0; $i -lt $phcount; $i++) {
    $at = $phoff + $i * $phsize
    $values = @(0..7 | ForEach-Object { U32 ($at + $_ * 4) })
    if ($values[0] -eq 1) {
        if ($values[4] -gt $values[5]) { throw 'Invalid ELF LOAD size.' }
        CheckRange $values[1] $values[4]
        if ($values[4] -and $values[1] -lt 52) { throw 'ELF header is part of the load image.' }
        $loads += ,$values
    } elseif ($values[0] -ne 6) { $otherHeaders += ,$values }
}
for ($i = 0; $i -lt $shcount; $i++) {
    $at = $shoff + $i * $shsize
    $type = U32 ($at + 4); $flags = U32 ($at + 8)
    $size = U32 ($at + 20)
    if (($flags -band 2) -and $size) {
        $section = [pscustomobject]@{Type=$type; Flags=$flags; Vma=(U32 ($at+12)); Offset=(U32 ($at+16)); Size=$size}
        if ($type -ne 8) { CheckRange $section.Offset $size }
        $sections += $section
    }
}
# Keil scatter loading stores RAM initializers in a flash LOAD with a RAM VMA.
# Split LOADs by file ranges so each allocated section has an explicit VMA/LMA.
# All payload, symbols, DWARF, section offsets and the entry point remain intact.
$headers = @($otherHeaders)
foreach ($section in @($sections | Where-Object Type -NE 8)) {
    $owners = @($loads | Where-Object {
        $section.Offset -ge $_[1] -and $section.Offset + $section.Size -le $_[1] + $_[4]
    })
    if ($owners.Count -ne 1) { throw 'Allocated section has no unique file-backed LOAD.' }
}
foreach ($load in $loads) {
    if (!$load[4]) { continue }
    $first = $load[1]; $last = $first + $load[4]
    $members = @($sections | Where-Object {
        $_.Type -ne 8 -and $_.Offset -ge $first -and $_.Offset + $_.Size -le $last
    })
    $boundaries = @($first; $last; foreach ($s in $members) { $s.Offset; $s.Offset + $s.Size }) | Sort-Object -Unique
    for ($i = 0; $i -lt $boundaries.Count - 1; $i++) {
        $start = [long]$boundaries[$i]; $size = [long]$boundaries[$i+1] - $start
        $owners = @($members | Where-Object { $start -ge $_.Offset -and $start -lt $_.Offset + $_.Size })
        if ($owners.Count -gt 1) { throw 'Allocated sections overlap in the file.' }
        $lma = $load[3] + $start - $first
        $vma = if ($owners.Count) { $owners[0].Vma + $start - $owners[0].Offset } else { $lma }
        $headers += ,@(1, $start, $vma, $lma, $size, $size, $load[6], 1)
    }
}
foreach ($section in @($sections | Where-Object Type -EQ 8)) {
    $flags = 4 -bor $(if ($section.Flags -band 1) { 2 } else { 0 })
    $headers += ,@(1, 0, $section.Vma, $section.Vma, 0, $section.Size, $flags, 1)
}
if ($headers.Count -gt 4096) { throw 'Too many normalized program headers.' }
$newOffset = [int](($image.Length + 3) -band -4)
$result = New-Object byte[] ($newOffset + 32 * $headers.Count)
[Array]::Copy($image, $result, $image.Length)
[BitConverter]::GetBytes([uint32]$newOffset).CopyTo($result, 28)
[BitConverter]::GetBytes([uint16]32).CopyTo($result, 42)
[BitConverter]::GetBytes([uint16]$headers.Count).CopyTo($result, 44)
for ($i = 0; $i -lt $headers.Count; $i++) {
    for ($j = 0; $j -lt 8; $j++) {
        [BitConverter]::GetBytes([uint32]$headers[$i][$j]).CopyTo($result, $newOffset + $i * 32 + $j * 4)
    }
}
# Confirm every original LOAD byte still has its original physical address.
foreach ($load in $loads) {
    $parts = @($headers | Where-Object { $_[0] -eq 1 -and $_[4] -and $_[1] -ge $load[1] -and $_[1]+$_[4] -le $load[1]+$load[4] } | Sort-Object { $_[1] })
    $cursor = $load[1]
    foreach ($part in $parts) {
        if ($part[1] -ne $cursor -or $part[3] -ne $load[3]+$cursor-$load[1]) { throw 'LOAD address preservation failed.' }
        $cursor += $part[4]
    }
    if ($cursor -ne $load[1]+$load[4]) { throw 'LOAD payload preservation failed.' }
}
$temporary = $destination + '.tmp'
try {
    [IO.File]::WriteAllBytes($temporary, $result)
    Move-Item -LiteralPath $temporary -Destination $destination -Force
} finally {
    if (Test-Path -LiteralPath $temporary) { Remove-Item -LiteralPath $temporary -Force }
}
Write-Host "EmberProbe ELF -> $destination"
