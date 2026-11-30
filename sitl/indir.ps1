# ArduPilot helikopter simülatörünü (SITL) resmî sunucudan indirir ve SHA256SUMS.txt ile doğrular.
# Dosyalar ardupilot-bin\ klasörüne iner (Git'e girmez). Özet tutmazsa hiçbir dosya kullanılmaz:
# sunucudaki sürüm değişmiş demektir; yeni sürüm bilinçli olarak seçilip SHA256SUMS.txt güncellenir.
#
#   .\sitl\indir.ps1

$ErrorActionPreference = "Stop"
$base = "https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable"
# copter-heli.parm, simülatörle aynı ArduPilot sürümünden (git.txt içindeki commit) alınır.
$commit = "7881f7523ec89641bd8b12da40573f7bf38ea9d1"
$parmUrl = "https://raw.githubusercontent.com/ArduPilot/ardupilot/$commit/Tools/autotest/default_params/copter-heli.parm"
$target = Join-Path $PSScriptRoot "ardupilot-bin"
$partial = "$target.partial"
$sums = Get-Content (Join-Path $PSScriptRoot "SHA256SUMS.txt") | Where-Object { $_.Trim() } | ForEach-Object {
    $hash, $name = $_ -split "\s+", 2
    [pscustomobject]@{ Hash = $hash.ToUpper(); Name = $name.Trim() }
}

if (Test-Path $partial) { Remove-Item -Recurse -Force $partial }
New-Item -ItemType Directory $partial | Out-Null
foreach ($file in $sums) {
    $url = if ($file.Name -eq "copter-heli.parm") { $parmUrl } else { "$base/" + [uri]::EscapeDataString($file.Name) }
    $out = Join-Path $partial $file.Name
    # curl.exe Windows sertifika deposunu kullanır (Python indirmelerini bozan HTTPS taramasından etkilenmez).
    curl.exe -sS --fail -L -o $out $url
    if ($LASTEXITCODE -ne 0) { throw "İndirilemedi: $url" }
    $actual = (Get-FileHash $out -Algorithm SHA256).Hash
    if ($actual -ne $file.Hash) {
        Remove-Item -Recurse -Force $partial
        throw "Özet tutmadı: $($file.Name). Sunucudaki sürüm değişmiş olabilir; hiçbir dosya kullanılmadı."
    }
    Write-Host "tamam: $($file.Name)"
}
if (Test-Path $target) { Remove-Item -Recurse -Force $target }
Rename-Item $partial $target
Write-Host "Simülatör hazır: $target"
