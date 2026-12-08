# ArduPilot helikopter simülatörünü (SITL) **bu terminalde** başlatır ve çalıştığı sürece bekler.
# Ctrl+C, terminali kapatmak ya da 5760'a bağlanan programın çıkması simülasyonu durdurur.
# Bağlantı: TCP 127.0.0.1:5760 (Mission Planner ya da görev
# yazılımı). Yalnızca bu bilgisayardan bağlanılır.
#
#   .\sitl\baslat.ps1          # önceki simülasyon ayarlarıyla sürer (calisma\eeprom.bin)
#   .\sitl\baslat.ps1 -Yeni    # simüle edilen kartın ayarlarını sıfırlar
#   .\sitl\baslat.ps1 -Guvenliksiz      # güvenlik ayarlarını yüklemeden (yalnız karşılaştırma için)
#   .\sitl\baslat.ps1 -Akis             # ayrıca optik akış ve lidar (Aşama 7, sitl-akis.parm)
#
# Varsayılan olarak güvenlik ayarları (suyla-guvenlik.parm) ve 2S batarya (sitl-2s.parm) yüklenir.
# Ayar dosyası değişince -Yeni verin: simüle kartta kayıtlı eski değerler dosyadakileri gölgeler.

param([switch]$Yeni, [switch]$Guvenliksiz, [switch]$Akis)

$ErrorActionPreference = "Stop"
$bin = Join-Path $PSScriptRoot "ardupilot-bin"
$work = Join-Path $PSScriptRoot "calisma"
$elf = Join-Path $bin "ArduHeli.elf"
# Başlangıç konumu: ArduPilot'un test sahası (Canberra). Gerçek uçuş alanı belli olunca değişir.
$home_ = "-35.363261,149.165230,584,353"

if (-not (Test-Path $elf)) { throw "Simülatör yok. Önce: .\sitl\indir.ps1" }
if (Get-Process "ArduHeli*" -ErrorAction SilentlyContinue) { throw "Simülatör zaten çalışıyor; önce onu kapatın." }
New-Item -ItemType Directory -Force $work | Out-Null
if ($Yeni) { Remove-Item (Join-Path $work "eeprom.bin") -ErrorAction SilentlyContinue }

$defaults = "$bin\copter-heli.parm"
if (-not $Guvenliksiz) { $defaults += ",$PSScriptRoot\suyla-guvenlik.parm,$PSScriptRoot\sitl-2s.parm" }
if ($Akis) { $defaults += ",$PSScriptRoot\sitl-akis.parm" }
$arguments = "-M heli --home $home_ --defaults `"$defaults`" -I0"
# Windows ".elf" uzantısını program saymaz ("bununla ne açayım" diye sorar), bu yüzden dosya
# doğrudan (kabuk ilişkilendirmesi olmadan) çalıştırılır. ".exe" kopyası oluşturulmaz: antivirüs
# bu kopyayı engelleyebiliyor.
$start = New-Object System.Diagnostics.ProcessStartInfo
$start.FileName = $elf
$start.Arguments = $arguments
$start.WorkingDirectory = $work
$start.UseShellExecute = $false
Write-Host "Simülatör başlıyor. Mission Planner: sağ üstte TCP seçip Connect, adres 127.0.0.1, port 5760."
$process = [System.Diagnostics.Process]::Start($start)
try { $process.WaitForExit() } finally { if (-not $process.HasExited) { $process.Kill() } }
Write-Host "Simülatör durdu (çıkış $($process.ExitCode))."
