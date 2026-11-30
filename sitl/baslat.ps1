# ArduPilot helikopter simülatörünü (SITL) ayrı bir pencerede başlatır.
# Pencere kapanınca ya da 5760'a bağlanan program çıkınca simülasyon durur. Bağlantı: TCP 127.0.0.1:5760 (Mission Planner ya da görev
# yazılımı). Yalnızca bu bilgisayardan bağlanılır.
#
#   .\sitl\baslat.ps1          # önceki simülasyon ayarlarıyla sürer (calisma\eeprom.bin)
#   .\sitl\baslat.ps1 -Yeni    # simüle edilen kartın ayarlarını sıfırlar
#   .\sitl\baslat.ps1 -Guvenlik -Yeni   # güvenlik ayarlarıyla (suyla-guvenlik.parm + 2S batarya)
#
# -Guvenlik açıkken MAVLink kumanda taklidi yok sayılır; sanal kumanda henüz bunu kullandığı için
# varsayılan olarak kapalıdır (Aşama 3 adım 4'e kadar). Ayar dosyası değişince -Yeni verin: simüle
# kartta kayıtlı eski değerler dosyadakileri gölgeler.

param([switch]$Yeni, [switch]$Guvenlik)

$ErrorActionPreference = "Stop"
$bin = Join-Path $PSScriptRoot "ardupilot-bin"
$work = Join-Path $PSScriptRoot "calisma"
$elf = Join-Path $bin "ArduHeli.elf"
# Windows ".elf" uzantısını program saymaz ("bununla ne açayım" diye sorar): .exe adlı kopya çalıştırılır.
$exe = Join-Path $bin "ArduHeli.exe"
# Başlangıç konumu: ArduPilot'un test sahası (Canberra). Gerçek uçuş alanı belli olunca değişir.
$home_ = "-35.363261,149.165230,584,353"

if (-not (Test-Path $elf)) { throw "Simülatör yok. Önce: .\sitl\indir.ps1" }
if (Get-Process ArduHeli -ErrorAction SilentlyContinue) { throw "Simülatör zaten çalışıyor; önce penceresini kapatın." }
if (-not (Test-Path $exe) -or (Get-FileHash $exe).Hash -ne (Get-FileHash $elf).Hash) { Copy-Item $elf $exe -Force }
New-Item -ItemType Directory -Force $work | Out-Null
if ($Yeni) { Remove-Item (Join-Path $work "eeprom.bin") -ErrorAction SilentlyContinue }

$defaults = "$bin\copter-heli.parm"
if ($Guvenlik) { $defaults += ",$PSScriptRoot\suyla-guvenlik.parm,$PSScriptRoot\sitl-2s.parm" }
$arguments = "-M heli --home $home_ --defaults `"$defaults`" -I0"
$process = Start-Process $exe -ArgumentList $arguments -WorkingDirectory $work -PassThru
Start-Sleep -Seconds 1
if ($process.HasExited) { throw "Simülatör hemen kapandı (çıkış $($process.ExitCode))." }
Write-Host "Simülatör başladı. Mission Planner: sağ üstte TCP seçip Connect, adres 127.0.0.1, port 5760."
