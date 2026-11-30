# ArduPilot helikopter simülatörünü (SITL) ayrı bir pencerede başlatır.
# Pencere kapanınca ya da 5760'a bağlanan program çıkınca simülasyon durur. Bağlantı: TCP 127.0.0.1:5760 (Mission Planner ya da görev
# yazılımı). Yalnızca bu bilgisayardan bağlanılır.
#
#   .\sitl\baslat.ps1          # önceki simülasyon ayarlarıyla sürer (calisma\eeprom.bin)
#   .\sitl\baslat.ps1 -Yeni    # simüle edilen kartın ayarlarını sıfırlar

param([switch]$Yeni)

$ErrorActionPreference = "Stop"
$bin = Join-Path $PSScriptRoot "ardupilot-bin"
$work = Join-Path $PSScriptRoot "calisma"
$exe = Join-Path $bin "ArduHeli.elf"
# Başlangıç konumu: ArduPilot'un test sahası (Canberra). Gerçek uçuş alanı belli olunca değişir.
$home_ = "-35.363261,149.165230,584,353"

if (-not (Test-Path $exe)) { throw "Simülatör yok. Önce: .\sitl\indir.ps1" }
New-Item -ItemType Directory -Force $work | Out-Null
if ($Yeni) { Remove-Item (Join-Path $work "eeprom.bin") -ErrorAction SilentlyContinue }

$arguments = "-M heli --home $home_ --defaults `"$bin\copter-heli.parm`" -I0"
Start-Process $exe -ArgumentList $arguments -WorkingDirectory $work
Write-Host "Simülatör başladı. Mission Planner: sağ üstte TCP seçip Connect, adres 127.0.0.1, port 5760."
