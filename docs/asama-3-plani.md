# Aşama 3 planı: güvenlik katmanı

**İlerleme (30.11.2026):** adım 1-3 yazıldı. Simülatörde yalnız ayar denetimi denendi (ayarlarla
31/31 doğru, ayarsız 16 uyumsuzluk).
**Adım 4-5 (30.11 gece):** sanal kumanda UDP girişine geçti, güvenlik ayarlarıyla 3/3 uçuş.
Kumanda kaybı simülatörde: LOITER 5/5 1,0-1,1 sn LAND; GUIDED 1,0 sn LAND; yerde arm edilmiş 1,1
sn disarm; RTL görülmedi (S1-S3 geçti). Gerçek alıcı davranışı sınanmadı.
**Adım 6 (01.12):** görev yazılımı öldürülünce 4,3 sn, normal kapanınca 4,4 sn'de LAND (S4, S5);
hiç bağlanmazsa 30 sn boyunca mod değişmedi (S6; planlanan 60 sn yerine 30). Sanal kumandanın
(kimlik 255) heartbeat'i failsafe'i engellemedi. Gerçek telemetri kesintisi sınanmadı.
**Adım 7 (01.12, simülatörde):** S7 düşük batarya: ölçülen 6,38 V ("Battery 1 is low"), 10,1-10,3 sn
sonra LAND (`BATT_LOW_TIMER` 10 sn); S8 kritik: 5,58 V ("is critical"), yine ~10,2 sn (kritik de aynı
zamanlayıcıyı kullanıyor, daha hızlı değil); S7b: 7,0 V ayarında ölçülen 6,68 V < `BATT_ARM_VOLT`
7,4 olduğu için arm reddedildi ("below minimum arming voltage"). RTL görülmedi. Simülatör gerilimi
yük altında ayardan düşük ölçülür (ayar 6,8 → ölçülen 6,38); testler ayarı değil ölçülen gerilimi
esas alır. Gerçek 2S Li-ion'un yük altı çökmesi sınanmadı: 6,6/6,2 V eşikleri gerçek bataryada
ayarlanmalı, ve 10 sn'lik süre ani çökmelerde yeterli olmayabilir.
**Adım 8 (01.12, simülatörde):** iki ayrı koruma bulundu. (1) *Engelleme:* LOITER'da pilot tavana ya da
yarıçapa zorlasa da ArduPilot uçağı sınırdan marjin (2 m) kadar önce durduruyor: tavanda en çok
28,1 m, yarıçapta 78,1 m; sınır hiç aşılmadı, mod LOITER'da kaldı (S9, S10). Plan "aşılınca LAND"
diyordu; bu yüzden ilk testler başarısız oldu ve test gerçek davranışa göre yeniden yazıldı.
(2) *Aşım eylemi:* engellemenin olmadığı STABILIZE modunda tavan aşılınca "Max Alt fence breached",
LAND'e geçti, en çok 29,7-30,2 m, RTL yok (S9b). **Yatay sınırın aşım eylemi ayrıca sınanmadı**
(eylem ayarı tavanla ortak, ama STABILIZE'da yatay aşım için irtifanın elle tutulması gerekir).
Plandaki S11 değişmişti; **S12 gaz kesme:** havada interlock kapatılınca motor kesildi
("MotorInterlock LOW", "Potential Thrust Loss"); 10 m'den 1 m altına 8,8-9,0 sn'de indi, ~20,5 sn'de
disarm; mod LOITER'da kaldı. Simülatörde yere 1,6 m/s çarptı: gerçekte havada gaz kesmek
helikopteri düşürür, bu yalnız kesmenin çalıştığını gösterir.
**Adım 9 (01.12):** belgeler güncellendi; **Aşama 3 simülatörde tamamlandı.** Sonraki: Aşama 4.
Yazarken bulunanlar: `SERIAL8_PROTOCOL` simülatörde yok; ayarlar küçük gruplar halinde istenmeli;
`baslat.ps1` `.elf` dosyasını açamıyordu (düzeltildi).

30.11.2026, Opus alt ajanı hazırladı. Ayar davranışları ArduPilot `7881f752` kaynağında okundu;
**simülatörde henüz denenmedi** (bu not plan yazıldığı günün durumudur; sonradan denendi, yukarıdaki
ilerleme notlarına bakın).

## Bulgular (planı belirleyen)

1. Görev yazılımı ölünce failsafe **bugünkü haliyle çalışmaz**: görev yazılımı, sanal kumanda ve
   Mission Planner aynı sistem kimliğini (255) kullanıyor; biri sustuğunda öbürü "yer istasyonu var"
   dedirtiyor. Çözüm: görev yazılımına ayrı kimlik (245) ve `MAV_GCS_SYSID=245`.
2. `FS_OPTIONS` varsayılanı yüzünden LOITER'da yer istasyonu kaybı LAND yapmaz: `FS_OPTIONS=0`.
3. Kumanda kaybını simülatörde denemek için sanal kumanda RC override yerine SITL'in UDP kumanda
   girişini (127.0.0.1:5501) kullanmalı; `SIM_RC_FAIL=1` o zaman sinyali keser.
4. Geofence ihlalinde varsayılan eylem RTL'e geçirebilir: `FENCE_ACTION=2` (iniş).
5. Simülatör bataryası 3S benzeri: `SIM_BATT_VOLTAGE=8.4` ile 2S eşikleri denenir.

## Dosyalar

`sitl/suyla-guvenlik.parm`, `sitl/sitl-2s.parm` (yeni); `sitl/baslat.ps1`; `commands.py` (izinli
komutlar: GUIDED/LOITER/RTL/LAND mod, kalkış, hız, konum hedefi); `safety.py` (komut kapısı, pilot
mod değiştirince kilit, ön kontrol, parametre denetimi); `link.py`, `vehicle.py`, `config.py`;
sanal kumanda (UDP RC, `SIM_` ayarı); `tests/sitl/` (`pytest -m sitl`).

## Ana ayarlar

| Ayar | Değer |
| --- | --- |
| FS_THR_ENABLE / RC_FS_TIMEOUT | 3 (LAND) / 1 sn |
| FS_GCS_ENABLE / FS_GCS_TIMEOUT / MAV_GCS_SYSID | 5 (LAND) / 5 sn / 245 |
| FS_OPTIONS / RC_OPTIONS | 0 / 34 (MAVLink override yok sayılır) |
| BATT_LOW_VOLT / BATT_CRT_VOLT / eylemler | 6,6 / 6,2 V / ikisi de LAND; BATT_ARM_VOLT 7,4 (öneri) |
| FENCE_ENABLE / TYPE / ACTION / ALT_MAX / RADIUS | 1 / 3 / 2 (iniş) / 30 m / 80 m (SITL) |
| RC8_OPTION / RC9_OPTION | 32 (interlock; gaz kesme de bu) / 0 (ayrı acil durdurma kullanılamıyor) |
| ARMING_RUDDER / SERIAL8_PROTOCOL | 2 (stick ile arm) / -1 (Bluetooth kapalı) |

Hiçbir failsafe RTL ya da "terminate" seçmez.

## Simülatör testleri (süre ölçümlü)

Kumanda kaybı (LOITER, GUIDED, yerde): en geç 5 sn'de LAND (5/5). Görev yazılımı öldürülür ya da
kapanır: LAND (4,5-7 sn). Görev yazılımı hiç bağlanmaz: tepki yok. Batarya düşük ve kritik: LAND.
Geofence tavanı: LAND, RTL yok. Interlock (gaz kesme): rotorun ne kadar hızlı durduğu ölçülür. Stick ile
arm/disarm regresyonu.

## Sıra

1) parm dosyaları ve testleri, 2) komut listesi ve güvenlik kapısı, 3) bağlantı ve parametre
denetimi, 4) sanal kumanda UDP kumanda, 5) SITL altyapısı + kumanda kaybı, 6) yer istasyonu kaybı,
7) batarya, 8) geofence ve motor kesme, 9) belgeler. Her adımda ruff, mypy, pytest.

## Kararlar (kullanıcı 30.11.2026: K1-K10 hepsi onaylandı)

K1 sanal kumanda UDP RC; K2 test aracı yalnız simülatörde `SIM_*` yazar; K3 görev yazılımı kimliği
245 (sonuç: yalnız Mission Planner ile elle uçuşta yer istasyonu failsafe'i kurulmaz, MP joystick'i
çalışmaz); K4 `FS_OPTIONS=0`; K5 geofence ihlalinde iniş; K6 düşük/kritik batarya iniş; K7 ayrı acil
motor kesme anahtarı (**uygulanamadı**: ArduPilot helikopterde interlock ile birlikte yasak, SITL
"Interlock/E-Stop Conflict"; kullanıcı 30.11: gaz kesme interlock anahtarıyla); K8 güvenlik ayarlarını okumak için `PARAM_REQUEST_READ`; K9 SITL sınırı
30 m / 80 m; K10 MAVLink override yok sayılır.

## Riskler

- Simülatör batarya ve kumanda kaybı gerçeği temsil etmez; RP2/ELRS'in kopunca sinyali kestiği
  doğrulanmadı (yer testi).
- Gaz sıfırken geofence ihlalinde araç havada disarm olabilir (tavan hariç).
- Acil motor kesme havada helikopteri düşürür: yalnız hakem ya da pilot kararı.
- Eski simülatör ayarları (eeprom) yeni ayar dosyasını gölgeler: temiz klasör ve parametre denetimi.
- Yer istasyonu failsafe'i 5 sn WiFi kesintisinde gereksiz iniş yapabilir.
- "Yarım gaz" şartının LAND ile karşılandığı TÜBİTAK cevabına bağlı.
