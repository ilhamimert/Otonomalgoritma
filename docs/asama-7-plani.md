# Aşama 7: GPS'siz uçuş (plan ve sonuçlar, 07-08.12.2026)

**Durum: simülatörde tamamlandı (08.12.2026).** Kabul ölçütü SITL'de sağlandı: GPS kesilince konum tutuluyor (6 m'de 60 sn, 0,34 m), güvenle iniliyor; sapma ölçüldü ve aşağıda raporlandı.

**Durum: adım 1 bitti (07.12).** `sitl/sitl-akis.parm`, `baslat.ps1 -Akis`, `tools/akis_olc.py`.
SITL'de sanal pilotla 10 m'ye kalkış: akış mesajı geliyor (kalite sabit 51), lidar 10,66 m
irtifada 8,46 m okuyor, GPS açıkken EKF ile gerçek konum farkı en çok 0,06 m. Lua betik desteği
bu sürümde var (`SCR_ENABLE` mevcut, kapalı).
**Açık noktalar:** (1) lidar okuması irtifadan ~2,2 m kısa (zemin yüksekliği mi, ölçek mi,
araştırılacak); (2) `RNGFND1_MAX 7` iken 8,46 m okunuyor; (3) tarama irtifası 10 m, lidar menzilinin
sınırında ya da dışında olabilir: GPS'siz taramada akış ölçeği için irtifa düşürmek gerekebilir.

## Kabul ölçütü (CLAUDE.md)

SITL'de GPS kapatılınca helikopter konum tutuyor ve güvenle iniyor; sapma ölçülüp raporlanıyor.

## Fikir

Helikopterde MTF-01P var: aşağı bakan optik akış (yere göre hız) ve lidar (yere uzaklık).
ArduPilot'un konum tahmincisi (EKF3) GPS yerine bunları kullanabilir. Simülatörde ikisi de taklit
edilir (`SIM_FLOW_ENABLE`, `FLOW_TYPE 10`, `RNGFND1_TYPE 100`); GPS `SIM_GPS1_ENABLE 0` ile kesilir.
Gerçek konum, simülatörün kendi "doğru konum" mesajından (`SIMSTATE`) okunur; sapma bununla ölçülür.

Bu sürümde var olduğu simülatörde doğrulanan ayarlar (07.12): `SIM_FLOW_ENABLE`, `FLOW_TYPE`,
`RNGFND1_TYPE`, `RNGFND1_MAX` (metre), `SIM_GPS1_ENABLE`, `EK3_SRC1_*`, `EK3_SRC2_*`,
`EK3_SRC_OPTIONS`, `FS_EKF_ACTION` (bizde 1 = LAND), `EK3_FLOW_DELAY`.

## Önemli sınır

Optik akış **konum değil hız** ölçer. GPS kesilince konum hatası zamanla birikir; ne kadar
biriktiği bu aşamada ölçülecek. Akış ayrıca zemin dokusuna ve ışığa bağlıdır, lidarın menzili
sınırlıdır; simülatördeki zemin bunları göstermez. Gerçek MTF-01P ayarları (`FLOW_TYPE`,
`RNGFND1_TYPE`, menzil) sensör belgesinden ayrıca doğrulanacak.

## Adımlar (her adımda dur, göster, onay al)

| # | İş | Nasıl denenir |
| --- | --- | --- |
| 1 | `sitl/sitl-akis.parm`: simülasyon akış ve lidar sensörü, EKF ikinci kaynak seti (akış + lidar/baro) | SITL'de akış ve mesafe mesajları geliyor; GPS açıkken iki kaynak tutarlı |
| 2 | Lua betiği (GPS bozulunca akışa, düzelince GPS'e geçiş) | SITL: LOITER'da bekleyen ve düz uçan helikopterde GPS kesilir; sapma zamana ve yola göre ölçülür |
| 3 | Görev yazılımı: GPS kaybında taramaya akışla devam eder (konum hazır denetimi akış kaynağını da kabul eder), GPS'siz süre sınırı dolunca LAND; birim testleri | Sahte telemetriyle testler |
| 4 | SITL testleri (`pytest -m sitl`): bekleme sapması ve tarama sırasında GPS kaybı | Birkaç koşu, sapma tablosu |
| 5 | README, gerçek karta aktarılacak ayarların listesi (doğrulanmamış olanlar işaretli) | |

## Kullanıcı kararları (07.12.2026)

1. **Kaynak geçişi: uçuş kartında Lua betiği.** GPS bozulunca kart kendisi akış + lidar kaynağına
   geçer, GPS düzelince geri döner; yer bağlantısı kopsa da çalışır. CLAUDE.md bölüm 3b'deki Lua
   kuralları geçerli: önce yalnız SITL, ihtiyaç ve testlerle kanıtlanır; özel fail-safe inişi
   yapmaz, servo/motor çıkışı yok.
2. **GPS kesilince görev otonom devam eder.** Claude'un belirttiği bedel: akış hız ölçer, konum
   hatası uçulan yolla birikir; alan kayık taranabilir, uçuş sınırı da kayık konuma göre çalışır.
   Önlem: ArduPilot EKF failsafe'i (LAND) kalır; ayrıca ayarlanabilir "GPS'siz en fazla süre"
   (dolunca LAND), varsayılanı adım 2'deki sapma ölçümüne göre önerilecek, kullanıcı kapatabilir.

## Adım 2 sonuçları (07.12.2026, yalnız simülatörde)

`lua/kaynak_gecisi.lua` (GPS 1 sn kötü -> kaynak seti 2 akış; GPS 10 sn iyi -> set 1 GPS; GPS hiç
iyi olmadan geçmez; yalnız kaynak seçer ve mesaj yazar). SITL testleri `tests/sitl/test_gpssiz.py`
(`flow_pilot`: `sitl-akis.parm` + betik), ölçüm `tools/akis_olc.py` (5762, SIMSTATE ile).

| Test | İrtifa | Sonuç |
| --- | --- | --- |
| S20 GPS kesik, 60 sn LOITER | 5 m | Geçti: akışa geçiş 1,5 sn, sapma en çok 0,45 m (son 0,38), GPS'e dönüş 10,6 sn |
| S20 GPS kesik, LOITER | 10 m | EKF failsafe indirdi (iniş öncesi en çok 0,72 m) |
| S21 GPS kesik, 20 m kare | 5 m | Geçti: sapma en çok 3,19 m (son 0,3) |
| S21 GPS kesik, kare | 10 m | Kare sırasında EKF failsafe indirdi |

**Bulgu:** 10 m'de lidar (SITL `RNGFND1_MAX 7`) yeri göremiyor; GPS'siz tahmin güvenilmez olup
ArduPilot iniyor. GPS kesilince otonom devam (karar 2) 10 m taramayla olmuyor. Gerçek MTF-01P:
satıcılara göre lidar 12 m (loş), güçlü güneşte 8 m (%90 yansıtıcı); çim/toprakta daha az.
Resmî belgeden doğrulanmadı.

## Kaldığımız yer (07.12.2026)

**Kullanıcı kararı bekleniyor:** GPS kesilince (1) 5-6 m'ye alçalıp kalan alanı sıkı şeritlerle
yeniden planlayıp devam, (2) taramayı baştan 6-7 m'de yapma, (3) 5-6 m'ye alçalıp iniş. Claude
istenirse kullanıcının alanında 10 m ve 6 m taramanın süre/şerit karşılaştırmasını çıkaracak.
Sonra adım 3 (görev yazılımı) ve adım 4-5. Aşama 7 değişiklikleri **commit edilmedi**:
`sitl/sitl-akis.parm`, `sitl/baslat.ps1` (-Akis), `lua/kaynak_gecisi.lua`, `tools/akis_olc.py`,
`tests/test_akis_olc.py`, `tests/sitl/conftest.py` (flow_pilot), `tests/sitl/test_gpssiz.py`,
bu dosya.

## Karar (08.12.2026)

**Kullanıcı 1. seçeneği seçti:** normalde 10 m'de tarar; GPS kesilip Lua betiği akışa geçince görev
yazılımı **kendisi** 6 m'ye alçalır, **taranmamış kalan alanı** 6 m görüş genişliğiyle yeniden
planlayıp taramaya devam eder. GPS dönünce taramayı sürdürür. Karşılaştırma (kullanıcının alanı,
3 m/sn): 10 m'de 8 şerit, ~6 dk; tamamı 6 m'de ~19 şerit, ~11 dk.
Kullanıcı "yapay zekâ gibi kendi karar versin" istedi: karar operatörsüz ve otomatik, ama kural
tabanlı (öngörülebilir, sınanabilir); yapay zekâ görüntü işlemede. Adım 3'e eklenecek kurallar:
lidar yeri görüyor mu, kalan batarya kalan alana yetiyor mu (yetmiyorsa in), GPS'siz süre sınırı.
Batarya tüketimi gerçekte bilinmiyor; simülatördeki model bizim helikopterimiz değil.

## Adım 3-4 sonuçları (08.12.2026, yalnız simülatörde)

**Tarama verimi (kullanıcı kararı: yumuşak dönüş + hız):** `mission.scan_speed_m_s` (rota hızı,
yalnız tarama şeritleri) ve `scan_arrival_radius_m` 1 -> 3 m (uca 3 m kala dönüş). Kullanıcının
alanında (aynı simülatör): 3 m/sn + 1 m: havada 326 sn, 3437 mAh; 4,5 m/sn: 236 sn, 2697 mAh ama
dönüşlerde gerçek hız 5,48 m/sn (2 sn ortalama; sınır 5) -> **4,0 m/sn**: 256 sn (-%21),
2868 mAh (-%17), kapsama %100, taşma en çok 0,87 m (önceki 0,58), en yüksek hız 5,0 (sınırda).
mAh simülatörün varsayılan helikopter modelinden; bizim 400 g'lık helikopterimiz değil.

**GPS kaybında kendi kararı:** `gps_loss.py` (kural tabanlı), `scan_replan.py`,
`planner.plan_remaining`, `Mission.replace_route/land/target_index`, `Route.return_altitude_m`,
güvenlik kapısında havada göreli konum (`Snapshot.relative_navigation_ready`, kullanıcı onayı
08.12; kalkış ve ön kontrol yine 3B GPS ister). SITL'de EKF bayrakları: GPS'li 895, akışla 367
(mutlak yatay konum düşer).

SITL S22 (kullanıcının alanı, taramaya girdikten 40 sn sonra GPS kesildi), sırayla bulunan hatalar:
1. Yeni rotanın uzak ilk noktasına 10 m'de alçalarak uçuldu: lidar menzil dışı, 9 sn'de EKF
   failsafe. Düzeltme: önce bulunulan yerde dikey alçalış.
2. 180 sn sınırı tarama bitmeden indirdi (sapma 1,9 m'de kaldı) -> `max_s` 420 sn.
3. Tarama bitti ama eve 10 m'de dönülürken EKF failsafe. Düzeltme: GPS'siz eve dönüş de 6 m'de.
Sonuç: GPS kesik 414 sn; 6 m'ye inildi, kalan 16 şerit tarandı, 6 m'de eve dönüldü, görev kendi
inişini yaptı, program başarıyla çıktı; sapma en çok 2,8 m, inişte 2,3 m. İnişin son
saniyelerinde (yere birkaç cm kala) "EKF Failsafe" iletisi geldi; helikopter zaten iniyordu.

**Sınırlar:** simülasyondaki akış ve zemin idealdir (gerçek dokusuz zeminde, güneşte, tozda akış
bozulur); gerçek sapma daha büyük olacak. Kamera görüşünün irtifayla orantılı küçüldüğü ve 10 m'de
10 m gördüğü varsayımdır. MTF-01P'nin gerçek menzili ve ayarları doğrulanmadı.

6 m doğrulaması (08.12): S20 60 sn GPS'siz bekleme sapma en çok 0,34 m; S21 20 m kare (131 m yol)
en çok 3,31 m, son 0,69 m; ikisinde de EKF failsafe yok. S22 son koşu: görev başarıyla bitti,
GPS'siz 414 sn, sapma en çok 2,3 m, inişte 1,4 m.

## Kenar taşması ve hız denemesi (08.12.2026, yalnız simülatörde)

Ölçüm `tools/kapsama.py` ile simülatörün gerçek izinden: kapsama = alanın görülen yüzdesi (görüş
genişliği irtifaya eşit varsayılır), taşma = alana ilk girişten son çıkışa kadar sınırın en çok ne
kadar dışına çıkıldığı. S22 artık bu iki değeri `logs/sitl-sonuclari.jsonl`'a yazar.

| GPS'siz hız | Kapsama | Taşma | En büyük sapma | Sonuç |
| --- | --- | --- | --- | --- |
| 4,0 m/sn | %100 | 1,76 m | 1,84 m | görev bitti, eve dönüldü |
| 3,0 m/sn | %100 | 1,63 m | 1,71 m | 420 sn sınırı doldu, alanda inildi |
| 3,8 m/sn | %100 | 2,64 m | 2,94 m | görev bitti, eve dönüldü |

Sonuç: taşmayı hız değil, optik akışın biriken konum hatası belirliyor (taşma her koşuda sapmaya
yakın; aynı ayarla koşudan koşuya 1,8-3,8 m değişiyor). Yavaşlamak taşmayı belirgin azaltmadı ve
kalan alanı süre sınırına sığdırmadı. `gps_loss.speed_m_s` ayarı kaldı, varsayılanı tarama
hızıyla aynı (3,8). Ayrıca normal tarama hızı 4,0'dan 3,8'e indi: bütün simülatör testlerinde 4,0'da
dönüşte 5,04 m/sn görüldü (sınır 5); 3,8'de en çok 4,47 m/sn.
