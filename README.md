# SUYLA otonom uçuş

SUYLA mikro helikopterinin görev yazılımı. Uçuş kontrolünü (dengeleme, rotor, servolar, failsafe)
ArduPilot Heli yapar; bu depo onun üstünde çalışan görev katmanıdır. Kurallar ve plan:
[CLAUDE.md](CLAUDE.md).

> Her şey simülatörde (ArduPilot SITL) geliştiriliyor. Gerçek helikopterde hiçbir şey denenmedi.

## Kurulum (Windows)

```powershell
cd otonom-ucus
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -e ".[dev]"
.\sitl\indir.ps1            # simülatörü resmî sunucudan indirir, SHA-256 ile doğrular
```

Norton gibi HTTPS tarayan bir antivirüs varsa eski pip (24.0) `CERTIFICATE_VERIFY_FAILED` verir.
Yeni pip Windows sertifika deposunu kullandığı için önce pip'i güncellemek yeter; bu da hata
verirse çalışan başka bir ortamdaki yeni pip ile güncelleyin:
`<başka-ortam>\python.exe -m pip --python <tam-yol>\.venv\Scripts\python.exe install --upgrade pip`.
Sertifika doğrulamasını kapatmayın.

Yer istasyonu olarak [Mission Planner](https://ardupilot.org/planner/) kullanılır.

## Simülatör

```powershell
.\sitl\baslat.ps1           # bu terminalde çalışır, Ctrl+C ile durur (diğer komutlar 2. terminalden)
.\sitl\baslat.ps1 -Yeni     # simüle edilen kartın ayarlarını sıfırlayarak
```

- **5760'a bağlanan program çıkınca simülatör kapanır** (SITL davranışı).
- Simülatör ilk bağlantıyı **TCP 127.0.0.1:5760**'ta bekler; diğer portları (5762, 5763) ondan
  sonra açar.
- Mission Planner ile izlemek için: sanal kumanda 5760'a bağlıyken Mission Planner'da sağ üstte
  TCP, adres 127.0.0.1, port **5762**.
- GPS'in oturması yaklaşık 40-60 sn sürer; o zamana kadar arm edilemez ("Need Position Estimate").

## Sanal kumanda (Aşama 1)

Simülatöre kumanda bağlı olmadığı için helikopteri [tools/sanal_kumanda.py](tools/sanal_kumanda.py)
uçurur. Gerçek pilotun yapacaklarını taklit eder:

1. Gaz altta, yaw sağda tutarak **stick ile arm** (ArduPilot ön kontroller geçene kadar dener).
2. Kumandadaki **motor interlock** anahtarını (8. kanal) açar; rotor 10 sn'de hızlanır.
3. (Arm'dan önce GPS ve konum tahmininin hazır olmasını bekler.) LOITER modunda gaz stick'ini kaldırarak istenen irtifaya çıkar, gazı ortaya alıp bekler.
4. LAND moduna geçer; yere inince interlock kapatılır ve stick ile disarm edilir.

```powershell
.\sitl\baslat.ps1
.\.venv\Scripts\python.exe tools\sanal_kumanda.py                         # 10 m, 20 sn, 1 uçuş
.\.venv\Scripts\python.exe tools\sanal_kumanda.py --irtifa 15 --bekle 30 --tekrar 10
.\.venv\Scripts\python.exe tools\sanal_kumanda.py --kare 50 --bekle 5      # 50 m kenarlı kare
```

`--kare` ile helikopter beklemeden sonra burnunun baktığı yöne göre ileri, sağa, geri ve sola gider
(roll/pitch stickiyle, LOITER modunda); bir kenar 90 sn'de bitmezse uçuş başarısız sayılıp inilir.
Bu bir gösteri aracıdır; otonom görev değildir.

Güvenlik: araç yalnızca `tcp:127.0.0.1:<port>` adresine bağlanır ve bağlandığı aracın simülatör
olduğunu `SIM_SPEEDUP` parametresiyle denetler; değilse parametre sorgusu dışında hiçbir şey
göndermeden `2` koduyla çıkar. Görev yazılımı bu aracı kullanmaz.

Çıkış kodları: `0` bütün uçuşlar başarılı, `1` en az bir uçuş başarısız (araç inmeye çalışır), `2`
bağlantı ya da güvenlik reddi.

## Görev yazılımı (Aşama 2: yalnızca okur)

Araca bağlanır ve durumunu saniyede bir yazar. Uçuş komutu **göndermez**: gönderdiği yalnızca
heartbeat ve telemetri isteğidir.

```powershell
# 1. terminal: simülatör
.\sitl\baslat.ps1
# 2. terminal: tek başına izleme (5760)
.\.venv\Scripts\python.exe -m suyla_autonomy
# sanal kumanda uçururken izlemek için: kumanda 5760'ta, izleyici birkaç saniye sonra 5762'de
.\.venv\Scripts\python.exe -m suyla_autonomy --adres tcp:127.0.0.1:5762
```

Örnek satır:

```text
bağlı | LOITER ARMED | havada | irtifa 8.7 m | konum -35.363261, 149.165230 | batarya 12.18 V 30.0 A | GPS 3B (10 uydu) | konum HAZIR
```

- **konum HAZIR:** taze 3B GPS var ve ArduPilot'un konum tahmini (EKF) mutlak konumu kullanıyor.
  Simülatörde açılıştan yaklaşık 40 sn sonra olur. Konumlu uçuş ancak bundan sonra anlamlıdır.
- `-`: bilgi yok ya da `telemetry.stale_after_s` (2 sn) süresinden eski.
- `heartbeat_timeout_s` (3 sn) heartbeat gelmezse bağlantı kapatılır ve yeniden denenir; bütün bilgi
  silinir. Çıkış: `Ctrl+C` ya da `--saniye`. Kodlar: `0` en az bir kez bağlanıldı, `1` hiç
  bağlanılamadı, `2` ayar hatası.
- Ayarlar [config.yaml](config.yaml) içindedir. Adres yalnızca `tcp:127.0.0.1:<port>` olabilir.

Nasıl çalışır: [link.py](src/suyla_autonomy/link.py) bağlantıyı yürütür (her adımda engellemeden
çalışır); [vehicle.py](src/suyla_autonomy/vehicle.py) mesajları alıp her bilginin yaşını tutar;
[__main__.py](src/suyla_autonomy/__main__.py) ikisini birleştirip yazar.

Denendi (30.11.2026, simülatör): sanal kumanda uçururken bütün uçuş izlendi; "konum hazır",
ArduPilot'un "is using GPS" mesajından 0,2 sn sonra geldi; simülatör kapatılıp açılınca kopma
algılandı ve yeniden bağlanıldı. Gerçek uçuş kartı ve WiFi-Link ile denenmedi.

## Aşama 3: Güvenlik katmanı (tamamlandı, yalnız simülatörde)

Simülatörde denendi (sonuçlar `logs\sitl-sonuclari.jsonl` dosyasında):

| Durum | Sonuç | Test |
| --- | --- | --- |
| Kumanda kaybı (havada) | 1,0-1,1 sn'de LAND; yerde 1,1 sn'de disarm; RTL yok | S1-S3 |
| Görev yazılımı kaybı | öldürülünce 4,3 sn, kapanınca 4,4 sn'de LAND | S4-S6 |
| Düşük / kritik batarya | ~10 sn'de LAND (`BATT_LOW_TIMER`); 7,4 V altında arm reddi | S7, S7b, S8 |
| Uçuş sınırı | LOITER'da tavan (28,1 m) ve yarıçap (78,1 m) aşılmadan durduruluyor; engellemesiz modda tavan aşımı LAND | S9, S9b, S10 |
| Gaz kesme (interlock) | havada kapatılınca motor kesiliyor | S12 |

Sınanmayanlar: yatay sınırın aşım eylemi, gerçek alıcı/telemetri/batarya davranışı, gerçek
anahtar ve rotor. Simülatör sonucu gerçek helikopter için kanıt değildir.

Şu ana kadar yapılanlar: ayarlar, komut izin listesi, güvenlik kapısı ve ayar denetimi. Plan ve
ayrıntılı bulgular: [docs/asama-3-plani.md](docs/asama-3-plani.md).

```powershell
.\sitl\baslat.ps1 -Yeni              # 1. terminal: güvenlik ayarları ve 2S batarya varsayılandır
.\.venv\Scripts\python.exe -m suyla_autonomy     # "Güvenlik ayarları doğrulandı" yazmalı
```

- [sitl/suyla-guvenlik.parm](sitl/suyla-guvenlik.parm): simülatör ve gerçek kart için tek ayar
  kaynağı (arıza durumlarının hepsi iniş). Program her bağlantıda araçtaki değerleri bununla
  karşılaştırır; uyumsuzsa `ERROR` yazar. `SERIAL8_PROTOCOL` (kartın Bluetooth portu) simülatörde
  yoktur; gerçek kartta ayrıca denetlenmelidir.
- [commands.py](src/suyla_autonomy/commands.py): gönderilebilecek komutların tek listesi (GUIDED,
  LOITER, RTL, LAND modu; kalkış; hız; konum hedefi). Motor, servo, arm/disarm, RC override ve ayar
  yazma yoktur.
- [safety.py](src/suyla_autonomy/safety.py): komutların tek çıkış kapısı. Bilgi eskiyse, araç arm
  edilmemişse ya da sınırlar aşılıyorsa reddeder; pilot (ya da ArduPilot'un failsafe'i) modu
  değiştirirse **kilitlenir** ve yalnız araç yerde ve disarm iken açılır. Arm edilmiş araca
  bağlanınca "yerde/havada" bilgisini 3 sn bekler (o sürede komut göndermez); bilgi gelmezse ya da
  araç havadaysa kilitlenir. Komutu yalnız Aşama 4'teki görev (`--gorev`) üretir.
- Görev yazılımı artık sistem kimliği **245** ile bağlanır (255 yer istasyonlarınındır).
- Sanal kumanda simülatörün kumanda alıcısı girişinden (UDP) sürer; güvenlik ayarlarıyla birlikte
  çalışır. `baslat.ps1 -Guvenliksiz` yalnız karşılaştırma içindir.
- Gaz kesme (hakem komutu) kumandadaki **motor interlock** anahtarıdır; ArduPilot helikopterde ayrı
  bir acil durdurma anahtarı bununla birlikte kullanılamaz.

**Simülatör testleri** (her test temiz bir simülatör açar; hepsi yarım saatten uzun sürer; açık
simülatör olmamalı, 5760 portu boş olmalı):

```powershell
.\.venv\Scripts\python.exe -m pytest -m sitl tests/sitl                          # hepsi
.\.venv\Scripts\python.exe -m pytest -m sitl tests/sitl/test_batarya.py          # yalnız batarya
```

Dosyalar: `test_kumanda_kaybi.py`, `test_yer_istasyonu_kaybi.py`, `test_batarya.py`,
`test_ucus_siniri.py`, `test_gaz_kesme.py`.

Ölçümler `logs\sitl-sonuclari.jsonl` dosyasına yazılır.

## Aşama 4: Temel otonom uçuş (tamamlandı, yalnız simülatörde)

Yazılım GUIDED'a geçer, kalkar, rotadaki noktaları gezer, kalkış noktasına döner ve LAND ile
iner. **Arm etmek ve rotoru çalıştırmak yalnız pilotun işidir**; yazılım bunları yapmaz.

```powershell
# 1. terminal: simülatör
.\sitl\baslat.ps1 -Yeni
# 2. terminal: sanal kumanda pilot olur: arm eder, rotoru çalıştırır, kumandayı sürdürür
.\.venv\Scripts\python.exe tools\sanal_kumanda.py --hazirla
# 3. terminal: "Rotor hazır" yazınca görevi başlatın (5762: ilk bağlantı 5760 pilotundur)
.\.venv\Scripts\python.exe -m suyla_autonomy --adres tcp:127.0.0.1:5762 --gorev kare
```

`--hazirla` yalnız arm eder ve rotoru çalıştırır, tırmanmaz; `Ctrl+C` ile araç iner. Mission
Planner ile izlemek için bağlantı 5763'tür (5760 pilot, 5762 görev yazılımı).

- **Rotalar** ([routes.py](src/suyla_autonomy/routes.py)): `tek-nokta` (30 m kuzey, 10 m), `dogu`
  (40 m doğu, 15 m), `kare` (25 m kenarlı, 3 köşe, 10 m), `ucgen` (2 köşe, 12 m), `merdiven`
  (irtifası 8-14-20-12 m). Her rota kalkış noktasına dönüşle biter.
- **Görev ne zaman başlar:** pilot arm etmiş, araç yerde, konum hazır, batarya yeterli, güvenlik
  ayarları araçta doğrulanmış ve bunlar **3 sn kesintisiz** sürmüş olmalı. Başlamazsa nedeni
  günlüğe yazılır ("Görev başlamıyor: ...").
- **Rotor devri okunmaz:** yazılımı rotor tam devire çıkınca başlatmak operatörün işidir.
- **Görev bitince program çıkmaz:** çıkarsa heartbeat kesilir ve 5 sn sonra yer istasyonu
  failsafe'i LAND yapar. Çıkmak için `Ctrl+C`; görev sürerken ilk `Ctrl+C` görevi iptal eder
  (LOITER'a geçer), ikincisi çıkar. `--bitince-cik` görev bitince çıkar (otomatik testler için).
- **Çıkış kodları:** 0 başarılı, 1 hiç bağlanılamadı, 2 ayar/rota hatası, 3 görev başarısız.
- **Başlamadan plan denetimi:** rota irtifaları güvenlik tavanının altında, noktalar geofence
  yarıçapından en az 5 m içeride olmalı; yoksa program başlamaz.
- Süreler, toleranslar ve iptal modu [config.yaml](config.yaml) içindeki `mission:` bölümündedir.

**Güvenlik davranışları** (hepsi simülatörde sınandı):

| Durum | Sonuç |
| --- | --- |
| Pilot uçuşta modu değiştirir | yazılım durur, komut göndermez, modu geri almaz; uçak LOITER'da kaldı (kayma 1,1 m) |
| Görev sırasında kumanda kaybı | LAND 1,0 sn'de başladı; yazılım karışmadı; RTL yok |
| Adım zamanında bitmez / kapı komutu 10 sn reddeder | LAND istenir |
| GUIDED'a geçilemez | görev başarısız bitirir, inmeye çalışmaz |

**10 koşu** (5 rota × 2, her biri temiz simülatör, `logs\sitl-sonuclari.jsonl`): 10/10 müdahalesiz
başarılı; süreler 72-99 sn, varış hatası yaklaşık 0,5-1 m, irtifa hatası 0,5 m altında, yalnız
GUIDED, LOITER ve LAND modları görüldü. Aynı rotanın iki koşusu neredeyse aynı çıktı.
Çalıştırma: `.\.venv\Scripts\python.exe -m pytest -m sitl tests/sitl/test_gorev.py` (yaklaşık 30 dk).

Sınırlar: simülatördeki helikopter bizimki değildir (süre ve hata gerçeğe taşınmaz); gerçek GPS
hatası ve rüzgâr yok; rotor devri okunmuyor; hiçbir şey gerçek kartla denenmedi.

### Gösteri şekli: C, kalp, S

`--gorev c-kalp-s` haritada batıdan doğuya C, kalp ve S çizer (10 m irtifa, noktalarda bekleme
yok). Aşama 4 kabul rotalarından ayrıdır ([routes.py](src/suyla_autonomy/routes.py),
`SHAPE_ROUTES`). Mission Planner'da iz silinirse `Config → Planner` altındaki iz uzunluğunu
artırın.

## Aşama 5: Alan tarama (tamamlandı, yalnız simülatörde)

Görev dosyası, planlayıcı, uçmadan önizleme, `--tarama` ve Mission Planner çokgeni tamam. Haritadan
çizilen alan 04.12.2026'da simülatörde bir kez uçuruldu (`gorevler\alanim.yaml`, 3473 m²): müdahalesiz
indi (361 sn, havada 345 sn), alanın %100'ü görüldü (10 m görüş genişliği **varsayımıyla**), taramada
alan dışına en çok 0,58 m taşıldı, kalkıştan en uzak 70,1 m, hız ortanca 3,0 / en çok 3,8 m/sn.
Batarya yeterliliği **ölçülmedi:** simülatör gerilimi gerçek boşalmayı göstermiyor; simülatörün akım
modeli havada 2891 mAh saydı (planlanan hücreler 3000 mAh).

**Alanı haritada çizmek:** Mission Planner > PLAN > sağ tık > Draw Polygon > Add Polygon Point, sonra
Save Polygon (`gorevler\alanim.poly`). [gorevler/alanim.yaml](gorevler/alanim.yaml) bu dosyayı
`cokgen:` ile gösterir. Metreye çevirme görev başlarken **gerçek kalkış noktasına** göre yapılır;
alan sınırları aşıyorsa hiçbir komut gönderilmeden görev biter. Önizlemede kalkış noktası verilir:
`... preview gorevler\alanim.yaml --kalkis=-35.363261,149.165230`

Simülatör ölçümü (04.12, örnek alan, 10 m görüş **varsayımı**): alanın %100'ü görüldü, alan dışına
taşma en çok 0,58 m, tarama bölümü 143 sn. Hız (`tests/sitl/test_hiz.py`): istenen 3 m/sn, sürekli
3,0, en yüksek 3,9. Önceki sürümde hız komutu ilk hedeften önce gönderildiği için etkisiz kalıyor,
araç 11 m/sn'ye çıkıyordu; artık hedeften sonra gönderiliyor ve `WP_SPD 3` ayarı da yüklü.

Görev dosyasındaki `sapma_payi_m` (1,5 m): araç yoldan bu kadar sapsa da alan görülsün diye
planlanır.

```powershell
.\.venv\Scripts\python.exe -m suyla_autonomy.preview gorevler\ornek-alan.yaml
```

Uçuş (simülatör ve pilot hazırken, Aşama 4 komutlarındaki 3. terminalde):

```powershell
.\.venv\Scripts\python.exe -m suyla_autonomy --adres tcp:127.0.0.1:5762 --tarama gorevler\ornek-alan.yaml
```

Tarama noktalarına varış yarıçapı `mission.scan_arrival_radius_m` (1 m) değeridir.

Resim `logs\ornek-alan-onizleme.svg` dosyasına yazılır (tarayıcıda açılır).

- [gorevler/ornek-alan.yaml](gorevler/ornek-alan.yaml): köşeler kalkışa göre `[kuzey, doğu]`
  metre; yalnız dışbükey alan.
- [planner.py](src/suyla_autonomy/planner.py): eşit aralıklı gidiş-geliş şeritleri; kenar şeride
  eğikse sonda çevre turu.
- Kapsama, helikopterin yerde çapı `gorus_genisligi_m` olan bir daire gördüğü **varsayımına**
  dayanır. Süre tahmini simülatör koşularından gelir.

## Aşama 6: Görüntü işlemeyle birleşme (yalnız simülatörde)

`--tarama` görevinde görev yazılımı görüntü işlemenin mesajlarını da dinler (`127.0.0.1:5006`,
şema: görüntü işleme deposundaki `docs/protocol.md`). Aranan nesne bulununca **helikopter
durmaz** (batarya için), tespit terminalde sorulur ve soru gelince terminal bip sesi çıkarır:

```
TESPİT 1: person %90, kalkıştan 16 m kuzey, 9 m doğu, irtifa 10 m
    t = geri dön ve orada dur   d = gördüm, devam   y = yanlış alarm   i = görevi iptal et
```

| Tuş | Ne olur |
| --- | --- |
| `t` | Tespit anındaki noktaya, tarama irtifasında döner ve bekler (en çok `mission.inspect_timeout_s`, 120 sn). Sonra `d` ile ya da süre dolunca önce ayrıldığı noktaya, oradan aynı şeride döner |
| `d` | Durmaz. Yer 10 m hatırlanır, yakınındaki yeni takipler sorulmaz |
| `y` | Durmaz. Yer yalnız 3 m hatırlanır (yakındaki gerçek bir insan gizlenmesin) |
| `i` | Görev iptali (Ctrl+C ile aynı) |

Görüntü işleme her uçuşta açık olmalı; depodaki ayarı (`sender.extra_targets`) 5006'ya da yollar:

```powershell
# görüntü işleme deposunda
.\.venv\Scripts\python.exe -m suyla_vision
# bu depoda (simülatör ve pilot hazırken)
.\.venv\Scripts\python.exe -m suyla_autonomy --adres tcp:127.0.0.1:5762 --tarama gorevler\alanim.yaml --gunluk logs\gorev.log
```

- **Ne sorulur:** görev dosyasındaki `aranan` sınıfları (varsayılan `[person]`; araç aramak için
  `[car, truck]`). Kuş, drone ve aranmayan her şey soru üretmez; görüntü işleme yine hepsini bulur.
  Güven en az 0,5, aynı takip en az 5 karede görülmüş olmalı (`vision` bölümü).
- **Ne yok sayılır:** şemaya uymayan, 1 sn'den eski, durumu `ok` olmayan, başka oturumdan gelen ya
  da sırası geride kalan mesaj; yok sayılanlar nedenleriyle günlüğe yazılır.
- **Sınırlar:** iki soru arasında en az 5 sn; görev başına 30 soru, sonrası yalnız kaydedilir;
  60 sn cevaplanmayan soru "cevapsız" geçer (`operator` bölümü). Helikopter tespit noktasındayken
  yeni soru gösterilmez ve yeni tespit sorulmaz.
- **Kayıt:** `logs\tespitler-<tarih-saat>.jsonl`, her tespit bir satır: sonuç, zamanlar, sınıf,
  güven, kutu, helikopterin enlem, boylam ve irtifası. Nesnenin yerdeki konumu **hesaplanmaz**
  (kamera açıları bilinmiyor); helikopterin yönü de kayıtta yok.
- Yeni MAVLink komutu yok: dönüş, beyaz listedeki GUIDED konum hedefiyle yapılır. Pilot mod
  değiştirirse yazılım susar.

**Görüntü işleme olmadan deneme:** [tools/sahte_tespit.py](tools/sahte_tespit.py) (yalnız
simülasyon) belirli anlarda sahte insan, ayrıca bayat, donmuş ve başka oturumdan mesaj gönderir;
`--kayit` ile kaydedilmiş gerçek görüntü işleme mesajlarını yeniden oynatır.

```powershell
.\.venv\Scripts\python.exe tools\sahte_tespit.py --insan 70 --bayat 110 --donmus 125 --baska-oturum 140 --insan 165
```

Simülatör sonuçları (05.12.2026, `gorevler\alanim.yaml`): [docs/asama-6-plani.md](docs/asama-6-plani.md).

### Canlı uçtan uca deneme (yalnız simülasyon)

Simülatördeki helikopter tararken Gazebo kamerası her an onun konumundan aşağı bakar; görüntü
işleme bu canlı görüntüyü işler, görev yazılımı tespitleri sorar. Köprü:
[tools/canli_kamera.py](tools/canli_kamera.py) simülatörden konumu yalnız okur (`127.0.0.1:5763`,
yalnız simülatör), kameranın gördüğünü `http://127.0.0.1:8090/kamera.mjpg` adresinden yayınlar
(en çok 30 kare/sn). Bu sırada Mission Planner 5763'e bağlanamaz.

```powershell
.\sitl\baslat.ps1                                              # 1. terminal
.\.venv\Scripts\python.exe tools\sanal_kumanda.py --hazirla    # 2. terminal: pilot
.\.venv\Scripts\python.exe tools\canli_kamera.py               # 3. terminal: "İlk kare yayında"yı bekle
# 4. terminal, görüntü işleme deposunda:
.\.venv\Scripts\python.exe -m suyla_vision --stream http://127.0.0.1:8090/kamera.mjpg
# 5. terminal:
.\.venv\Scripts\python.exe -m suyla_autonomy --adres tcp:127.0.0.1:5762 --tarama gorevler\alanim.yaml
```

Sonuç (07.12.2026, bir uçuş): Gazebo sahnesindeki 8 insanın **8'i** soruldu, 2 soru büyük olasılıkla
yanlış (güven %62 ve %53; en yakın insan 9,6 ve 15 m uzakta). Görev müdahalesiz bitti (360 sn).
Uçuş boyunca görüntü işlemenin durumu `ok` kaldı. Sahne sentetiktir (iki insan modeli, düz zemin,
parazit yok); gerçek başarıyı göstermez.

## Aşama 7: GPS'siz uçuş (yalnız simülatörde)

Helikopterde aşağı bakan optik akış + lidar (MTF-01P) var. GPS bozulunca **kart üstündeki Lua
betiği** ([lua/kaynak_gecisi.lua](lua/kaynak_gecisi.lua)) konum kaynağını 1 sn içinde akışa,
GPS 10 sn iyi kalınca geri GPS'e geçirir; yer bağlantısı kopsa da çalışır. Betik yalnız kaynak
seçer ve mesaj yazar; servo, motor, mod ya da iniş kararı yoktur.

Taramada GPS kesilirse görev yazılımı **kendisi karar verir** ([gps_loss.py](src/suyla_autonomy/gps_loss.py)):
bulunduğu yerde `gps_loss.altitude_m`'ye (6 m, lidar menzili) iner, **kalan alanı** görüş genişliği
irtifayla küçülterek sık şeritlerle yeniden planlar ([planner.py](src/suyla_autonomy/planner.py)
`plan_remaining`), tarar ve eve de 6 m'de dönüp iner. GPS'siz `gps_loss.max_s` (420 sn) dolarsa iner.
Güvenlik kapısı havada GPS yerine EKF'nin göreli konumunu kabul eder; kalkış yine 3B GPS ister.
ArduPilot'un EKF failsafe'i (LAND) her durumda geçerlidir.

```powershell
.\sitl\baslat.ps1 -Akis       # simülasyon akış sensörü, lidar ve Lua betiği (sitl-akis.parm)
.\.venv\Scripts\python.exe tools\akis_olc.py --saniye 120   # tahmin ile gerçek konum farkı
.\.venv\Scripts\python.exe -m pytest -m sitl tests\sitl\test_gpssiz.py
```

Simülatör sonuçları (08.12.2026): 5 m'de 60 sn GPS'siz bekleme 0,45 m sapma; 20 m kare 3,2 m;
**10 m'de lidar menzil dışı (`RNGFND1_MAX 7`), EKF failsafe iniyor.** Kullanıcının alanında
taramanın ortasında GPS kesildi: 6 m'ye inildi, kalan 16 şerit GPS'siz tarandı, eve dönülüp inildi
(414 sn GPS'siz, sapma en çok 2,8 m). Simülasyondaki akış ve zemin idealdir; gerçek sapma daha büyük
olur. Gerçek MTF-01P ayarları ve menzili (satıcıya göre güneşte ~8 m) doğrulanmadı.

Tarama hızı ve dönüş (pil, 08.12): şeritte 4,0 m/sn, uca 3 m kala dönüş (`mission.scan_speed_m_s`,
`scan_arrival_radius_m`). Kullanıcının alanında havada 326 -> 256 sn, simülatör akım modeliyle
3437 -> 2868 mAh, kapsama %100, taşma en çok 0,87 m. 4,5 m/sn denendi: dönüşlerde gerçek hız
5,48 m/sn'ye çıktı (sınır 5), bu yüzden 4,0; 4,0'da en yüksek 5,0 m/sn (sınırda).

## Kamera açısı hesabı

[tools/kamera_acisi.py](tools/kamera_acisi.py) lens, irtifa ve eğime göre bir insanın görüntüde kaç
piksel kaldığını ve yerde hangi şeridin görüldüğünü tablo olarak verir.

```powershell
.\.venv\Scripts\python.exe tools\kamera_acisi.py
.\.venv\Scripts\python.exe tools\kamera_acisi.py --irtifa 5 10 --min-piksel 10
```

Varsayımlar (165° görüş açısı, 16 piksel eşiği) **doğrulanmadı**; analog bulanıklık hesapta yoktur.

## Kontroller

```powershell
.\.venv\Scripts\python.exe -m ruff check src tools tests
.\.venv\Scripts\python.exe -m ruff format --check src tools tests
.\.venv\Scripts\python.exe -m mypy
.\.venv\Scripts\python.exe -m pytest
```

Testler simülatör istemez: `tests/test_sanal_kumanda.py` küçük bir sahte helikopter kullanır.

## Bilinen sınırlar

- Simülatördeki helikopter ArduPilot'un varsayılan modelidir, bizim helikopterimiz değildir.
- Bütün failsafe'ler iniş (LAND) olarak ayarlı (`sitl/suyla-guvenlik.parm`); eve dönüş (RTL)
  failsafe eylemi değildir. "Yarım gaz" ifadesinin LAND ile karşılanıp karşılanmadığı TÜBİTAK
  cevabına bağlıdır.
- Hız, gecikme ve bağlantı iyileştirmeleri yapılmadı; liste `CLAUDE.md` bölüm 8c'de.
- Başlangıç konumu ArduPilot'un test sahasıdır (Canberra); gerçek uçuş alanı belli olunca değişir.

## Sanal kamera (yalnız simülasyon)

Uçuş kaydından "kamera ne görürdü" videosu üretir; görüntü işleme bu videoyu olduğu gibi tarar.
Kurulum: `.\.venv\Scripts\python.exe -m pip install -e ".[dev,kamera]"`. Hava fotoğrafı Git'e
girmez (`sim-veri\`, kaynağı yanındaki `KAYNAK.txt`'de: OpenAerialMap "Farm Braz", Fernando
Ferreira, CC BY 4.0, 1,1 cm/piksel).

    .\.venv\Scripts\python.exe tools\sanal_kamera.py sitl\calisma\logs\00000003.BIN `
        --foto sim-veri\farm-braz\farm-braz.tif --piksel-m 0.011 --foto-kalkis 10800,20300 `
        --cikti logs\sanal-kamera\bos-arazi.mp4

Videonun yanındaki `.csv` her karede helikopterin konumunu, irtifasını ve yönünü verir.
**Varsayımlar (ölçülmedi):** kamera tam aşağı bakar, yatış/yunuslamadan etkilenmez, 10 m irtifada
10 m genişlik görür (640x480); mercek bozulması, analog parazit, titreşim ve bulanıklık yoktur.

İlk tur (04.12.2026, fotoğrafa hiçbir şey eklenmeden, 9793 kare): görüntü işleme 30 FPS'te
çalıştı ve 40 ayrı takip yayınladı. Gözle incelemede 3'ü doğru (aynı beyaz araba), 2'si belirsiz,
35'i yanlış alarm (13 "insan", 9 "drone", 9 "kuş", 4 "araba"). Yanlış alarmların güveni 0,85'e
kadar çıktı. İnsan bulma başarısı bu turda **ölçülmedi** (sahneye insan eklenmedi).

## Gazebo 3 boyutlu sahne (yalnız simülasyon)

Uçuşu mevcut simülatör yapar; Gazebo yalnız kamerayı aynı pozlara taşıyıp görüntü üretir
(WSL Ubuntu, Gazebo Jetty). Zemin düz hava fotoğrafıdır; yalnız eklenen insan ve araçlar üç
boyutludur (Gazebo Fuel, CC0; `sim-veri\gazebo-modeller`, Git dışı). Hedefler
`tools\gazebo_hedefler.yaml` içindedir.

    .\.venv\Scripts\python.exe tools\gazebo_sahne.py kur --foto sim-veri\farm-braz\farm-braz.tif `
        --piksel-m 0.011 --foto-kalkis 10800,20300
    .\.venv\Scripts\python.exe tools\gazebo_sahne.py video logs\sanal-kamera\bos-arazi.csv `
        --cikti logs\gazebo\hedefli.mp4 --yazilim
    .\.venv\Scripts\python.exe tools\tespit_puanla.py logs\gazebo\hedefli.csv <udp-iletileri.jsonl>

`--yazilim` işlemciyle çizer (9793 kare yaklaşık 11 dakika); ekran kartıyla uzun koşu denenmedi.
İlk sonuç (04.12.2026, uygulamadaki modeller): insan 8/8 hedef bulundu (görünen karelerin %96'sı),
araç 3/4 (%31), hedefle eşleşmeyen 58 takip. Sentetik hedeflerdir; gerçek başarı sayılmaz.
Ayrıntı: görüntü işleme `docs\ince-ayar-yanlis-alarm.md`.
