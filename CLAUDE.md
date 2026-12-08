# SUYLA: Otonom uçuş

Bu dosya SUYLA'nın **otonom uçuş** bölümünün bağlamı, kuralları ve planıdır. İletişim ve
dokümantasyon dili Türkçedir. Görüntü işleme bölümünün kuralları (`goruntu-isleme\...\CLAUDE.md`)
burada geçerli değildir.

## 1. Proje ve durum

SUYLA **sivil** bir mikro helikopterdir (tek rotorlu, ArduPilot Heli). Bu bölüm helikopterin görevi
kendi başına yürütmesini sağlayan yazılımdır: kalkış, rota, alan tarama, görüntü işlemeden gelen
tespitlere tepki, eve dönüş, iniş. GPS'li ve GPS'siz uçuş hedeflenir.

**Durum (08.12.2026):** Parçalar elde değil. Aşama 1-7 simülatörde tamamlandı: salt okunur görev
yazılımı, komut beyaz listesi, güvenlik ayarları ve failsafe testleri, GUIDED'da kalkış-rota-eve
dönüş-iniş, alan tarama, görüntü işlemeyle birleşme (`docs/asama-6-plani.md`), GPS'siz uçuş
(kart üstü Lua kaynak geçişi, GPS kaybında görevin kendi kararı; `docs/asama-7-plani.md`).
Bütün geliştirme simülasyonda (ArduPilot SITL) yapılır.
Simülasyonda geçen hiçbir şey gerçek uçuşta çalışıyor sayılmaz.

## 2. Mimari

```text
Görüntü işleme (UDP JSON, yalnızca bilgi)
        │
        ▼
Görev yazılımı (Python, bu bölüm)  ◄── operatör (onay, iptal)
        │  hedef konum / hız / izinli mod değişikliği (MAVLink)
        ▼
ArduPilot Heli: SITL, sonra MicoAir743 v2
        │  dengeleme, rotor, servo, failsafe, geofence
        ▼
Simüle helikopter → gerçek helikopter        ◄── pilot (TX12, her zaman üstün)
```

- **Uçuş kontrol yazılımı yazılmaz.** Dengeleme, rotor kontrolü, motor/servo çıkışı ve failsafe
  ArduPilot'ındır. Bu bölüm onun üstünde çalışan görev katmanıdır.
- Yer istasyonu olarak başlangıçta Mission Planner kullanılır. C# paneli sonraki iştir.
- Görev yazılımı önce yer bilgisayarında çalışır (MAVLink, WiFi-Link). Helikopterde ek bilgisayar
  yoktur; gerekirse ayrı karar.

## 3. Değişmez güvenlik kuralları

1. **Doğrudan çıkış yok.** Görev yazılımı motor, servo ya da rotor çıkışı vermez. Yasak MAVLink
   işleri: `RC_CHANNELS_OVERRIDE`, `MAV_CMD_DO_SET_SERVO`, `MAV_CMD_DO_MOTOR_TEST`,
   `MAV_CMD_DO_FLIGHTTERMINATION`, havada disarm, uçuşta parametre yazma, zorlamalı (force) arm.
   **Tek istisna, sanal kumanda (`tools/sanal_kumanda.py`, kullanıcı onayı 30.11.2026):** yalnızca
   simülatörde pilotun kumandasını taklit eder. Kumanda sinyalini simülatörün alıcı girişine (UDP,
   yalnız `127.0.0.1`) yollar (MAVLink RC override kullanmaz) ve testler için yalnız `SIM_`
   ayarlarını yazabilir. Yalnızca `127.0.0.1` adresine bağlanır ve bağlandığı aracın simülatör
   olduğunu (`SIM_` parametreleri) denetler; değilse hiçbir şey göndermeden çıkar. Görev yazılımı
   bu aracı kullanmaz ve içe aktarmaz.
2. **Beyaz liste.** Gönderilebilen komutlar kodda tek yerde, beyaz listeyle tanımlanır: konum/hız
   hedefi (`SET_POSITION_TARGET_*`, yalnızca GUIDED modda), kalkış, hız değişikliği, mod değişikliği
   (yalnızca GUIDED, LOITER, RTL, LAND). Listede olmayan komut gönderilmeden reddedilir ve loglanır.
   Liste ancak kullanıcı onayıyla genişler.
   **Okuma istekleri (kullanıcı onayı 30.11.2026):** uçuşu etkilemeyen iki gönderim: `HEARTBEAT` ve
   yalnızca listelenmiş telemetri mesajları için `MAV_CMD_SET_MESSAGE_INTERVAL`. Aşama 2'de görev
   yazılımının gönderebildiği **tek** şeyler bunlardır (`link.py`; testle denetlenir).
3. **Pilot her zaman üstündür.** Pilot kumandadan mod değiştirirse görev yazılımı o an komut
   göndermeyi bırakır ve geri almaya çalışmaz. Rotoru başlatmak (motor interlock), gerçek araçta
   arm/disarm (kumanda stick'iyle) ve motoru kesmek (kumandadaki interlock anahtarı) yalnızca pilotun
   işidir. Görev yazılımı bunların hiçbirini yapmaz (bölüm 3a).
4. **Güvenlik ArduPilot'ta.** Geofence (yatay sınır ve irtifa), batarya, kumanda kaybı, yer
   istasyonu kaybı ve EKF failsafe'leri ArduPilot parametreleriyle kurulur. Bizim koddaki kontroller
   ek önlemdir, onların yerine geçmez. **Kumanda kaybında RTL seçilmez**, kontrollü iniş (LAND)
   seçilir (bölüm 3a).
5. **Görev yazılımı çökerse uçuş güvende kalır.** Yazılım düzenli heartbeat gönderir; kesilirse
   ArduPilot yer istasyonu failsafe'ine geçer (eylem bölüm 9'da açık konu; öneri LAND). Bu davranış
   her aşamada SITL'de denenir.
6. **Eski bilgiyle komut yok.** Telemetri belirli süreden eski ise (ayarlanabilir) yeni hedef
   gönderilmez. Görüntü mesajı yalnızca `status.state == ok`, aynı oturum ve taze ise dikkate alınır.
7. **Görüntüden gelen tespit tek başına manevra başlatmaz.** İlk sürümlerde tespit yalnızca
   işaretlenir ve operatöre sorulur. İnsana doğru yaklaşan her otomatik davranış ayrıca onay ister
   ve tespit edilen insana en kısa mesafe ayarla sınırlanır.
8. **Simülasyon önce.** Her özellik önce SITL'de, kabul ölçütüyle geçer. Gerçek araçta ilk kullanım
   yazılı bir test planı ve kullanıcının açık onayıyla olur.
9. **Claude gerçek araca bağlanmaz ve komut göndermez.** Bağlantı adresi varsayılan olarak yalnızca
   yerel SITL'dir (`127.0.0.1`). Gerçek araç adresi ayrı bir ayar ve açık bayrak ister; o komutu
   yalnızca kullanıcı sahada çalıştırır.
10. **Sivil kullanım.** Yük bırakma, hedefe yönelik dalış ve benzeri işlevler kapsam dışıdır.
11. **Yasal sınırlar.** Gerçek uçuş SHGM kurallarına göre yapılır (kayıt, izin, irtifa ve bölge
    sınırı). Geofence bu sınırların altında tutulur. Sorumluluk kullanıcıdadır; kod bunu varsaymaz.
12. Test edilmemiş bir şey "çalışıyor" diye raporlanmaz. Simülasyon sonucu "simülasyonda" diye
    yazılır.

## 3a. Yarışma güvenlik şartları

Kullanıcının 30.11.2026'da ilettiği şartlar ve şartname okuması. Kategori: **Serbest Görev**. Madde
numaraları kullanıcının okumasıdır; Claude şartnameyi kendisi okumadı. Belirsiz noktalar
`iha@tubitak.gov.tr`'ye sorulacak (aşağıdaki sorular); cevap gelince bu bölüm güncellenir.

- Madde 9.2 (s. 33): döner kanatta fail-safe "yarım gaz - kontrollü iniş", RTL seçilemez; hakem
  komutuyla gaz kesilir. Alıcı yapılandırması "(varsa)" diye verilmiş: listelenen emniyet
  sistemlerinden biri yoksa hakemin İHA'nın fail-safe işlevini yapabildiğine ikna olması gerekir.
  Tek rotorlu helikoptere özel tarif yok.
- Madde 9.3.2 (s. 34): fail-safe sinyal kaybından sonra **en fazla 5 sn** içinde devreye girer.
- Madde 9.2 ve 9.3.2: radyo kontrol sisteminde uçtan uca şifreleme.
- Madde 9.4 (s. 35): şifreli telemetri, Sabit ve Döner Kanat kategorileri için yazılmış; Serbest
  Görev için ayrı madde görülmedi. Telemetriden komut gönderildiği için 9.2 kapsamına girebilir
  (yorum, teyit edilecek). Telemetrinin yol açacağı sorunlar takımın sorumluluğunda; telemetri ve
  görüntü aktarımı alana gelmeden test edilmeli.
- Madde 9.2: radyo menzili kontrol ve motor açma/kapama için yeterli olmalı; fail-safe yerde,
  verici kapatılarak test edilir.
- Madde 9.3.2: başka bir İHA'yı ya da görevi etkileyen karıştırma (jamming), sahte sinyal
  (spoofing) ya da frekans müdahalesi eleme sebebidir.
- Madde 9.3.4: güç anahtarının entegrasyonu videoda anlatılır.
- Dosyalarda SHGM pilot ve İHA kaydı isteniyor.
- Şartnamede **olmayanlar:** "uçtan uca"nın tanımı, algoritma (AES vb.), anahtar yönetimi, tekrar
  oynatma koruması, gecikme, bozuk paket davranışı, WPA2/WPA3, MAVLink imzalama, BTK. Bunlar
  bu dosyada geçtiği yerlerde **teknik öneridir, yarışma kuralı değildir.**

| Şart | Nasıl karşılanır | Nasıl test edilir |
| --- | --- | --- |
| Kumanda bağlantısı koparsa **en geç 5 sn** içinde otomatik güvenlik moduna geçiş. Döner kanatta **yarım gazla kontrollü iniş**; eve dönüş (RTL) seçilemez | ArduPilot kumanda failsafe'i: eylem LAND, zaman aşımı 5 sn'nin çok altında. "Yarım gaz" ifadesinin ArduPilot LAND modunun kontrollü inişiyle karşılanıp karşılanmadığı şartnameden teyit edilir. GPS yokken LAND sürüklenebilir: optik akış konumu gerekir | SITL'de kumanda kaybı benzetimi; süre ölçülür. Gerçekte yerde, pervanesiz/rotor bağlıyken kumanda kapatılarak (yarışmadaki test) |
| Hakem komutuyla motor kesilebilmeli | Kumandadaki motor interlock anahtarı (ArduPilot helikopterde ayrı acil durdurma bununla birlikte kullanılamıyor). Görev yazılımından değil | SITL'de anahtar benzetimi; gerçekte yerde. Havada kesmek helikopteri düşürür: yalnızca hakem ya da pilot kararı |
| Arm/disarm **kumanda stick'iyle** | ArduPilot stick ile arm; görev yazılımı gerçek araçta arm etmez | Yerde, rotor bağlıyken |
| Üzerinde kolay ulaşılan, sisteme güç veren/kesen **entegre anahtar**; harici akım kesiciye dayanmaz; gücü **en geç 2 sn**'de keser | Donanım işi (yazılım değil). Helikopter akımına uygun anahtar seçilmeli; entegrasyonu videoda anlatılacak | Kesme süresi ölçülür (ölçüm yöntemi donanım gelince) |
| Kumanda-İHA bağlantısı **uçtan uca şifreli** | **Açık risk.** ExpressLRS'in eşleştirme ifadesi kendi belgesine göre parola ya da şifreleme anahtarı değildir; 2022'de kontrolün başka vericiyle ele geçirilebildiğini anlatan bir güvenlik bildirimi yayımlandı. TX12 + ELRS + RP2'nin bu şartı karşıladığı varsayılmaz | Parça almadan önce `iha@tubitak.gov.tr`'ye sorulur ya da şifrelemesi üretici belgesinde yazılı bir sistem seçilir |
| Görev sırasında manuel müdahale **kesintisiz otonom görev puanını düşürür** | Pilot üstünlüğü güvenlik için kalır (kural 3); amaç müdahale gerektirmeyen güvenilir görev | SITL'de görevlerin müdahalesiz tamamlanma oranı ölçülür |

- **Fail-safe'i kim yapar:** alıcı kendi başına bir gaz değeri basmaz; bağlantı kopunca sinyal
  göndermeyi keser, uçuş kartı (ArduPilot) kaybı algılayıp LAND'e geçer. Alıcıda fail-safe
  ayarı olmadığı için "(varsa)" hükmü uygulanır: hakemi ikna edecek **yer testi videosu ve süre
  ölçümü** hazırlanır.
- **Helikopterde "gaz":** tek rotorlu helikopterde gaz rotor devrini sabit tutar, inişi hatve
  (kolektif) yapar. "Yarım gaz" uçakta olduğu gibi birebir uygulanamaz; soru 1 bu yüzden sorulur.
- **Telemetri şifreleme gerekirse alternatif:** görev yazılımı yer bilgisayarından komut gönderdiği
  için telemetri şarta girerse ya şifreli bir telemetri sistemi seçilir ya da görev mantığı
  helikopterin üstüne (yardımcı bilgisayar ya da ArduPilot Lua betiği) taşınır; o zaman telemetriden
  yalnızca izleme ve başlat/iptal geçer. Cevaba göre karar verilir. MAVLink 2 imzalama kimlik
  doğrular, **şifrelemez**.
- "Eve dön" (RTL) görevin bir adımı olarak kullanılabilir; yalnızca kumanda kaybı eylemi olamaz.

**Bağlayıcılık özeti (kullanıcının 2026 şartnamesi okuması, 30.11):** Serbest Görev'de helikopteri **bağlayan**: fail-safe en geç 5 sn, döner kanat maddesi esas (yarım gazla kontrollü iniş, RTL yok; LAND'in kabulü kesin değil); hakem komutuyla gaz kesme (TX12 anahtarının yeterliliği yazmıyor); kumanda bağlantısında uçtan uca şifreleme (ELRS'in kabulü yazmıyor); 2 sn'de kesen entegre güç anahtarı; stick ile arm/disarm. **Açıkça yazılmayan:** telemetri şifrelemesi (9.4 Sabit/Döner Kanat **kategorileri** için; araç döner kanat sayılsa da kategori Serbest Görev), WPA2/WPA3. Telemetriden komut gönderileceği için yine sorulur. Tanımlar bölümü "birden fazla rotor" ile başlıyor ama helikopteri döner kanat örneği sayıyor: tek ana rotorlu helikopterin döner kanat sayıldığı teyit ettirilir (soru 6).

**`iha@tubitak.gov.tr`'ye sorulacaklar:**

1. Serbest Görev'de tek rotorlu helikopterde gaz rotor devrini sabit tutuyor, iniş hatveyle
   (kolektif) yapılıyor. Kumanda kaybında ArduPilot'un LAND modu (sabit devirde, ayarlı hızla dikey
   kontrollü iniş) "yarım gaz - kontrollü iniş" şartını karşılar mı?
2. Hakem komutuyla gaz kesme, kumandadaki rotor (motor interlock) anahtarıyla yapılabilir mi?
   (Anahtar kapatılınca motor durur; ArduPilot helikopterde ayrı bir acil durdurma anahtarı bununla
   birlikte kullanılamıyor.)
3. Serbest Görev'de, yer istasyonundan MAVLink komutu gönderilen telemetri hattında uçtan uca
   şifreleme zorunlu mu?
4. ExpressLRS kumanda bağlantısı uçtan uca şifreleme şartı için kabul ediliyor mu? Edilmiyorsa
   kabul edilen sistemlere örnek verebilir misiniz?
5. Telemetri şifrelemesi gerekiyorsa, helikopter ile yer bilgisayarı arasındaki WiFi bağlantısının
   WPA2/WPA3 ile şifrelenmesi yeterli sayılır mı?
6. Tek ana rotorlu (kuyruk rotorlu) helikopter, fail-safe şartları açısından döner kanat İHA sayılır
   mı? (Tanım "birden fazla rotor" ile başlıyor, örneklerde helikopter geçiyor.)
7. (01.12 eklendi) "Otonom" görev tanımında kararların uçak üstünde verilmesi şart mı? Görüntü
   işleme ve görev kararı yerdeki bilgisayarda, komut telemetriyle uçağa gidiyor ("yer destekli
   otonom"); pilot kumandaya dokunmuyor. Bu otonom sayılır mı?

**Şifreli telemetri gerekirse değişecekler (30.11 değerlendirmesi):** yalnızca telemetri modülü
(hava modülü, gerekirse USB yer modemi). Uçuş kartı, kumanda, görüntü hattı ve yazılım değişmez
(yalnızca bağlantı ayarı). WiFi-Link gerçekten WiFi ise WPA2/WPA3 ile cihaz değiştirmeden çözülebilir
(soru 5). Radyo modem seçilirse: şifreleme üretici belgesinde yazmalı, frekans Türkiye'de yasal
olmalı (868 MHz genelde uygun, 915 MHz değil; BTK), ağırlık ve güç bütçesi, MicoAir743'te boş seri
port. Kumanda + telemetri + görüntü tek kutuda sistemler iki sorunu birden çözebilir ama görüntü
dijitale geçer ve görüntü işlemenin uyarlanması gerekir. Cevap gelene kadar telemetri ve kumanda
parçası alınmaz.

## 3b. Yarışma şartları için yapılacaklar (30.11.2026)

| İş | Durum | Not |
| --- | --- | --- |
| Kumanda kaybında LAND (RTL değil), en geç 5 sn | SITL'de geçti (30.11: 1,0-1,1 sn); gerçek alıcıda denenmedi |
| Görev yazılımı kaybında LAND (FS_GCS 5 sn) | SITL'de geçti (01.12: 4,3-4,4 sn); gerçek telemetride denenmedi | Yeterli sayılacağı TÜBİTAK cevabına bağlı (soru 1, 6) |
| Düşük/kritik bataryada LAND, düşük bataryada arm reddi | SITL'de geçti (01.12: ~10 sn LAND, arm reddedildi); gerçek bataryada denenmedi | Eşikler ve 10 sn gerçek 2S Li-ion ile ayarlanacak |
| Uçuş sınırı (geofence): tavan 30 m, yarıçap 80 m (SITL) | SITL'de geçti (01.12): LOITER'da sınırdan 2 m önce durdurma; STABILIZE'da tavan aşımı LAND; yatay aşım eylemi sınanmadı | Gerçek sınır yasal sınırın altında seçilecek |
| TX12'de gaz kesme: motor interlock anahtarı | SITL'de geçti (01.12): havada kapatılınca motor kesildi (9 sn'de yere, ~20 sn'de disarm); gerçek anahtar ve rotor denenmedi | Kabulü belli değil (soru 2) |
| Stick ile arm/disarm | Var, korunacak | Simülatörde denendi |
| WiFi-Link'te WPA2/WPA3 ve güçlü parola | Modül destekliyorsa açılacak | Şartı karşıladığı belli değil (soru 3, 5) |
| Kart üstündeki Bluetooth | Kapatılacak, kapandığı denetlenecek | Bölüm 8a |
| Lua betiği | **İsteğe bağlı**, aşağıdaki kurallarla | |

**Lua kuralları:**
- Yalnızca net bir ihtiyaç varsa (ör. yer istasyonu bağlantısı kopunca helikopterin üstünde
  çalışması gereken bir mantık). "Olsun diye" eklenmez; her ek kod yeni hata riskidir.
- Önce yalnızca SITL'de küçük bir betikle denenir; ihtiyaç kanıtlanır ve testler geçerse gerçek
  karta alınır.
- **Özel fail-safe inişi için TÜBİTAK cevabı gelmeden kullanılmaz.**
- Betik uçuş kartının içinde çalıştığı için bölüm 3'teki kurallar onun için de geçerlidir: doğrudan
  servo/motor çıkışı ve RC override yok, izinli işler beyaz listeyle sınırlı, pilot her zaman üstün.
- Betik, testleri ve geçmişi bu depoda tutulur (özgün çalışmanın belgesi; puan garantisi değildir).

**Test sırası:** önce simülasyon, sonra rotor kanatları sökülü gerçek araç, sonra bağlı (tether) uçuş.

## 4. Proje yapısı

Depo kökü `otonom-ucus/` (GitHub: `Otonomalgoritma`). Aşağıdaki listede olmayan Aşama 5-6
dosyaları: `scan_file`, `preview` (görev dosyası ve önizleme), `detection_filter`, `questions`,
`operator_desk` (tespit süzgeci, operatör soruları, terminal ve kayıt), `gps_loss`, `scan_replan`
(Aşama 7: GPS kaybında karar ve kalan alanın planı); araçlarda `sahte_tespit`, `canli_kamera`,
`akis_olc` (yalnız simülasyon), `sanal_kamera`, `gazebo_*`, `tespit_puanla`; kart üstü betik
`lua/kaynak_gecisi.lua`, simülasyon akış ayarları `sitl/sitl-akis.parm`.

```text
otonom-ucus/
├── CLAUDE.md, README.md, pyproject.toml, .gitignore
├── src/suyla_autonomy/     # görev yazılımı (Aşama 2'den itibaren)
│   ├── __main__.py
│   ├── config.py           # config.yaml okunur ve doğrulanır
│   ├── link.py             # MAVLink bağlantısı, heartbeat, yeniden bağlanma
│   ├── vehicle.py          # araç durumu: konum, irtifa, mod, batarya, EKF, tazelik
│   ├── safety.py           # beyaz liste, ön kontroller, pilot üstünlüğü, tazelik
│   ├── commands.py         # izinli komutlar (yalnızca safety üzerinden)
│   ├── mission.py          # görev durum makinesi (Aşama 4)
│   ├── routes.py           # hazır test rotaları (Aşama 4)
│   ├── planner.py          # rota ve tarama deseni (Aşama 5)
│   └── vision_link.py      # görüntü işleme UDP mesajlarını okur (şema v1)
├── tools/sanal_kumanda.py  # yalnız simülatör: pilot taklidi (kural 1 istisnası)
├── sitl/                   # indir.ps1, baslat.ps1, SHA256SUMS.txt; ardupilot-bin/ Git dışı
└── tests/
```

Görev durum makinesi (`mission.py`):
`BEKLE → GUIDED → KALKIŞ → (GİDİŞ → BEKLEME)* → EVE DÖNÜŞ → İNİŞ → BİTTİ`.
Aşama 6 (kullanıcı kararı 05.12, batarya için): tespitte durulmaz; yalnız operatör `t` derse
`TESPİT NOKTASINA DÖNÜŞ → TESPİT NOKTASINDA BEKLEME → TARAMAYA DÖNÜŞ` sapması yapılır.
Her durumdan `İPTAL`'e geçilebilir: hedef gönderimi durur, ayardaki moda (LOITER ya da RTL) geçilir.
Pilot ya da ArduPilot modu değiştirirse durum makinesi `PİLOTTA` durumuna geçer, hiçbir şey
göndermez ve kendiliğinden geri dönmez. Adım zamanında bitmezse ya da kapı komutu 10 sn
reddederse LAND istenir (`İPTAL: İNİŞ`); GUIDED'a hiç geçilemezse inmeye çalışılmaz.

## 5. Teknoloji

**Kararlar (kullanıcı, 30.11.2026):** dil **Python** (Rust ve C++ şimdilik yok; ileride ölçülen bir
ihtiyaç olursa tek parça için düşünülür). Kod **yeni özel GitHub deposunda**. Aşama 1 kurulumuna
izin verildi. Uçuşun kendisi (kalkış, rota, tarama, RTL, iniş) mümkün olduğunca ArduPilot'un AUTO
görevleriyle yapılır; bizim yazılım görevi başlatır, izler, tespitte duraklatıp operatöre sorar.
Çalışma şekli: aşama aşama, kullanıcıya sorarak.

- Python 3.11 (görüntü işlemeden ayrı `.venv`).
- MAVLink: `pymavlink` (ArduPilot'un kendi kütüphanesi). DroneKit kullanılmaz (bakımı yok).
- Simülasyon: ArduPilot SITL, `heli` çerçevesi. Başlangıçta Windows'ta Mission Planner'ın
  simülasyon özelliği. Heli desteği kurulumda doğrulanır; yoksa ArduPilot'un hazır Windows SITL
  dosyası. Gazebo (kamera ve fizik) WSL ister; gerektiğinde kullanıcıya sorulur.
- SITL'deki helikopter bizim helikopterimiz değildir: ayar (tuning) ve süreler gerçeğe taşınmaz.

## 6. Kod standartları

- Görüntü işleme bölümüyle aynı: type hint, `dataclass`, tek sorumluluk, sihirli sayı yok
  (`config.yaml`, açılışta doğrulanır), `print` yerine `logging`, hata yutulmaz, `ruff`, `mypy`,
  `pytest`, kod tanımlayıcıları İngilizce, açıklamalar Türkçe.
- **Birim testleri SITL istemez:** sahte MAVLink bağlantısı kullanılır. Beyaz liste, pilot
  üstünlüğü, tazelik ve durum makinesi geçişlerinin her biri için test zorunludur.
- SITL testleri ayrı işaretlenir (`pytest -m sitl`) ve elle çalıştırılır.
- Uçuş logları (`.bin`, `.tlog`), parametre yedekleri ve videolar Git'e eklenmez.
- ArduPilot parametreleri dosyada tutulur (`sitl/*.parm`) ve değişiklikleri gerekçesiyle yazılır.

## 7. Aşamalar

Her aşama ayrı yapılır. Bitince dur, sonucu göster ve onay bekle.

| # | Aşama | Kabul ölçütü |
| --- | --- | --- |
| 1 | SITL kurulumu (heli) ve Mission Planner bağlantısı | Simüle heli Mission Planner'dan elle kalkıp, LOITER'da durup iniyor |
| 2 | Salt okunur bağlantı: telemetri, heartbeat, tazelik, yeniden bağlanma | Konum, irtifa, mod, batarya, EKF okunuyor; bağlantı kesilince algılanıyor. Hiç komut gönderilmiyor |
| 3 | Güvenlik katmanı: beyaz liste, ön kontroller, pilot üstünlüğü; ArduPilot failsafe, geofence, stick ile arm ve gaz kesme parametreleri (bölüm 3a) | Yasak komutlar testlerde reddediliyor; SITL'de kumanda kaybı **5 sn içinde LAND**'e geçiriyor (süre ölçülüyor); yer istasyonu kaybı, batarya, geofence, interlock ile gaz kesme ve görev yazılımının öldürülmesi doğru tepkiyi veriyor |
| 4 | Temel otonom uçuş: GUIDED'da kalkış, noktaya git, bekle, RTL, iniş | SITL'de 10 koşunun 10'u **müdahalesiz** başarılı; pilot mod değiştirince yazılım komut göndermeyi bırakıyor (**01.12.2026'da sağlandı**, simülatörde) |
| 5 | Görev planlayıcı: nokta rotası, alan tarama (biçerdöver deseni), görev dosyası | Verilen çokgen alan, ayarlanan örtüşmeyle eksiksiz taranıyor; sınırın dışına çıkılmıyor |
| 6 | Görüntü işlemeyle birleşme: tespiti işaretle, operatöre sor, onayla konum tut ya da devam et | Kayıtlı ve sahte tespitlerle SITL'de doğru tepki; bayat, `ok` olmayan ve başka oturumdan gelen mesaj yok sayılıyor |
| 7 | GPS'siz uçuş: optik akış ve lidar ile konum tutma (EKF kaynak ayarı) | SITL'de GPS kapatılınca konum tutuyor ve güvenle iniyor; sapma ölçülüp raporlanıyor |
| 8 | Gerçek donanıma hazırlık: parametre aktarımı, pervanesiz masa testi, bölüm 3a'daki yer testleri (kumanda kapatma, interlock ile gaz kesme, stick ile arm, güç anahtarı süresi), bağlı (tether) test planı | Parçalar gelince; her adım kullanıcı onayıyla ve sahada kullanıcı tarafından |

Notlar:
- Aşama 6 için görüntü işleme göndericisi şu an tek hedefe (panel, `127.0.0.1:5005`) yayın yapıyor;
  görev yazılımının da okuyabilmesi için ikinci hedef ya da ayrı port gerekir. Bu görüntü işleme
  bölümünde ayrı bir değişikliktir.
- Tespitin yer konumuna çevrilmesi kamera görüş açısı, montaj açısı ve irtifa ister; bunlar
  bilinmiyor (aşağıda). Aşama 6'nın ilk sürümü yalnızca "tespit anında helikopterin konumu"nu
  kaydeder.

## 8. Çalışma şekli

- Kod yazmadan önce kısa bir plan sun ve onay al. Küçük, incelenebilir değişiklikler yap.
- Her değişiklikten sonra `ruff`, `mypy`, `pytest` çalıştır; çalıştıramadığını açıkça söyle.
- Yeni bağımlılık ve yazılım kurulumu (SITL, Mission Planner, Gazebo) gerekçesiyle ve onayla yapılır.
- Belirsiz ya da bu dosyayla çelişen konuda tahmin yürütme, sor.
- Her aşama sonunda nasıl çalıştırılacağını README'ye yaz ve kodu kısaca öğretici biçimde açıkla.
- Commit yalnızca kullanıcı isteyince yapılır.

## 8a. Elektronik parçalar (kullanıcının final listesi, 30.11.2026)

Henüz elde değil; çoğu satın alınacak. Model adları kullanıcının listesinden; özellikler üretici
belgesinden doğrulanmadı.

| # | Parça | Görev |
| --- | --- | --- |
| 12 | MicoAir743 v2 | Uçuş kartı (ArduPilot Heli) |
| 2 | A2212 1400KV fırçasız motor + EMAX Simon 30A ESC | Ana rotor |
| 3 | T-Motor M1103 8000KV + BLHeli Seri 30A ESC | Kuyruk rotoru, doğrudan sürüş (sabit hatveli motorlu kuyruk) |
| 15 | Emax ES3054HV servo ×3 | Swashplate (salıncak plakası) |
| 7 | Molicel INR18650 P30B ×2 | Batarya (2 hücre; seri bağlanırsa 2S) |
| 13 | RadioMaster RP2 V2 (ELRS) | Kumanda alıcısı; şifreleme şartı açık konu (bölüm 3a) |
| 18 | RadioMaster TX12 Mark II | Kumanda (elde) |
| 16 | MicoAir WiFi-Link | Telemetri (MAVLink) |
| 14 | FlyFishRC M10QMC-5883L | GPS + pusula |
| 10 | MicoAir MTF-01P | Optik akış + lidar (GPS'siz uçuş) |
| 8 | Caddx Ant | Analog kamera |
| 9 | TBS Unify Pro32 Nano 5.8G | Video vericisi |
| 17 | RC832 | Video alıcısı (yer) |
| 11 | USB 2.0 AV yakalama kartı (Derwell) | Görüntüyü bilgisayara alır |
| 24 | Kablo, XT30, makaron | Bağlantı |

Kararlar ve ayar etkileri (30.11.2026; ArduPilot parametreleri Aşama 8'de doğrulanacak):

- **Salıncak plakası: H3-120** (`H_SW_TYPE = 3`, ArduPilot varsayılanı; kaynak kodda doğrulandı).
  Servo bağlantıları plakanın çevresinde **120° aralıkla**: servo 1 burnun **60° solunda**, servo 2
  burnun **60° sağında**, servo 3 **tam arkada** (180°). Faz açısı 0. Gerekçe: en yaygın, en çok
  belgelenen düzen; üç servo eşit yük taşır. CNC salıncak plakası ve servo yerleşimi buna göre
  tasarlanır. Yön ve işaretler (sol/sağ, ters servo) masada servo testiyle doğrulanır.
- **Kuyruk:** ayrı motorla doğrudan sürüş, sabit hatve (DDFP).
- **Seri portlar** (MicoAir743 v2: 8 UART, 11 PWM çıkışı; ArduPilot donanım tanımından):

  | Port | Kartın varsayılanı | Bizim kullanım |
  | --- | --- | --- |
  | SERIAL1 (UART1) | MAVLink2 | MicoAir WiFi-Link (telemetri) |
  | SERIAL3 (UART3) | GPS | M10QMC GPS |
  | SERIAL4 (UART4) | MAVLink2 | MTF-01P (protokolü sensör belgesinden) |
  | SERIAL6 (UART6) | RC girişi | RP2 alıcı (CRSF: RX6 ve TX6 ikisi de bağlanır) |
  | SERIAL2, SERIAL5 | DisplayPort / boş | yedek |
  | SERIAL7 (UART7) | ESC telemetrisi (yalnız RX) | kullanılmıyor |
  | **SERIAL8 (UART8)** | **MAVLink2, kartın üstündeki Bluetooth** | **kapatılacak** |

  **Kartta yerleşik Bluetooth var ve eşleştirme kodu olmadan bağlanılabiliyor** (ArduPilot belgesi).
  Açık kalırsa yakındaki herkes helikoptere MAVLink komutu gönderebilir: şifreleme şartına ve
  güvenlik kurallarına aykırı. Yarışmada ve uçuşta `SERIAL8_PROTOCOL` kapatılır (-1); kapandığı
  doğrulanır.
- **Batarya: 2S** (2 × Molicel P30B seri, Li-ion; tam dolu 8,4 V). Kart gerilim ve akımı kendisi
  ölçüyor. Başlangıç failsafe eşikleri (öneri, uçuşla ayarlanacak): düşük **6,6 V** (hücre başına
  3,3 V) → iniş başlat; kritik **6,2 V** (3,1 V) → hemen in. Kapasite 3000 mAh; düşük eşik ayrıca
  harcanan mAh ile de tanımlanabilir. Uçuş süresi ölçülmedi.
- ES3054HV servolar yüksek gerilimli (HV); 2S'ten mi yoksa BEC'ten mi besleneceği servo belgesine
  göre karar verilir.

## 8b. Kullanıcı kararları (30.11.2026)

- **Yer istasyonu (telemetri) kaybı: LAND.** Kumanda çalışıyorsa pilot devralabilir.
- **Serbest Görev içeriği: ikisi birden.** (1) Alan tarayıp insan bulma (arama-kurtarma), (2) belirli
  nesne türünü (araç, drone vb.) alanda arayıp konumunu raporlama. Aynı tarama altyapısı, farklı
  sınıf süzgeci. Tespit tek başına manevra başlatmaz (kural 7).

- **Aşama 3 kararları (plan: docs/asama-3-plani.md):** görev yazılımı sistem kimliği 245; sanal
  kumanda simülatörün UDP kumanda girişini kullanır ve yalnız simülatörde SIM_ ayarı yazar; bütün
  failsafe'ler iniş (RTL yok); gaz kesme
  interlock anahtarıyla (ayrı acil durdurma ArduPilot helikopterde interlock ile birlikte yasak);
  simülatör sınırı 30 m / 80 m.

## 8c. Sonraya bırakılanlar: hız, gecikme ve bağlantı (kullanıcı isteği 01.12.2026)

Kullanıcı hedefi: otonom uçuş çok güvenilir olsun, karar kendi kendine verilsin, iletim ve tepki
çok hızlı olsun. Uçağa ek bilgisayar eklenmeyecek; çözüm yazılımla aranacak. **Hiçbiri
yapılmadı; gerçek gecikme ölçülmedi** (yalnız görüntü işleme turu 22,3 ms ölçüldü, o da yer
bilgisayarında). Aşama 3 bittikten sonra, Aşama 4-6 içinde ve bu sırayla düşünülür:

| İş | Ne işe yarar | Not |
| --- | --- | --- |
| Kare zaman damgası + en yeni kareyi işleme (eski kareyi atma) | Kuyrukta gecikme birikmez | Görüntü işleme boru hattında |
| Gecikme telafisi | Tespit anında uçağın nerede olduğunu hesaba katar | Kamera, hız ve zaman damgası ister |
| Hedef nokta verip uçuş kartının gitmesine bırakma | Bağlantı kısa kopsa da uçak son hedefe gider | Komut sayısı azalır |
| MAVLink ayarı: UDP, telemetri hızı, gereksiz mesajları kapatma | Bağlantı gecikmesini azaltır | WiFi-Link'e bağlı; donanımda ölçülür |
| **Bağlantı kalitesi izleme** (gecikme, kayıp paket, sinyal) | Bağlantı zayıflarken uyarı verir; uçağı yere/eve yaklaştırır ya da operatöre sorar | Eşikler saha testiyle belirlenir; yalnız izinli komutlarla (kural 2) |
| Uçak üstünde Lua | Refleks mantığı kartın içinde | TÜBİTAK cevabı gelmeden özel fail-safe inişi için kullanılmaz (bölüm 3b) |
| Gerçek donanımda uçtan uca gecikme ölçümü | Karar zincirinin gerçek süresi | Parçalar gelince: kamera → video → yakalama → işleme → komut → kart |

Fiziksel sınırlar yazılımla çözülmez: analog video ve yakalama kartı gecikmesi, WiFi-Link menzili
ve gecikmesi, anten yerleşimi. Mesafe gecikmeyi sinyal kalitesi üzerinden etkiler (paket kaybı,
tekrar gönderme, video karlanması). Kural 7 (tespit tek başına manevra başlatmaz) "kendi kararını
versin" isteği için geçerli kalır; gevşetmek ayrı ve açık kullanıcı onayı ister.

## 9. Açık konular

Bunlar Aşama 1-5'i engellemez; çözülmüş gibi yazılmamalıdır.

- **Rotor devri bilinmiyor (Aşama 4'ten):** görev yazılımı rotorun tam devirde olup olmadığını
  okumaz; görev, operatörün yazılımı başlatma zamanlamasına güvenir (pilot rotoru çalıştırır, devir
  oturunca `--gorev` başlatılır; ayrıca 3 sn kesintisiz hazırlık süresi). Gerçek kartta rotor
  devri/RSC durumu okunabiliyorsa ön kontrole eklenmeli.
- **Görev yazılımı çıkarsa** heartbeat kesilir ve 5 sn sonra yer istasyonu failsafe'i LAND yapar
  (S4/S5'te sınandı). Bu yüzden görev bitince ya da pilot devralınca program çıkmaz.

- **Şifreli kumanda bağlantısı** (bölüm 3a): ELRS uygun mu, değilse hangi sistem. Parça alımından
  önce çözülmeli.
- Bölüm 3a'daki 7 sorunun TÜBİTAK cevabı (yarım gaz, gaz kesme, telemetri şifreleme, ELRS, WiFi,
  tek rotorlu helikopterin döner kanat sayılması, yer destekli otonominin otonom sayılması).
- WiFi-Link'in tam modeli (kullanıcıdan; şifreleme desteğine bakılacak).
  Telemetri cevabı mimariyi değiştirebilir (görev mantığı helikoptere taşınır).
- Entegre güç anahtarının seçimi (helikopter akımı, 2 sn kesme).
- Kamera montaj açısı: "en iyi açı bulunmalı" (kullanıcı). İlk hesap (`tools/kamera_acisi.py`, 30.11):
  Caddx Ant 165° balık gözüyle 0,5 m'lik insan yalnızca ~10 m eğik mesafeye kadar 16 piksel,
  ~16 m'ye kadar 10 piksel kalıyor. Bu yüzden asıl sınır açı değil irtifa: insan aramada
  ≤10 m ve aşağı (75-90°) bakış. Daha dar lens (ör. 3,6 mm) menzili ~1,7 katına çıkarır ama
  görülen alan daralır. Varsayımlar doğrulanmadı: görüş açısı (tek satıcı), 16 piksel eşiği
  (görüntü işleme verisiyle ölçülecek), analog bulanıklık hesapta yok.
- Helikopterin kütlesi, rotor çapı, uçuş süresi, batarya; SITL'de varsayılan heli modeli kullanılır.
- Kameranın görüş açısı ve montaj açısı; yakalama kartının modeli.
- WiFi-Link menzili ve gecikmesi; yer istasyonu kaybında hangi failsafe seçileceği.
- Uçuş alanı ve yasal izin durumu.
- Gazebo/WSL gerekip gerekmediği (kamera simülasyonu istenirse).
