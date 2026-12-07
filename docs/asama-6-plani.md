# Aşama 6: görüntü işlemeyle birleşme (plan ve sonuçlar, 05.12.2026)

**Durum: adım 1-7 bitti.** Adım 1 bitti (05.12.2026): `vision_link.py`, 34 birim testi; kayıtlı gerçek
mesajlarla denendi (Gazebo uçuşu: 9793 tespit mesajının 9792'si kabul, ilk durum mesajından
önceki 1 mesaj doğru olarak atıldı).
Adım 2 bitti: `detection_filter.py`, görev dosyasında `aranan`, `vision` bölümüne süzgeç ayarları.
Gazebo kaydıyla (operatör her soruya hemen "devam" diyor varsayımı): 10 soru, 8'i doğru, 8 insanın
8'i soruldu, 2 yanlış alarm; yer hafızası olmadan 22 soru.
Adım 3 bitti: `mission.py` (tespit noktasına dönüş, orada bekleme, taramaya dönüş),
`questions.py` (soru sırası, aralık, sınır, cevapsızlık), süzgeçte yanlış alarm yarıçapı; `operator`
ayar bölümü. 449 birim testi.
Adım 4 bitti: `operator_desk.py` (tuşlar, soru yazma, `logs/tespitler-*.jsonl`), `--tarama`
görevine bağlandı. 467 birim testi; tam döngü sahte helikopter ve sahte görüntü işlemeyle sınandı.
Gerçek program 5006'yı açıp kapattı (simülatörsüz).
Adım 5 bitti (görüntü işleme deposu): `sender.extra_targets`, depodaki ayar `127.0.0.1:5006`.
Gerçek uygulama gece videosunu işlerken görev yazılımının okuyucusu 844 tespit mesajının 843'ünü
kabul etti (ilk durum mesajından önceki 1 mesaj kural gereği atıldı); sınıf sayıları uygulamanın
yayınladıklarıyla aynı.
Adım 6, ilk SITL uçuşu (05.12 23:00, `gorevler/alanim.yaml`, `tools/sahte_tespit.py`): görev
müdahalesiz bitti ve indi (361 sn). 4 geçerli insan 4 soru üretti; bayat (60 mesaj), donmuş
(`durum ok değil`, 120) ve başka oturum (60) mesajlarından hiç soru çıkmadı. Görev başlamadan
birikmiş 314 mesaj bayat diye atıldı. **Hiç tuş gelmedi:** 4 sorunun 4'ü 60 sn sonra "cevapsız".
Kullanıcı nereye basacağını bilmiyordu (talimat yetersizdi).
İkinci uçuş (23:12, kullanıcı görev penceresinde tuşa bastı): iki tespitte `t`; ikisinde de helikopter
4-6 sn'de tespit noktasına döndü, `d` basılmadığı için 120 sn bekledi ve kendiliğinden kaldığı şeride
döndü; soru yokken basılan tuşlar hiçbir şey yapmadı. Görev indi (619 sn, iki bekleme dahil).
**Bulunan hata:** girişi yönlendirilmiş (terminalsiz) programda tuş okuyan iş parçacığı, Windows'ta
ana iş parçacığının kütüphane yüklemesini giriş kapanana kadar kilitledi (görev 20 dk bağlanamadı).
Düzeltme: bekleyen okuma ve iş parçacığı kaldırıldı, girişte bekleyen bayt sayısına bakılıyor.
Üçüncü uçuş (23:50, tuşlara betik bastı): `t` -> 6 sn'de tespit noktası, 5 sn sonra `d` -> 3 sn'de
taramaya dönüş, nokta 4'ten devam; `y` -> durulmadı. Görev indi (377 sn). **Adım 6 tamam.**

Adım 7 (06.12 00:00): Gazebo uçuşunda görüntü işleme uygulamasının gerçekten gönderdiği 10105 mesaj
(316 sn) tarama sırasında oynatıldı, her soruya `d`. 15 soru, hepsi `person`; kayıttaki kuş (461
kare), drone (138), araba ve helikopter tespitlerinden soru çıkmadı. Görev indi (361 sn). Soru sayısı
Gazebo konumlarıyla yapılan masa başı denemeden (10) fazla: yer hafızası bu uçuştaki helikopter
konumunu kullanıyor, kayıttaki kişiler bu uçuşun konumlarıyla eşleşmiyor; doğru/yanlış ayrımı bu
denemede ölçülemez. **Adım 7 tamam.**

**Canlı uçtan uca deneme (07.12.2026, kullanıcı onayıyla):** SITL helikopteri `alanim` alanını
tararken `tools/canli_kamera.py` konumu okuyup Gazebo kamerasını (WSL, ekran kartı) taşıdı ve
kareleri `127.0.0.1:8090`'dan yayınladı (30 kare/sn sınırı); görüntü işleme yeni `--stream`
kaynağıyla canlı işledi ve 5006'ya gönderdi. 10 soru: Gazebo'daki 8 insanın 8'i (helikopter
konumu insana 2,7-4,4 m), 2'si büyük olasılıkla yanlış (%62 ve %53 güven, en yakın insan 9,6 ve
15 m). Görev indi (360 sn); uçuşta görüntü durumu hep `ok`. Sorular cevaplanmadı: tuşlara basan
sürücü betik açılışta kendi hatası yüzünden çöktü (görev etkilenmedi); cevap tuşları üçüncü
uçuşta ayrıca sınanmıştı.
Bulunan ve düzeltilen: köprü GPS oturmadan gelen 0,0 konumunu kalkış noktası sanıyordu; ekran
kartıyla çizim 90 kare/sn veriyor, ardışık kareler neredeyse aynı olduğundan donma denetimini
yanıltmasın diye 30 kare/sn sınırı kondu. SITL testi olarak (`pytest -m sitl`) otomatikleştirilmedi; uçuşlar elle
başlatıldı.

## Amaç

Tarama uçuşu sırasında görüntü işleme aranan bir nesne bulursa:

1. Helikopter **olduğu yerde durur**.
2. Tespit anındaki konumu kaydedilir.
3. **Operatöre sorulur:** devam, konumda tut ya da iptal.

**Tespit tek başına manevra başlatmaz** (kural 7). Bu aşamada nesneye yaklaşma yoktur.

## Kabul ölçütü (CLAUDE.md, Aşama 6)

- Kayıtlı ve sahte tespitlerle simülatörde doğru tepki veriyor.
- Şu mesajlar yok sayılıyor: bayat, durumu `ok` olmayan, başka oturumdan gelen.

## Değişmeyenler

- **Beyaz liste genişlemez.** Durmak için mevcut izinli komut kullanılır: GUIDED'da konum hedefi.
- Görüntü modülü hâlâ yalnız bilgi gönderir, uçuş kartına hiçbir şey yollamaz.
- Pilot her zaman üstündür: soru beklerken pilot modu değiştirirse yazılım susar (PİLOTTA).
- Telemetri bayatsa hedef gönderilmez. Batarya, sınır ve bağlantı failsafe'leri ArduPilot'ta kalır.

## Adımlar (her adımda dur, göster, onay al)

| # | İş | Nerede | Nasıl denenir |
| --- | --- | --- | --- |
| 1 | `vision_link.py`: UDP mesajlarını okur. Şema v1 denetimi, oturum, `status == ok`, tazelik, sıra | otonom | Birim testleri (sahte mesajlar) |
| 2 | Tespit süzgeci: aranan sınıflar görev dosyasından (varsayılan `person`); en az güven; aynı takip ve aynı yer bir kez sorulur | otonom | Birim testleri |
| 3 | Görev durumu **TESPİT BEKLE**: tarama sırasında dur, kaydet, sor; "devam"da kalınan şeritten sürdür | otonom | Birim testleri (durum geçişleri, pilot devralma, bayat telemetri) |
| 4 | Operatör girişi ve tespit kaydı (`logs/tespitler-*.jsonl`) | otonom | Birim testleri |
| 5 | Görüntü işlemeye ikinci UDP hedefi | görüntü işleme (kendi kuralları) | Birim testleri; panel hedefi (5005) değişmez |
| 6 | `tools/sahte_tespit.py`: istenen anda tespit, ayrıca bayat, `frozen` ya da başka oturumdan mesaj yollar | otonom, yalnız simülasyon | SITL: tara, tespit, dur, devam, bitir; geçersiz mesajlar yok sayılır |
| 7 | Kayıtlı tespitler: Gazebo uçuşundaki gerçek görüntü işleme mesajları görev sırasında yeniden oynatılır | otonom | SITL; hava sınıfı yanlış alarmları soru üretmemeli |

**Ayrı onayla, sonra (isteğe bağlı):** canlı uçtan uca deneme. Gazebo kamerası canlı SITL konumunu izler, görüntü işleme uygulaması o görüntüyü işler, görev yazılımı tepki verir.

## Tespit kaydında ne var

Zaman, sınıf, güven, takip numarası, görüntüdeki kutu, helikopterin enlem, boylam, irtifa ve yönü, operatörün cevabı.

**Nesnenin yerdeki konumu hesaplanmaz.** Bunun için kameranın görüş ve montaj açısı gerekir, ikisi de bilinmiyor (bölüm 9).

## Kullanıcı kararları (05.12.2026)

1. **Cevap yeri:** görev yazılımının terminali. `d` devam, `t` konumda tut, `i` iptal.
2. **Cevapsızlık:** 60 sn beklenir (ayarlanabilir), sonra tarama sürer; kayda "cevapsız" yazılır. **Yerini 5. karar aldı.**
3. **Bağlantı:** görüntü işleme ikinci hedefe de yayın yapar, `127.0.0.1:5006`. Panel hedefi
   (5005) değişmez.
4. **Durma şekli:** GUIDED'da bulunduğu yer hedef verilir. Mod değişmez. **Yalnız `t` cevabında kullanılır (5. karar).**
5. **Uzun uçuş için durmadan işaretle (aynı gün, batarya gerekçesiyle):** tespitte tarama sürer;
   tespit, helikopterin o anki konumuyla kaydedilir ve terminalde sorulur.
   - `t`: helikopter kayıtlı noktaya, tarama irtifasında geri döner ve orada durur. Sonra `d`
     denirse taramaya kaldığı şeritten devam eder.
   - `d` (gördüm, devam): durulmaz. Yer 10 m hatırlanır.
   - `y` (yanlış alarm): durulmaz. Yer 3 m hatırlanır.
   - `i`: görev iptali (mevcut davranış).
   - Önlemler: cevaptan sonra 5 sn yeni soru yok; görev başına en çok 30 soru, sonrası yalnız
     kayıt. Sırada bekleyen soru 60 sn cevapsız kalırsa "cevapsız" diye kaydedilip geçilir.
