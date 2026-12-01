# Aşama 4: temel otonom uçuş (01.12.2026, simülatörde tamamlandı)

Kabul ölçütü (CLAUDE.md bölüm 7): GUIDED'da kalkış, noktaya git, bekle, eve dön, in; SITL'de 10
koşunun 10'u müdahalesiz başarılı; pilot mod değiştirince yazılım komut göndermeyi bırakır.
**Sağlandı, yalnız simülatörde.**

## Kararlar (kullanıcı, 01.12)

- 5 farklı test rotası (`routes.py`): `tek-nokta`, `dogu`, `kare`, `ucgen`, `merdiven`.
- Dönüş: GUIDED'da kalkış noktasına git, **LAND** ile in (RTL yalnız görevin adımı olabilirdi, seçilmedi).
- `--gorev` bayrağı olmadan yazılım salt okunur kalır.

## Adımlar

1. `mission.py` durum makinesi, `routes.py`, `config.yaml` `mission:` bölümü; sahte helikopterle
   birim testleri (`tests/test_mission.py`).
2. `__main__.py`: `--gorev`, `--bitince-cik`, ayar doğrulaması bekleme, Ctrl+C iptali, çıkış kodu 3
   (`tests/test_run_mission.py`).
3. Gerçek simülatör: 5 rota (`tests/sitl/test_gorev.py`).
4. Pilot üstünlüğü ve kumanda kaybı (aynı dosya).
5. 10 koşu.
6. Belgeler; `sanal_kumanda.py --hazirla` (yalnız arm + rotor) eklendi.

## Sonuçlar (simülatör; `logs/sitl-sonuclari.jsonl`)

10 koşu (5 rota × 2), hepsi başarılı, çıkış kodu 0, yalnız GUIDED/LOITER/LAND görüldü:

| Rota | Süre (sn) | En yüksek m (beklenen) | En uzak m (beklenen) |
| --- | --- | --- | --- |
| tek-nokta | 72,4 / 72,5 | 10,5 (10) | 30,6 (30) |
| dogu | 74,4 / 74,4 | 15,1 (15) | 40,7 (40) |
| kare | 92,4 / 91,4 | 10,4 (10) | 35,8 (35,4) |
| ucgen | 84,3 / 84,4 | 12,5 (12) | 30,6 (30) |
| merdiven | 99,4 / 99,3 | 20,3 (20) | 34,6-34,7 (33,5) |

- Pilot uçuşta modu LOITER'a alınca: yazılım hiç komut göndermedi, modu geri almadı, uçak
  kaldı (kayma 1,1 m, alçalma 0). Yazılım çalışmaya (heartbeat) devam etti.
- Görev sırasında kumanda kaybı: LAND 1,0 sn'de başladı, yazılım karışmadı, RTL görülmedi.

## Yazarken bulunanlar

- **Güvenlik kapısı hatası:** arm edilmiş araca bağlanınca "yerde/havada" bilgisi birkaç saniye geç
  geldiği için kapı kendini kilitliyordu; görev hiç başlamıyordu. Kapı artık bu bilgiyi 3 sn
  bekler (komut göndermez); gelmezse ya da araç havadaysa kilitlenir.
- **Çıkış = failsafe:** yazılım çıkarsa heartbeat kesilir, 5 sn sonra LAND başlar. Bu yüzden görev
  bitince ya da pilot devralınca program çıkmaz; `--bitince-cik` yalnız otomatik testler içindir.
  Operatör iptalinden sonra otomatik çıkış kapalıdır.
- **Rotor devri okunmaz:** görev, operatörün zamanlamasına (rotor devir alınca başlatma) ve 3 sn
  kesintisiz hazırlık süresine güvenir. Gerçek kartta rotor durumu okunabiliyorsa ön kontrole
  eklenmeli.
- Ayarlar uyuşmazsa ya da okunamıyorsa (bağlantı yenilendikten sonra da) görev başlamaz.

## Sınırlar

Simülatördeki helikopter bizimki değildir; gerçek GPS hatası ve rüzgâr yok; gerçek telemetri
gecikmesi yok; hiçbir şey gerçek kartla denenmedi.
