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
.\sitl\baslat.ps1           # ayrı pencerede; pencere kapanınca durur
.\sitl\baslat.ps1 -Yeni     # simüle edilen kartın ayarlarını sıfırlayarak
```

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
3. LOITER modunda gaz stick'ini kaldırarak istenen irtifaya çıkar, gazı ortaya alıp bekler.
4. LAND moduna geçer; yere inince interlock kapatılır ve stick ile disarm edilir.

```powershell
.\sitl\baslat.ps1
.\.venv\Scripts\python.exe tools\sanal_kumanda.py                         # 10 m, 20 sn, 1 uçuş
.\.venv\Scripts\python.exe tools\sanal_kumanda.py --irtifa 15 --bekle 30 --tekrar 10
```

Güvenlik: araç yalnızca `tcp:127.0.0.1:<port>` adresine bağlanır ve bağlandığı aracın simülatör
olduğunu `SIM_SPEEDUP` parametresiyle denetler; değilse parametre sorgusu dışında hiçbir şey
göndermeden `2` koduyla çıkar. Görev yazılımı bu aracı kullanmaz.

Çıkış kodları: `0` bütün uçuşlar başarılı, `1` en az bir uçuş başarısız (araç inmeye çalışır), `2`
bağlantı ya da güvenlik reddi.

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
.\.venv\Scripts\python.exe -m ruff check tools tests
.\.venv\Scripts\python.exe -m ruff format --check tools tests
.\.venv\Scripts\python.exe -m mypy
.\.venv\Scripts\python.exe -m pytest
```

Testler simülatör istemez: `tests/test_sanal_kumanda.py` küçük bir sahte helikopter kullanır.

## Bilinen sınırlar

- Simülatördeki helikopter ArduPilot'un varsayılan modelidir, bizim helikopterimiz değildir.
- Simülatörde kumanda kaybı failsafe'i şu an **RTL** (varsayılan). Yarışma şartı kontrollü iniş
  (LAND); Aşama 3'te değiştirilecek.
- Başlangıç konumu ArduPilot'un test sahasıdır (Canberra); gerçek uçuş alanı belli olunca değişir.
