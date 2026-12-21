# Mobil robotta hareket, sensör ve enerji ortak tasarımı

*Co-Design of Robot Mobility, Sensors and Energy Systems*

> **Ders** Robot Tasarımı ve Uygulamaları · 2026–2027<br>
> **Proje alanı** Robot Design & System Optimization<br>
> **Konu** 25 · **Grup** G04<br>
> **Ortam** Python 3.10+ · Tkinter 2B simülasyon

Aynı endüstriyel teslimat görevinde diferansiyel, Ackermann ve Mecanum sürüşlerinin hangi koridor, yük, sensör ve batarya koşullarında uygun olduğunu inceliyoruz. Tek köşede **540 koşunun 272’si teslimatla tamamlandı**.

```powershell
python -m simulation --showcase
```

[Canlı sunum akışı](docs/sunum_akisi.md) · [Proje raporu (PDF)](docs/grup_04_proje_raporu.pdf) · [Deney verileri](results/batch_comparison.csv) · [Pareto grafikleri](results/batch_pareto.pdf)

![Tek köşe senaryosunun görev haritası](docs/figures/dar_kose.svg)

## İçindekiler

1. [Proje bilgileri ve ekip](#01-proje-bilgileri-ve-ekip)
2. [Amaç, problem ve kapsam](#02-amaç-problem-ve-kapsam)
3. [Yöntem ve algoritmalar](#03-yöntem-ve-algoritmalar)
4. [Yöntem seçimi ve alternatifler](#04-yöntem-seçimi-ve-alternatifler)
5. [Sistem mimarisi ve çalışma akışı](#05-sistem-mimarisi-ve-çalışma-akışı)
6. [Geliştirme araçları ve simülasyon ortamı](#06-geliştirme-araçları-ve-simülasyon-ortamı)
7. [Kurulum ve çalıştırma](#07-kurulum-ve-çalıştırma)
8. [Testler, metrikler ve sonuçlar](#08-testler-metrikler-ve-sonuçlar)
9. [Yol haritası ve ilerleme günlüğü](#09-yol-haritası-ve-ilerleme-günlüğü)
10. [Araştırma kaynakları](#10-araştırma-kaynakları)

---

## 01. Proje bilgileri ve ekip

| Üye | Öğrenci numarası |
|---|---|
| Yiğit Sağım | `032390040` |
| Yağızhan Burak Yakar | `032490052` |
| Mehmet Berke Terzi | `032490018` |
| Oğuzhan Malkoç | `032490036` |

[CV kayıt listesi](cv/README.md) · [Sunum görev paylaşımı](docs/sunum_akisi.md#konuşmacılar-ve-canlı-akış)

---

## 02. Amaç, problem ve kapsam

Bir endüstriyel tesiste yük taşıyan mobil robotun sürüş mekanizması, sensör yerleşimi ve enerji bütçesi birlikte seçilir. Projenin amacı, dar geçit genişliği, yük miktarı ve batarya bütçesi değiştiğinde bu tasarım kararlarının teslimat başarısını nasıl etkilediğini ölçmektir.

İlk demo bir diferansiyel sürüşlü robotu iki raf arasındaki koridordan geçirir. Robot yük alma istasyonuna gider, yükü taşımaya başlar ve teslim alanında bırakır. Görsel pencere robotun konumunu, yönünü, yükü ve görev durumunu gösterir. Görselsiz çalışma aynı adımları CSV olarak kaydedebilir.

Dar köşe senaryosunda diferansiyel, Ackermann ve Mecanum sürüşleri aynı 90° koridorda karşılaştırılır. Koridor genişliği değiştiğinde istasyonlar ve başlangıç pozu sabit kalır.

### Senaryolar

| Harita | Görev ve inceleme |
|---|---|
| **Tek köşe** (`corner`) | Aynı başlangıç ve istasyonlarla 90° dönüş. Koridor genişliği, yük, sensör düzeni ve batarya bütçesi taranır. 540 koşuluk deney bu haritayı kullanır. |
| **S-koridor** (`s_corridor`) | Arka arkaya sol ve sağ dönüşler. Tek köşedeki bulguların farklı bir yerleşimde nasıl değiştiği gözlemlenir. |
| **T-kavşak** (`t_junction`) | Sağ koldan çıkan hareketli araba kavşaktan geçer. Engel algılanınca robot durup yol verir ve araç 1 s boyunca görünmeyince devam eder. |

---

## 03. Yöntem ve algoritmalar

| Bileşen | Model veya algoritma | Uygulama |
|---|---|---|
| Diferansiyel sürüş | İki tekerlekte hız eşlemesi. Gövde ara noktaya döner, sonra ileri gider. | [robot.py](src/robot.py) |
| Ackermann sürüşü | Arka aks referanslı kinematik bisiklet modeli. Uygun köşede tek ileri yay, arka görüş etkinken dar köşede ileri ve geri yay dizisi. | [robot.py](src/robot.py) · [simulator.py](src/simulator.py) |
| Mecanum sürüşü | X düzenli dört tekerleğin ileri ve ters kinematiği. Dar köşede gövde yönü korunarak yana geçilir. | [robot.py](src/robot.py) |
| Hareket ve çarpışma | 0,05 s sabit zaman adımı, 0,50 m/s² ivme sınırı, 0,70 m/s yüksüz hız sınırı ve 0,28 m yarıçaplı süpürülen gövde. | [simulator.py](src/simulator.py) · [geometry.py](src/geometry.py) |
| Sensör | 90° görüş, 2,50 m menzil ve 1° aralıklı ışın tarama. Duvar ve engel ilk isabette ışını keser. | [sensors.py](src/sensors.py) |
| Enerji ve aktüatör | Taban güç, yuvarlanma, hızlanma ve sürüşe özgü hareket kayıpları. Sensör ve işlemci ayrı sayılır, tepe tork tahrik motoru başına hesaplanır. | [energy.py](src/energy.py) |
| Deney analizi | Tam faktöriyel tarama. Başarılı koşular arasında süre–enerji ve süre–enerji–maliyet–kör açı Pareto karşılaştırmaları. | [experiments.py](simulation/experiments.py) |

<details>
<summary>Kinematik ve enerji denklemleri</summary>

Poz q = (x, y, θ), gövde hızları ileri v, yanal vᵧ ve açısal ω ile 0,05 s adımlarla güncellenir:

$$\dot{x} = v\cos\theta - v_y\sin\theta,\qquad \dot{y} = v\sin\theta + v_y\cos\theta,\qquad \dot{\theta} = \omega$$

| Sürüş | Kinematik | Parametreler |
|---|---|---|
| Diferansiyel | $\omega_{L,R} = \dfrac{v \mp \omega W/2}{r}$, $v_y = 0$ | r = 0,09 m, W = 0,42 m, tekerlek ≤ 9 rad/s |
| Ackermann | $\omega = \dfrac{v}{L}\tan\delta$, $R_{\min} = \dfrac{L}{\tan\delta_{\max}}$ | L = 0,24 m, δmax = 15° → Rmin ≈ 0,896 m |
| Mecanum | $r\,\omega_{FL} = v - v_y - k\omega$, $r\,\omega_{FR} = v + v_y + k\omega$, $r\,\omega_{RL} = v + v_y - k\omega$, $r\,\omega_{RR} = v - v_y + k\omega$, $k = l_x + l_y$ | r = 0,09 m, lx = ly = 0,15 m, tekerlek ≤ 9 rad/s |

Hareket enerjisi her adımda taban güç, yuvarlanma işi ve hızlanma işinden oluşur. Sensör enerjisi açık sensör sayısıyla orantılıdır. İşlemcinin sabit gücüne sensör başına ek güç eklenir.

$$E_{\text{hareket}} = P_0\,\Delta t + \frac{C_{rr}\,m\,g\,(d + (k_y - 1)\,d_y + k_\theta\,|\Delta\theta|) + \max\!\big(0, \tfrac12 m (v_2^2 - v_1^2)\big)}{\eta}$$

$$E_{\text{sensör}} = n\,P_s\,\Delta t,\qquad E_{\text{işlemci}} = \mathbf{1}_{n>0}(P_c + n\,P_{c,s})\,\Delta t,\qquad \tau_{\text{tepe}} = \max \frac{F\,r}{\eta\,N_{\text{motor}}}$$

Toplam kütle gövde (18 kg), sensörler (tanesi 0,30 kg), sensör varsa işlemci (0,40 kg) ve taşınan yükten oluşur. P₀ = 6 W, Crr = 0,035, Pₛ = 1,5 W, P_c = 1 W ve P_c,s = 0,5 W alınır. Verim η, dönüş katsayısı k_θ (m/rad) ve Mecanum'un yanal çarpanı k_y sürüşe göre `src/energy.py` içindeki `PROFILES` tablosundadır. Yük alındıktan sonra hız üst sınırı $\sqrt{m_0/(m_0+m_{\text{yük}})}$ ile çarpılır.

</details>

---

## 04. Yöntem seçimi ve alternatifler

| Tasarım kararı | Gerekçe ve sınır |
|---|---|
| **Diferansiyel** | İki motor ve yerinde dönüş, dar köşede esneklik sağlar. Ara noktada yön almak süre ve enerjiye eklenir. |
| **Ackermann** | Dönüş yarıçapı `L / tan(δmax)` ile sınırlı. 0,24 m dingil mesafesi ve 15° direksiyon sınırıyla yaklaşık 0,896 m yarıçap elde edilir. Arka görüş, kontrolcünün geri manevraya izin vermesini sağlar. |
| **Mecanum** | Yana geçiş dönüş beklemesini azaltır. Model, dört motor ve makaralı tekerleklerin etkisini ayrı verim ve yanal kayıp katsayısıyla temsil eder. |
| **Sensör yerleşimi** | Ön sensörün düşük güç ve maliyeti ile yan ve arka görüşün görev katkısı karşılaştırılır. Batarya hesabına sensörlerin gücü ve işlemci eklenir. |
| **Parametrik, deterministik deney** | Aynı koşulda bir tasarımı değiştirerek farkı izlemek ve CSV sonuçlarını yeniden üretmek mümkündür. |

Sürüş verimleri, güçler ve maliyetler simülasyon varsayımlarıdır. Zemin kayması, batarya gerilim eğrisi ve fren enerjisi geri kazanımı model kapsamının dışındadır. Ackermann’ın geri manevrası seçilen ileri–geri yay stratejisine göre değerlendirilir.

---

## 05. Sistem mimarisi ve çalışma akışı

```mermaid
flowchart TD
    A["Harita ve görev parametreleri"] --> B["Sabit zaman adımı"]
    B --> C["Görev durumuna göre hareket veya bekleme"]
    C --> D{"Ayak izi çarpışıyor mu?"}
    D -->|Evet| H["Çarpışma kaydı ve duruş"]
    D -->|Hayır| E{"Enerji adım için yeterli mi?"}
    E -->|Hayır| I["Batarya sınırında duruş"]
    E -->|Evet| F["Poz, yük alımı veya teslimatı güncelle"]
    F --> G["Sensör taraması"]
    G -->|Sabit engel| J["Algılama ve duruş"]
    G -->|Hareketli engel| K["Yol ver ve görüşü yeniden kontrol et"]
    G -->|Görev sürüyor| B
    K --> B
    F --> L["Arayüz, CSV ve deney özeti"]
```

### Depo yapısı

```text
robotik/
├── src/                     # Kinematik, senaryo, sensör, enerji ve simülasyon adımları
├── simulation/              # Komut satırı, sunum penceresi ve deney çalıştırıcıları
├── tests/                   # Otomatik doğrulama ve regresyon testleri
├── docs/                    # Proje raporu, sunum akışı, diyagram ve görseller
├── results/                 # CSV çıktıları ve Pareto grafikleri
├── references/              # Akademik kaynakça ve BibTeX
├── cv/                      # Grup üyelerinin CV kayıt listesi
├── assets/                  # Görsel ve veri kaynakları için ayrılan alan
├── requirements.txt        # İsteğe bağlı Pillow
└── requirements-plot.txt   # Pareto PDF üretimi için ReportLab
```

---

## 06. Geliştirme araçları ve simülasyon ortamı

| Araç | Kullanım |
|---|---|
| Python 3.10+ | Deterministik adım motoru, komut satırı ve `unittest` |
| Tkinter | Canlı karşılaştırmalar, ayar paneli ve deney görünümleri |
| Pillow | İsteğe bağlı depo görünümü ve sensörlerin oluşturduğu yerel harita |
| ReportLab | İsteğe bağlı vektör Pareto PDF üretimi |

### Canlı sunum ve kısayollar

| Grup | Tuş | Gösterim |
|---|---|---|
| Koridor ve yük | **1–2** | Üç sürüşü 0,75 ve 1,00 m koridorda yan yana karşılaştır. |
| Koridor ve yük | **3** | 2. sahnenin koşullarında yükü 25 kg'a çıkar ve batarya sınırında hangi robotun teslim edebildiğini göster. |
| Sensörler ve manevra | **4** | T-kavşakta yandan gelen aracı ve iki sensör düzeninin yol verme sonuçlarını göster. |
| Sensörler ve manevra | **5–6** | Yan görüşün enerji bedelini ve arka görüşle geri manevrayı göster. |
| Art arda teslimat | **7** | İlk yük bırakıldıktan sonra yük alma noktasına boş dönüş süresini karşılaştır. |
| Sonuç ekranları | **8, 9, Ö** | Pareto grafiği, 120 mWh sonuç haritası ve hangi görevde hangi sürüşün tercih edileceğini anlatan kapanış. |

Grup başlıklarına tıklayarak senaryoları açıp kapatabilirsiniz. Sayı tuşu sahneyi ve grubunu açar. **4** T-kavşakta, diğer hazır sahneler dar köşe haritasında başlar. **H** ile açık sahnenin haritasını değiştirebilirsiniz.

**Koşulları değiştir** panelinde sürüş, harita, genişlik, yük, sensör, batarya ve engel ayarlanabilir. **Gelişmiş enerji varsayımları** taban gücü ve sensör gücünü değiştirir; standart değerlerin dışındaki koşular arayüzde işaretlenir. **Uygula → Başlat** yeni koşuyu yürütür.

**Boşluk** başlatır veya duraklatır. **R** koşuyu yeniden başlatır. Hız düğmesi oynatmayı **8×**'e kadar hızlandırır. **H** haritayı, **G** depo/şema görünümünü, **E** sensör tabanlı **Robotun gözü** panelini değiştirir. **F11** tam ekranı açar. [Ayrıntılı sunum akışı ve yedek görseller](docs/sunum_akisi.md)

---

## 07. Kurulum ve çalıştırma

Python 3.10 veya üzeri gerekir. Demo Python 3.14 ile doğrulandı. Simülasyon için harici Python paketi gerekmez. Gerçekçi harita görünümü isteğe bağlı olarak Pillow kullanır (`pip install -r requirements.txt`); Pillow yoksa pencere şema görünümüyle çalışır. Görsel pencere için Python kurulumunda Tk/Tkinter bulunmalıdır. Bunu `python -m tkinter` komutuyla kontrol edebilirsiniz.

Güncel GitHub dalını almak ve sunum modunu başlatmak için:

```powershell
git clone https://github.com/berketerz/Co-Design-of-Robot-Mobility-Sensors-and-Energy-Systems.git
cd Co-Design-of-Robot-Mobility-Sensors-and-Energy-Systems
python -m simulation --showcase
```

Aşağıdaki komutlar da proje kökünden çalıştırılır:

```powershell
# Pencere olmadan çalıştır ve ölçümleri kaydet
python -m simulation --headless --output results/demo.csv
```

Tek koşuda `--output` kullanılırsa CSV simülasyon tamamlandığında yazılır.

### Dar köşe deneyi

```powershell
# Üç robotu verilen her koridor genişliğinde çalıştır ve karşılaştır
python -m simulation --compare --widths 0.50 0.75 0.90 1.00 1.30 --output results/corner_comparison.csv

# Mecanum'un gövdesini döndürmeden köşeyi geçtiğini izle
python -m simulation --scenario corner --drive mecanum --width 0.75
```

`--compare` pencere açmadan çalışır ve `--widths` verilmediğinde örnekteki beş genişliği dener. Genişlikleri metre cinsinden noktalı ondalık biçimde girin. Tek koşuda `--drive differential`, `--drive ackermann` veya `--drive mecanum` seçilebilir. `--width` verilmediğinde dar köşe 1 m genişliğindedir. Aynı komutlar `--scenario s_corridor` ile S-koridorda, `--scenario t_junction` ile T-kavşakta çalışır; örneğin `python -m simulation --compare --scenario t_junction`. Genişlik S-koridorda en çok 2 m, T-kavşakta en çok 3 m olabilir.

### Sensör yerleşimi deneyi

```powershell
# Dört sensör düzenini aynı 1 m dar köşede karşılaştır
python -m simulation --compare-sensors --output results/sensor_comparison.csv

# Her düzeni ayrı pencerede izle
python -m simulation --scenario corner --sensors front
python -m simulation --scenario corner --sensors front-sides

# T-kavşakta yandan gelen araç ve yol verme
python -m simulation --scenario t_junction --sensors front-sides
```

`--sensors` için `front`, `front-rear`, `front-sides` ve `all-round` seçilebilir. Varsayılan koşuda diferansiyel robot kullanılır. Tüm düzenlerde 6,50. saniyede köşenin çıkış kolunda aynı engel belirir. Yeşil alan sensör ışınlarının eriştiği bölgeyi, kahverengi tarama robotun yakınında kalan kör bölgeyi gösterir. Engel belirdiğinde kırmızı olarak çizilir. İlk algılamada robot durur ve pencere zamanı ve algılayan sensörü gösterir.

### Yük ve enerji deneyi

```powershell
# Üç sürüş modelini üç farklı yükle karşılaştır
python -m simulation --compare-energy --loads 0 10 25 --battery-wh 0.12 --output results/energy_comparison.csv

# Batarya ve tüketim değerlerini görsel olarak izle
python -m simulation --drive mecanum --load-kg 10 --battery-wh 0.12
```

Enerji deneyinde aynı 1 m dar köşe, istasyonlar ve başlangıç pozu kullanılır. Teslimat başarısını enerji bütçesine göre ölçmek için zamanlı engel kapalıdır. Varsayılan ön, sol ve sağ sensörler ile işlemci tüm koşularda açıktır. `--sensors front` ile yalnız ön sensör, `--width` ile başka bir koridor genişliği seçilebilir. `--loads` ve `--battery-wh` verilmediğinde komut örnekteki değerleri kullanır. Tabloda hareket, sensör ve işlemci enerjisi ile tepe tekerlek torku ayrı sütunlardadır.

### Görev yoğunluğu deneyi

```powershell
# 1 Wh ile kaç teslimat yapılabildiğini ölç (en çok 20 tur, 10 kg)
python -m simulation --compare-trips --output results/trip_comparison.csv
```

Art arda teslimat koşusunda robot yük alma istasyonuna dönüp yeni yük alır. Diferansiyel ve Mecanum dönüşte yeniden yön alır; Ackermann aynı yolu geri giderek döner ve bunun için arka sensöre ihtiyaç duyar. Arka sensörü olmayan Ackermann ilk teslimattan sonra `needs_rear_sensor` durumuyla durur.

### Toplu deney ve Pareto grafiği

```powershell
# PDF grafiği için gereken paket
python -m pip install -r requirements-plot.txt

# 540 koşu, iki CSV ve her batarya bütçesi için bir grafik sayfası
python -m simulation --batch --output results/batch_comparison.csv --pareto results/batch_pareto.pdf
```

Varsayılan matris beş genişlik (0,50, 0,75, 0,90, 1,00 ve 1,30 m), üç yük (0, 10 ve 25 kg), dört sensör düzeni (ön, ön + arka, ön + yan, dört yön), üç kullanılabilir batarya bütçesi (0,100, 0,120 ve 0,150 Wh) ve üç sürüş modelinin tüm birleşimlerini içerir. `--widths`, `--loads`, `--sensor-layouts` ve `--battery-budgets` seçenekleriyle değerler değiştirilebilir. `--pareto` seçeneği olmadan CSV dosyalarını üretmek için ek paket gerekmez.

[Koşu CSV’si](results/batch_comparison.csv) her deney için teslimat, süre, mesafe, hareket, sensör ve işlemci tüketimi, toplam kütle, tepe tork, platform maliyeti, kör açı, geri manevra sayısı, kalan batarya ve iki Pareto işaretini içerir. `pareto` süre ve enerjiye, `pareto_codesign` süre, enerji, platform maliyeti ve kör açıya göre hesaplanır. [Başarı özeti](results/batch_comparison_summary.csv) model başına genel sonucu ve her parametre düzeyi için teslimat ve başarısızlık sayılarını verir. Çıktı dosyası değiştirildiğinde özet aynı klasöre `_summary.csv` son ekiyle yazılır.

### Testler

```powershell
python -m unittest discover -s tests -v
```

---

## 08. Testler, metrikler ve sonuçlar

### İlk demo ve dar köşe

| Senaryo | Görev sonucu | Simülasyon süresi | Gidilen yol |
|---|---|---:|---:|
| İki raf arasından tek yük teslimatı | Teslim edildi | 23,85 s | 11,21 m |

[Örnek koşunun CSV çıktısı](results/demo.csv), her adım için zaman, poz, tekerlek hızları, kat edilen mesafe ve görev durumunu gösterir. Başarılı koşuda `pickup` olayı `delivery` olayından önce görünür ve son satırın durumu `delivered` olur. Süre veya çarpışma sınırına ulaşan görselsiz koşu, başarısızlık durumunu CSV'ye yazar ve sıfırdan farklı bir çıkış kodu döndürür.

| Koridor | Diferansiyel · sonuç / süre / yol | Ackermann · sonuç / süre / yol | Mecanum · sonuç / süre / yol |
|---:|---|---|---|
| 0,50 m | Başlayamadı / 0,00 s / 0,00 m | Başlayamadı / 0,00 s / 0,00 m | Başlayamadı / 0,00 s / 0,00 m |
| 0,75 m | Teslim / 17,05 s / 8,60 m | Köşede durdu / 8,90 s / 4,50 m | Teslim / 16,15 s / 8,60 m |
| 0,90 m | Teslim / 17,05 s / 8,60 m | Köşede durdu / 9,15 s / 4,68 m | Teslim / 16,15 s / 8,60 m |
| 1,00 m | Teslim / 17,05 s / 8,60 m | Teslim / 14,80 s / 8,22 m | Teslim / 16,15 s / 8,60 m |
| 1,30 m | Teslim / 17,05 s / 8,60 m | Teslim / 14,80 s / 8,22 m | Teslim / 16,15 s / 8,60 m |

Bu tablo sensörsüz koşuyu gösterir. Model, arka görüş olmadan geri manevraya izin vermediği için Ackermann 0,75 ve 0,90 m'de köşede durur. Arka sensörle aynı robot 0,75 m'de 4 yön değişimiyle 23,90 s'de teslim eder.

[Dar köşe karşılaştırma CSV’si](results/corner_comparison.csv) her genişlik ve model için bir satır içerir. Başarısız koşularda zaman ve mesafe simülasyonun durduğu ana kadardır. Toplu komut, başaramayan tasarımları sonuç olarak kaydeder ve karşılaştırmayı sürdürür.

### Sensör yerleşimi

| Sensör düzeni | İlk algılama | Engel belirdikten sonra | Algılayan sensör |
|---|---:|---:|---|
| Ön | 10,15 s | 3,65 s | Ön |
| Ön + arka | 10,15 s | 3,65 s | Ön |
| Ön + sol + sağ | 8,00 s | 1,50 s | Sol |
| Dört yön | 8,00 s | 1,50 s | Sol |

[Sensör karşılaştırma CSV’si](results/sensor_comparison.csv), 1 m genişlikteki tek köşede 6,50 s’de beliren sabit engeli karşılaştırır. Yan sensör engeli ön sensörden 2,15 s önce görür. Ön sensör, robot köşede dönüp engel görüş alanına girince algılar. Zamanlar 0,05 s örnekleme aralığına bağlıdır. Model, sensör gürültüsünü veya gecikmesini içermez.

**T-kavşak ek deneyi.** Canlı sunumda **4** doğrudan bu sahneyi açar. Yalnız ön sensörlü koşuda araba **9,95 s’de** robota çarpar. Ön ve yan sensörlü robot aracı **8,05 s’de** algılar, **7,75 s** bekler ve **25,00 s’de** teslim eder.

### Yük ve enerji

[Yük ve enerji karşılaştırma CSV’si](results/energy_comparison.csv) dokuz koşu için hareket, sensör ve işlemci tüketimini, tepe torku, kalan bataryayı ve teslimat sonucunu ayrı ayrı içerir. 120 mWh ile 0 ve 10 kg'da üç sürüş de teslim etti. 25 kg'da yalnız Ackermann teslim etti; tek tahrik motoru 4,34 N·m ile en yüksek torku istedi. Diferansiyel ve Mecanum enerji sınırında durdu. Başarısız koşulardaki tüketim, durma anına kadarki değerdir.

**2. ve 3. sunum sahneleri** aynı 1,00 m koridoru, 120 mWh batarya bütçesini ve ön + yan sensör düzenini kullanır. Yüksüzken üç robot da teslim eder. Yük 25 kg'a çıktığında Mecanum ve diferansiyel bir sonraki simülasyon adımına yetecek enerji kalmadığında durur. Ackermann tek tahrik motorunda en yüksek tepe torkunu ister ve teslimatı 0,42 mWh payla tamamlar.

| Sürüş, 25 kg | Sonuç | Süre | Toplam enerji | Kalan batarya | Tepe tork |
|---|---|---:|---:|---:|---:|
| Diferansiyel | Batarya sınırında durdu | 19,80 s | 119,87 mWh | 0,13 mWh | 2,30 N·m |
| Ackermann | Teslim etti | 19,90 s | 119,58 mWh | 0,42 mWh | 4,34 N·m |
| Mecanum | Batarya sınırında durdu | 17,25 s | 119,89 mWh | 0,11 mWh | 1,61 N·m |

### 540 koşuluk deney matrisi

Matris tek köşede **3 sürüş × 5 genişlik × 3 yük × 4 sensör düzeni × 3 batarya bütçesi** içerir. Her birleşim bir deterministik koşudur. T-kavşak ve S-koridor sonuçları ayrı deneylerdir.

| Sürüş | 100 mWh | 120 mWh | 150 mWh | Toplam |
|---|---:|---:|---:|---:|
| Diferansiyel | 24/60 | 36/60 | 48/60 | 108/180 · %60,00 |
| Ackermann | 17/60 | 26/60 | 33/60 | 76/180 · %42,22 |
| Mecanum | 16/60 | 28/60 | 44/60 | 88/180 · %48,89 |
| **Tüm sürüşler** | **57/180** | **90/180** | **125/180** | **272/540 · %50,37** |

### Art arda teslimat

| Görev yoğunluğu (1 Wh, 10 kg) | Diferansiyel | Ackermann | Mecanum |
|---|---:|---:|---:|
| 0,75 m · ön | 7 | 0 (köşede durdu) | 7 |
| 0,75 m · ön + arka | 6 | 5 (49 yön değişimi) | 6 |
| 1,00 m · ön | 7 | 1 (arka sensör yok) | 7 |
| 1,00 m · ön + arka | 6 | **8** | 6 |

### Süre, enerji ve Pareto sınırı

![120 mWh bütçe için süre ve enerji Pareto grafiği](docs/figures/pareto_120mwh.png)

[Pareto grafiğinde](results/batch_pareto.pdf) her panel sabit bir genişlik, yük ve batarya bütçesindeki tasarımları karşılaştırır. Noktalar başarılı teslimatları gösterir. Bir noktanın Pareto sınırına girebilmesi için aynı panelde hem en az onun kadar hızlı hem en az onun kadar az enerji harcayan ve bunlardan birinde kesin iyileşme sağlayan başka bir koşu bulunmamalıdır. Eksenler paneller arasında aynıdır. Dolu işaretler Pareto sınırını, kesikli çizgi aynı paneldeki birden fazla sınır noktasını gösterir.

Örneğin 120 mWh bütçe, 0,75 m koridor, 0 kg yük ve ön sensörle diferansiyel sürüş 17,05 s ve 70,05 mWh, Mecanum ise 16,15 s ve 76,58 mWh ile teslim etti. İkisi de süre–enerji sınırındadır. Bu sınırda yalnız ön sensörlü tasarımlar kalır, çünkü engelsiz koşuda ek sensörün yalnız bedeli görünür. Platform maliyeti ve kör açı da hedef olarak eklendiğinde (`pareto_codesign`) 540 koşudan 174'ü sınırdadır: ek sensörler maliyeti ve enerjiyi artırır ama kör açıyı 270°'den 0°'ye indirir. Fiyatlar: diferansiyel 1200 $, Ackermann 1100 $, Mecanum 1900 $ gövde; sensör 180 $; işlemci 120 $.

### Deney dosyaları

| Dosya | İçerik |
|---|---|
| [batch_comparison.csv](results/batch_comparison.csv) | Teslimat, süre, mesafe, hareket/sensör/işlemci enerjisi, kalan batarya, tepe tork, kütle, maliyet, kör açı ve Pareto işaretleri |
| [batch_comparison_summary.csv](results/batch_comparison_summary.csv) | Sürüş ve faktör düzeyine göre başarı ve durma nedenleri |
| [batch_pareto.pdf](results/batch_pareto.pdf) | 100, 120 ve 150 mWh için grafiğin tam ölçekli sayfaları |
| [trip_comparison.csv](results/trip_comparison.csv) | Art arda teslimat ve geri manevra sonuçları |

Kinematik, çarpışma, sensör algılama, enerji hesabı, geri manevra, görev yoğunluğu ve Pareto sınıflandırması `tests/` altında doğrulanır.

---

## 09. Yol haritası ve ilerleme günlüğü

- [x] İlk çalışan diferansiyel teslimat demosu.
- [x] Üç sürüş modeli, parametrik koridor ve dört sensör düzeni.
- [x] Yük, enerji, işlemci, aktüatör tepe torku ve geri manevra.
- [x] 540 koşuluk deney, Pareto analizi ve teknik Markdown raporu.
- [x] S-koridor, T-kavşak ve hareketli engelde yol verme.
- [x] 540 koşuluk sonuçları, güncel kaynakçayı ve T-kavşak karşılaştırmasını PDF raporuna aktarma.
- [ ] S-koridor deney sonuçlarını rapora ekleme.

### İlerleme günlüğü

| Tarih | Yapılan çalışma | Mevcut durum / sorun | Sonraki adım |
|---|---|---|---|
| 2026-12-19 | Depo yapısı, diferansiyel sürüş modeli, ilk 2B teslimat ve CSV çıktısı hazırlandı. | Demo yükü alıyor ve teslim ediyor. Koridor rotası sabit. | Aynı haritaya Ackermann modelini eklemek. |
| 2026-12-19 | Ayarlanabilir dar köşe, Ackermann modeli ve toplu deney eklendi. | Beş genişlikte on koşu kaydedildi. Sonuçlar ileri Ackermann manevrasını yansıtıyor. | Mecanum modelini aynı deneye eklemek. |
| 2026-12-19 | Mecanum modeli ve kinematik testleri eklendi. | Üç model ve beş genişlik için 15 koşu doğrulandı. | Sensör görüş alanını ve yerleşimlerini modellemek. |
| 2026-12-19 | Duvarlarla sınırlanan sensör görüşü, kör bölge ve zamanlı engel eklendi. | 1 m dar köşede yan sensör engeli 1,15 s önce algıladı. | Yük ve enerji bütçesini modellemek. |
| 2026-12-19 | Yük, enerji bütçesi ve üç sürüşü karşılaştıran toplu deney eklendi. | Dokuz koşuda hareket ve sensör tüketimi ayrı kaydedildi. | Enerji varsayımlarının sonuçlara etkisini karşılaştırmak. |
| 2026-12-19 | Beş faktörle 270 koşuluk matris ve Pareto grafiği oluşturuldu. | 120 teslimat için süre ve enerji sonuçları karşılaştırıldı. | Bulguları ve model varsayımlarını proje raporuna aktarmak. |
| 2026-12-20 | Katalog kapsamına göre proje raporu ve kaynakça hazırlandı. | 270 koşunun tablosu ve üç Pareto grafiği rapora eklendi. | Teslim öncesinde depo bağlantısını ve grup kayıtlarını kontrol etmek. |
| 2026-12-20 | İvme, tepe tork, işlemci, sensör kütlesi ve maliyeti, arka sensör, Ackermann geri manevrası ve görev yoğunluğu eklendi. | Matris 540 koşuya çıktı, 272 teslimat. 1 Wh ile arka sensörlü Ackermann 8 teslimatla öne geçti. | Raporun PDF sürümünü yeni sonuçlarla güncellemek. |
| 2026-12-20 | Gerçekçi depo görünümü, Robotun gözü paneli, S-koridor ve T-kavşak haritaları, T-kavşakta hareketli engel ve yol verme, Pareto ve sonuç haritası sayfalarına okuma notları eklendi. | T-kavşak 4. sahnede yan sensörlü robot arabaya yol verip 25,00 s'de teslim ediyor; yalnız ön sensörlü robota araba 9,95 s'de çarpıyor. Tek köşe sonuçları değişmedi. | S-koridor ve T-kavşak sonuçlarını rapora eklemek. |
| 2026-12-21 | Proje raporunun kaynakçası ve PDF sürümü güncellendi. | 540 koşunun sonuçları, 272 başarılı teslimat, üç batarya bütçesinin Pareto grafikleri ve T-kavşak karşılaştırması PDF'de yer alıyor. | S-koridor deney sonuçlarını rapora eklemek. |
| 2026-12-21 | Hazır sahneler koridor ve yük, sensörler ve manevra, art arda teslimat başlıklarında gruplandı. | Gruplar açılıp kapanıyor. 4. sahne doğrudan hareketli araçlı T-kavşakta açılıyor. | Yüksüz ve ağır yüklü koşuları aynı batarya bütçesiyle karşılaştırmak. |
| 2026-12-21 | 2. ve 3. sahneler arasında yalnız yükü değiştiren canlı karşılaştırma hazırlandı. | 1,00 m ve 120 mWh ile yüksüzken üç robot da teslim ediyor. 25 kg'da diferansiyel ve Mecanum batarya sınırında duruyor. Ackermann 0,42 mWh payla teslim ediyor. | Kapanışta sürüş seçiminin görev koşullarıyla ilişkisini anlatmak. |
| 2026-12-21 | Özet ekranı ve kapanış konuşması sadeleştirildi. | Özet, üç sürüş tipinin hangi durumda seçileceğini açıklıyor ve sürüş, sensör ve bataryanın göreve göre birlikte seçilmesi fikrini vurguluyor. Ekran dört pencere boyutunda doğrulandı, 55 test geçti. | Canlı sunum akışını projektörde prova etmek. |
| 2026-12-21 | 7. sahnede ilk teslimattan sonraki boş dönüş ayrı ölçüm olarak gösterildi. | Üç robot da iki teslimatı tamamlıyor. Boş dönüş Ackermann'da 11,65 s, Mecanum'da 13,45 s ve diferansiyelde 16,10 s sürüyor. | İkinci teslimat sorusu gelirse boş dönüş farkını canlı gösterimde işaret etmek. |
| 2026-12-21 | Sunum moduna 8× oynatma hızı eklendi. | Uzun sahneler ekranda daha kısa sürede tamamlanıyor. Deney süreleri ve sonuçları aynı kalıyor. | 7. sahneyi sunum bilgisayarında 8× hızla prova etmek. |

---

## 10. Araştırma kaynakları

| Kaynak | Projede dayanak olduğu bölüm |
|---|---|
| Robot Tasarımı ve Uygulamaları Proje Kataloğu ve GitHub Rehberi | Konu 25, kapsam ve teslim düzeni |
| [Lynch ve Park, Modern Robotics](https://modernrobotics.northwestern.edu/chapters/chapter13/) | Tekerlekli robotların kinematiği |
| [Snider, Automatic Steering Methods](https://publications.ri.cmu.edu/storage/publications/pub_files/2009/2/Automatic_Steering_Methods_for_Autonomous_Automobile_Path_Tracking.pdf#page=25) | Ackermann bisiklet modeli |
| [Thrun, Burgard ve Fox, Probabilistic Robotics](https://mitpress.mit.edu/9780262201629/probabilistic-robotics/) | Işın tabanlı mesafe sensörü modeli |
| [MathWorks, Rolling Resistance](https://www.mathworks.com/help/sdl/ref/rollingresistance.html) ve [Oriental Motor, Motor Sizing Calculations](https://www.orientalmotor.com/technology/motor-sizing-calculations.html) | Yuvarlanma direnci ve aktüatör ön boyutlandırması |
| [Deb ve çalışma arkadaşları, NSGA-II](https://doi.org/10.1109/4235.996017) | Pareto baskınlığı kavramı |
| [Censi, Co-Design Problems](https://doi.org/10.1109/LRA.2016.2535127) | Sürüş, algılama ve kaynak bütçesini birlikte değerlendirme |
| [Kaveti ve çalışma arkadaşları, OASIS](https://doi.org/10.1109/ICRA57147.2024.10611644) | Sensör yerleşimi optimizasyonunda literatür karşılaştırması |

[Kod dosyalarıyla eşleştirilmiş kaynakça ve BibTeX](references/README.md) · [Markdown raporu](docs/proje_raporu.md) · [PDF raporu](docs/grup_04_proje_raporu.pdf)
