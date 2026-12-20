# Mobil robotta hareket, sensör ve enerji ortak tasarımı

Robot Tasarımı ve Uygulamaları · 2026–2027 · Grup 4 (G04) · Konu 25

Katalog başlığı *Co-Design of Robot Mobility, Sensors and Energy Systems*.

Kayıtlı grup üyeleri: Yiğit Sağım, Yağızhan Burak Yakar, Mehmet Berke Terzi ve Oğuzhan Malkoç.

## Amaç ve kapsam

Bir endüstriyel tesiste yük taşıyan mobil robotun sürüş mekanizması, sensör yerleşimi ve enerji bütçesi birlikte seçilir. Projenin amacı, dar geçit genişliği, yük miktarı ve batarya bütçesi değiştiğinde bu tasarım kararlarının teslimat başarısını nasıl etkilediğini ölçmektir.

İlk demo bir diferansiyel sürüşlü robotu iki raf arasındaki koridordan geçirir. Robot yük alma istasyonuna gider, yükü taşımaya başlar ve teslim alanında bırakır. Görsel pencere robotun konumunu, yönünü, yükü ve görev durumunu gösterir. Görselsiz çalışma aynı adımları CSV olarak kaydedebilir.

Dar köşe senaryosunda diferansiyel, Ackermann ve Mecanum sürüşleri aynı 90° koridorda karşılaştırılır. Koridor genişliği değiştiğinde istasyonlar ve başlangıç pozu sabit kalır.

İkinci harita **S-koridor**dur: robot önce sola, sonra sağa döner ve teslimat ikinci köşenin ardındadır. Rota daha uzundur ve her iki yöne dönüş gerektirir. Bu harita, tek köşede bulunan sonuçların başka bir yerleşimde de geçerli olup olmadığını sınar. Üçüncü harita **T-kavşak**tır: koridor kavşakta ikiye ayrılır ve robot sola döner. Bu haritanın zamanlı engeli hareketlidir: sağ koldan çıkan bir araba 0,5 m/s ile kavşaktan geçer ve robotun gideceği koldan haritayı terk eder. Robot hareketli bir engeli görünce yol verir: durur, sensörleri 1 s boyunca aracı görmeyince devam eder. Sabit engel ise eskisi gibi koşuyu bitirir. Yan sensörlü robot arabayı kavşağa girmeden görür, yol verir ve teslim eder; yalnız ön sensörlü robot yandan geleni görmez ve araba ona çarpar. Engeli kullanmayan sahnelerde T-kavşak sonuçları tek köşeye çok yakındır. Raporun 540 koşusu tek köşe haritasındadır; S-koridor ve T-kavşak ek karşılaştırmalardır.

[Proje raporu (PDF)](docs/grup_04_proje_raporu.pdf) ilk modelin (2 sensör düzeni, 270 koşu) sonuçlarını içerir. Güncel model ve 540 koşunun sonuçları bu sayfada ve [düzenlenebilir raporda](docs/proje_raporu.md) yer alır.

## Sınıf sunumu

~~~powershell
python -m simulation --showcase
~~~

Sunum modunda yedi hazır senaryo vardır. **1–2** üç sürüşü dar ve geniş koridorda karşılaştırır. **3**, 2. sahnedeki koşulları koruyup yükü 25 kg'a çıkarır. **4** ön ve ön + yan sensörü zamanlı engelle yan yana karşılaştırır. **5** aynı Mecanum'u iki sensör düzeniyle çalıştırıp sensörün ve işlemcinin enerji bedelini gösterir. **6** arka sensörü olmayan ve olan Ackermann'ı 0,75 m köşede karşılaştırır: arka sensörlü robot geri manevrayla döner. **7** üç sürüşe iki teslimatlık bir görev verir. **Koşulları değiştir** panelinde sürüşü, koridoru, sensör düzenini, yükü, bataryayı ve zamanlı engelin yerini veya çıkış zamanını ayarlayabilirsiniz. **Gelişmiş enerji varsayımları** bölümü taban gücü (rapor: 6 W) ve sensör başına gücü (rapor: 1,5 W) açar; farklı bir değerle yapılan koşu başlıkta ve sonuç kartında turuncu “Rapor dışı varsayım” notuyla işaretlenir. **Uygula** yeni koşuyu başa alır ve **Başlat** komutunu bekler. Koşu bitince haritada sonuç kartı çıkar; kartta süre, enerji, tepe tork ve geri manevra sayısı yazar. **0** açılış ekranını, **8** Pareto grafiğini, **9** sonuç haritasını, **Ö** özet ekranını aynı pencerede açar. Pareto ve sonuç haritası `results/batch_comparison.csv` dosyasından çizilir ve 120 mWh bütçedeki her koşuyu gösterir. Her iki sayfanın altındaki **Nasıl okunur?** notu grafiğin neyi anlattığını özetler. Karşılaştırma sahnelerinde haritaların altındaki batarya çubuğu harcanan enerjiyi hareket (mavi) ile sensör ve işlemci (sarı) payına ayırır. Hazır senaryo bitince o sahnenin dersini özetleyen **Ne görüyoruz?** notu çıkar. **F11** tam ekrana geçer. Pillow kuruluysa haritalar gerçekçi depo görünümüyle açılır: beton zemin, raflar ve gölgeler, zemin çizgileri. Sensörlü sahnelerde **Robotun gözü** düğmesi veya **E** tuşu sol üstte, robotun yalnızca kendi sensör ışınlarıyla çıkardığı haritayı açıp kapatır (gri: bilinmiyor, beyaz: boş, siyah: engel). Panel başta kapalıdır; koşunun ortasında açılsa da robotun o ana kadar gördüğü her şeyi gösterir. **Görünüm** düğmesi veya **G** tuşu gerçekçi görünümle şema arasında geçiş yapar. **Harita** düğmesi veya **H** tuşu yedi hazır sahneyi aynı koşullarla sırayla tek köşe, S-koridor ve T-kavşakta yeniden kurar. Varsayılan zamanlı engel S-koridorda ikinci köşenin ardına (7,0 / 5,2 m, 9 s), T-kavşakta sağ koldan gelen hareketli arabaya (6,0 / 1,0 m'den başlar, 6 s) dönüşür; **Ne görüyoruz?** notu o haritadaki sonuçları anlatır. Yol veren robotun altında **Yol veriyor** yazar; koşu bitince kaç saniye beklediği gösterilir. Çarpışma duvarla olduysa sonuç **Köşeye sığmadı**, zamanlı engelle olduysa **Engel çarptı** olarak yazılır. **Koşulları değiştir** panelinde de harita seçilebilir. [Sunum akışı ve yedek görseller](docs/sunum_akisi.md)

## Kurulum ve çalıştırma

Python 3.10 veya üzeri gerekir. Demo Python 3.14 ile doğrulandı. Simülasyon için harici Python paketi gerekmez. Gerçekçi harita görünümü isteğe bağlı olarak Pillow kullanır (`pip install -r requirements.txt`); Pillow yoksa pencere şema görünümüyle çalışır. Görsel pencere için Python kurulumunda Tk/Tkinter bulunmalıdır. Bunu `python -m tkinter` komutuyla kontrol edebilirsiniz.

Proje klasöründe şu komutları çalıştırın:

```powershell
# Görsel demo
python -m simulation --showcase

# Pencere olmadan çalıştır ve ölçümleri kaydet
python -m simulation --headless --output results/demo.csv
```

Penceredeki **Duraklat** ve **Yeniden başlat** düğmeleriyle yürütmeyi kontrol edebilirsiniz. `--output` görsel modda da kullanılabilir. Dosya koşu sonlandığında yazılır.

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

Robot her teslimattan sonra yük alma istasyonuna döner ve yeni yük alır. Diferansiyel ve Mecanum dönüşte yeniden yön alır; Ackermann aynı yolu geri giderek döner ve bunun için arka sensöre ihtiyaç duyar. Arka sensörü olmayan Ackermann ilk teslimattan sonra `needs_rear_sensor` durumuyla durur.

### Toplu deney ve Pareto grafiği

```powershell
# PDF grafiği için gereken paket
python -m pip install -r requirements-plot.txt

# 540 koşu, iki CSV ve her batarya bütçesi için bir grafik sayfası
python -m simulation --batch --output results/batch_comparison.csv --pareto results/batch_pareto.pdf
```

Varsayılan matris beş genişlik (0,50, 0,75, 0,90, 1,00 ve 1,30 m), üç yük (0, 10 ve 25 kg), dört sensör düzeni (ön, ön + arka, ön + yan, dört yön), üç kullanılabilir batarya bütçesi (0,100, 0,120 ve 0,150 Wh) ve üç sürüş modelinin tüm birleşimlerini içerir. `--widths`, `--loads`, `--sensor-layouts` ve `--battery-budgets` seçenekleriyle değerler değiştirilebilir. `--pareto` seçeneği olmadan CSV dosyalarını üretmek için ek paket gerekmez.

[Koşu CSV’si](results/batch_comparison.csv) her deney için teslimat, süre, mesafe, hareket, sensör ve işlemci tüketimi, toplam kütle, tepe tork, platform maliyeti, kör açı, geri manevra sayısı, kalan batarya ve iki Pareto işaretini içerir. `pareto` süre ve enerjiye, `pareto_codesign` süre, enerji, platform maliyeti ve kör açıya göre hesaplanır. [Başarı özeti](results/batch_comparison_summary.csv) model başına genel sonucu ve her parametre düzeyi için teslimat ve başarısızlık sayılarını verir. Çıktı dosyası değiştirildiğinde özet aynı klasöre `_summary.csv` son ekiyle yazılır.

## Yöntem ve mimari

- **Diferansiyel sürüş.** `src/robot.py`, robotun doğrusal ve açısal hız komutlarını iki tekerleğin açısal hızına çevirir. Tekerlek hız sınırını uygular ve poz tahminini kinematik modelle günceller. Dönüşte tekerlekler zıt, düz gidişte aynı yönde döner.
- **Ackermann sürüşü.** Kinematik bisiklet modeli, doğrusal hız ve ön tekerlek yön açısıyla arka aksın pozunu günceller. 0,24 m dingil mesafesi ve ±15° direksiyon sınırı yaklaşık 0,896 m minimum dönüş yarıçapı verir. Yay köşeye sığarsa robot merkez çizgisine teğet bir çeyrek yay çizer. Sığmazsa ve arka sensör varsa ileri-sol ve geri-sağ yaylarla çok noktalı dönüş yapar; arka sensör yoksa geri gitmez. Direksiyon 60°/s ile döner; yön değiştirirken robot durur ve direksiyonu çevirir.
- **Mecanum sürüşü.** X düzenindeki dört tekerleğin hızları ileri, yanal ve açısal hız komutlarından hesaplanır. Tekerleklerden biri hız sınırına ulaşırsa tüm komutlar aynı oranda ölçeklenir. Dar köşede robot yatay koridorda ileri gider ve dikey koridora gövde yönünü sabit tutarak yanal hareketle geçer. Tek koşunun CSV çıktısı dört tekerleğin açısal hızlarını kaydeder.
- **Görev ve ortam.** `src/scenario.py`, 10 × 7 m haritaları, istasyonları ve koridor duvarlarını tanımlar. `src/simulator.py`, görev akışını ve 0,05 saniyelik adımlarla çarpışma kontrolünü yürütür. Karşılaştırmada üç robot için 0,28 m yarıçaplı dairesel ayak izi, 0,70 m/s doğrusal hız sınırı ve 0,5 m/s² ivme kullanılır. Robot her ara noktada ve istasyonda durur; durma mesafesi $v^2/2a$ ile hesaplanır. Diferansiyel model koridor merkezinde durup yerinde döner. Dairesel ayak izinin her hareket adımında duvarlara temas edip etmediği denetlenir.
- **Sensör görüşü.** `src/sensors.py`, her sensörü 2,50 m menzilli ve 90° görüş açılı ideal mesafe sensörü olarak modeller. Sensörler gövde merkezinden 0,20 m ötede ön, yan veya arka yöne yerleştirilir. Her sensör 0,30 kg ve 180 $ alınır; sensörleri işleyen bilgisayar 0,40 kg, 120 $ ve 1 W + sensör başına 0,5 W çeker. Her 0,05 s adımında 1° aralıklarla örneklenen ışınlar en yakındaki duvar, engel veya tesis sınırında kesilir. İlk isabetin zamanı ve sensörü kaydedilir. Sabit engel algılandığında hız komutları sıfırlanır ve koşu biter. Hareketli engel algılandığında robot yol verir: durur, sensörleri engeli 1 s boyunca görmeyince kaldığı yerden devam eder. Beklerken taban, sensör ve işlemci gücünü harcamaya devam eder. Simülasyonun çarpışma kontrolü, engel kör bölgede kalırsa da hareketi temas öncesi keser.
- **Yük ve enerji.** `src/energy.py` gövde kütlesini 18 kg alır. Yük alma istasyonundan sonra etkin kütleye yük eklenir ve hız üst sınırı `sqrt(18 / (18 + yük_kg))` katsayısıyla düşürülür. Hareket tüketimi, 6 W sürüş elektroniği ve yuvarlanma işi tahmininden oluşur. İş hesabı kütleye, kat edilen mesafeye, dönüşe ve Mecanum'un yanal hareketine bağlıdır. Sürüş verimleri diferansiyel, Ackermann ve Mecanum için sırasıyla %72, %78 ve %60 varsayılmıştır. Her sensör açık kaldığı sürece 1,50 W çeker; işlemci gücü ayrı sayılır. Hızlanma işi $\tfrac12 m(v_2^2-v_1^2)$ hareket enerjisine eklenir, frenleme geri kazanılmaz. Tekerlek torku yuvarlanma ve hızlanma kuvvetinin tahrik motorlarına (diferansiyel 2, Ackermann 1, Mecanum 4) bölünmesiyle bulunur ve koşunun en yükseği kaydedilir. Bir sonraki 0,05 s adım için enerji yetmezse konum ve tüketim sayaçları korunur, robot durur. Bu yüzden başarısız koşunun sonunda küçük bir enerji bakiyesi olabilir.
- **Görselleştirme ve ölçüm.** `simulation/` içindeki komut satırı giriş noktası tek koşuyu veya genişlik karşılaştırmasını çalıştırır. Tkinter katmanında kesikli çizgi senaryo merkez rotasını, turkuaz çizgi izlenen yolu gösterir. Her iki çalışma modu aynı simülasyon motorunu kullanır.

### Model denklemleri

Poz q = (x, y, θ), gövde hızları ileri v, yanal vᵧ ve açısal ω ile 0,05 s adımlarla güncellenir:

$$\dot{x} = v\cos\theta - v_y\sin\theta,\qquad \dot{y} = v\sin\theta + v_y\cos\theta,\qquad \dot{\theta} = \omega$$

| Sürüş | Kinematik | Parametreler |
|---|---|---|
| Diferansiyel | $\omega_{L,R} = \dfrac{v \mp \omega W/2}{r}$, $v_y = 0$ | r = 0,09 m, W = 0,42 m, tekerlek ≤ 9 rad/s |
| Ackermann | $\omega = \dfrac{v}{L}\tan\delta$, $R_{\min} = \dfrac{L}{\tan\delta_{\max}}$ | L = 0,24 m, δmax = 15° → Rmin ≈ 0,896 m |
| Mecanum | $r\,\omega_{FL} = v - v_y - k\omega$, $r\,\omega_{FR} = v + v_y + k\omega$, $r\,\omega_{RL} = v + v_y - k\omega$, $r\,\omega_{RR} = v - v_y + k\omega$, $k = l_x + l_y$ | r = 0,09 m, lx = ly = 0,15 m, tekerlek ≤ 9 rad/s |

Hareket enerjisi her adımda taban güç, yuvarlanma işi ve hızlanma işinden oluşur; sensör ve işlemci enerjisi açık sensör sayısıyla orantılıdır:

$$E_{\text{hareket}} = P_0\,\Delta t + \frac{C_{rr}\,m\,g\,(d + (k_y - 1)\,d_y + k_\theta\,|\Delta\theta|) + \max\!\big(0, \tfrac12 m (v_2^2 - v_1^2)\big)}{\eta}$$

$$E_{\text{sensör}} = n\,P_s\,\Delta t,\qquad E_{\text{işlemci}} = (P_c + n\,P_{c,s})\,\Delta t,\qquad \tau_{\text{tepe}} = \max \frac{F\,r}{\eta\,N_{\text{motor}}}$$

m = m₀ + n·0,30 + 0,40 + m_yük; P₀ = 6 W, Crr = 0,035, m₀ = 18 kg, Pₛ = 1,5 W, P_c = 1 W, P_c,s = 0,5 W. Verim η, dönüş katsayısı k_θ (m/rad) ve Mecanum'un yanal çarpanı k_y sürüşe göre `src/energy.py` içindeki `PROFILES` tablosundadır. Yük alındıktan sonra hız üst sınırı $\sqrt{m_0/(m_0+m_{\text{yük}})}$ ile çarpılır.

### Bir simülasyon adımı

```mermaid
flowchart LR
    A[Koşullar<br/>sürüş · koridor · sensör · yük · batarya] --> B[Görev durumu<br/>yük almaya git / taşı]
    B --> C[Sensör ışınları<br/>engel görüldü mü?]
    C -->|sabit engel| H[Dur: engel algılandı]
    C -->|hareketli engel| Y[Yol ver<br/>1 s görünmeyince devam]
    Y --> C
    C -->|görülmedi| D[Kinematik<br/>tekerlek hızı → yeni poz]
    D --> E[Çarpışma denetimi<br/>0,28 m ayak izi]
    E -->|temas| I[Dur: çarpışma]
    E -->|serbest| F[Enerji<br/>hareket + sensör + işlemci]
    F -->|yetmedi| J[Dur: batarya bitti]
    F -->|yetti| G{Teslim alanında mı?}
    G -->|hayır| B
    G -->|evet| K[Teslim edildi]
```

Deney, ideal kinematik ve seçilen manevralarla yapılan bir karşılaştırmadır. Mecanum için tekerlek kayması hesaba katılmaz ve teslim alanında belirli bir gövde yönü aranmaz. Ackermann'ın geri manevrası açgözlü bir yay dizisidir; daha iyi planlanmış bir manevra daha kısa sürebilir. Enerji katsayıları, sensör ve işlemci fiyatları ve 0,120 Wh kullanılabilir görev bütçesi simülasyon varsayımlarıdır. Model motor geçişlerini, batarya gerilim eğrisini ve frenlemede enerji geri kazanımını hesaplamaz.

## Test, deney ve örnek sonuç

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

Bu tablo sensörsüz koşudur; sensörsüz Ackermann geri gidemediği için 0,75 ve 0,90 m'de köşede durur. Arka sensörle aynı robot 0,75 m'de 4 yön değişimiyle 23,90 s'de teslim eder.

[Dar köşe karşılaştırma CSV’si](results/corner_comparison.csv) her genişlik ve model için bir satır içerir. Başarısız koşularda zaman ve mesafe simülasyonun durduğu ana kadardır. Toplu komut, başaramayan tasarımları sonuç olarak kaydeder ve karşılaştırmayı sürdürür.

| Sensör düzeni | İlk algılama | Engel belirdikten sonra | Algılayan sensör |
|---|---:|---:|---|
| Ön | 10,15 s | 3,65 s | Ön |
| Ön + arka | 10,15 s | 3,65 s | Ön |
| Ön + sol + sağ | 8,00 s | 1,50 s | Sol |
| Dört yön | 8,00 s | 1,50 s | Sol |

[Sensör karşılaştırma CSV’si](results/sensor_comparison.csv) 1 m genişlikteki koşunun ölçümlerini içerir. Robot artık köşeye yavaşlayarak girdiği için engel belirdiğinde daha geridedir; yan sensör onu ön sensörden 2,15 s önce görür. Ön sensör, robot köşede dönüp engel görüş alanına girince algılar. Zamanlar 0,05 s örnekleme aralığına bağlıdır. Model, sensör gürültüsünü veya gecikmesini içermez.

[Yük ve enerji karşılaştırma CSV’si](results/energy_comparison.csv) dokuz koşu için hareket, sensör ve işlemci tüketimini, tepe torku, kalan bataryayı ve teslimat sonucunu ayrı ayrı içerir. 120 mWh ile 0 ve 10 kg'da üç sürüş de teslim etti. 25 kg'da yalnız Ackermann teslim etti; tek tahrik motoru 4,34 N·m ile en yüksek torku istedi. Diferansiyel ve Mecanum enerji sınırında durdu. Başarısız koşulardaki tüketim, durma anına kadarki değerdir.

### Toplu deney sonuçları

| Sürüş | 100 mWh | 120 mWh | 150 mWh | Toplam |
|---|---:|---:|---:|---:|
| Diferansiyel | 24/60 | 36/60 | 48/60 | 108/180 · %60,00 |
| Ackermann | 17/60 | 26/60 | 33/60 | 76/180 · %42,22 |
| Mecanum | 16/60 | 28/60 | 44/60 | 88/180 · %48,89 |
| **Tüm sürüşler** | **57/180** | **90/180** | **125/180** | **272/540 · %50,37** |

| Görev yoğunluğu (1 Wh, 10 kg) | Diferansiyel | Ackermann | Mecanum |
|---|---:|---:|---:|
| 0,75 m · ön | 7 | 0 (köşede durdu) | 7 |
| 0,75 m · ön + arka | 6 | 5 (49 yön değişimi) | 6 |
| 1,00 m · ön | 7 | 1 (arka sensör yok) | 7 |
| 1,00 m · ön + arka | 6 | **8** | 6 |

[Pareto grafiğinde](results/batch_pareto.pdf) her panel sabit bir genişlik, yük ve batarya bütçesindeki tasarımları karşılaştırır. Noktalar başarılı teslimatları gösterir. Bir noktanın Pareto sınırına girebilmesi için aynı panelde hem en az onun kadar hızlı hem en az onun kadar az enerji harcayan ve bunlardan birinde kesin iyileşme sağlayan başka bir koşu bulunmamalıdır. Eksenler paneller arasında aynıdır. Dolu işaretler Pareto sınırını, kesikli çizgi aynı paneldeki birden fazla sınır noktasını gösterir.

Örneğin 120 mWh bütçe, 0,75 m koridor, 0 kg yük ve ön sensörle diferansiyel sürüş 17,05 s ve 70,05 mWh, Mecanum ise 16,15 s ve 76,58 mWh ile teslim etti. İkisi de süre–enerji sınırındadır. Bu sınırda yalnız ön sensörlü tasarımlar kalır, çünkü engelsiz koşuda ek sensörün yalnız bedeli görünür. Platform maliyeti ve kör açı da hedef olarak eklendiğinde (`pareto_codesign`) 540 koşudan 174'ü sınırdadır: ek sensörler maliyeti ve enerjiyi artırır ama kör açıyı 270°'den 0°'ye indirir. Fiyatlar: diferansiyel 1200 $, Ackermann 1100 $, Mecanum 1900 $ gövde; sensör 180 $; işlemci 120 $.

Kinematik, dar köşe, geri manevra, çok turlu görev, sensör, enerji ve Pareto testlerini çalıştırmak için `python -m unittest discover -s tests -v` komutunu kullanın.

## Dosya düzeni

| Yol | İçerik |
|---|---|
| `src/` | Kinematik, kontrol, ortam ve görev kodu |
| `simulation/` | Çalıştırma komutu ve 2B görselleştirme |
| `tests/` | Sürüş, dar köşe, sensör ve enerji testleri |
| `docs/` | Rapor ve mimari diyagramlar |
| `results/` | Deney çıktıları |
| `cv/` | Grup üyelerinin ekleyeceği CV dosyaları ve beklenen dosya adları |
| `assets/` | Görseller ve senaryo veri dosyaları |
| `references/` | Kaynakça, her kaynağın modelde kullanıldığı yer ve BibTeX kayıtları |
| `requirements.txt` | Python bağımlılıkları |
| `requirements-plot.txt` | PDF Pareto grafiği için isteğe bağlı bağımlılık |

## Yol haritası

1. **İlk demo** — diferansiyel sürüş, çarpışma denetimi ve tek yük teslimatı. Tamamlandı.
2. **Alternatif hareket mekanizmaları** — Diferansiyel, Ackermann ve Mecanum dar köşede karşılaştırıldı. Tamamlandı.
3. **Sensör ve enerji** — Sensör görüşü ve algılama gecikmesi ölçüldü. Yüke bağlı hız sınırı, hareket ve sensör tüketimi ile batarya bütçesi modellendi.
4. **Karşılaştırmalı deneyler ve rapor** — genişlik, yük, sensör ve batarya matrisi çalıştırıldı. Teslimat başarısı ve süre–enerji dengesi kaydedildi. Rapor tamamlandı.
5. **Model genişletme** — ivme ve tepe tork, sensör ve işlemci gücü, kütlesi ve maliyeti, arka sensör ve Ackermann geri manevrası, art arda teslimatla görev yoğunluğu eklendi. Tamamlandı. T-kavşakta hareketli engel ve yol verme eklendi; engel mesafesi karşılaştırması kapsam dışında kaldı.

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

## Kaynaklar

- *Robot Tasarımı ve Uygulamaları 2026–2027 Grup Proje Kayıt Formu*, Proje Kataloğu konu 25 ve GitHub Rehberi. Proje kapsamı ve teslim düzeni.
- Kinematik, sensör, enerji ve Pareto modellerinin dayandığı kaynaklar, kullanıldıkları kod dosyaları ve BibTeX kayıtları [references/README.md](references/README.md) içindedir.
