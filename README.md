# Konu 25: Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı
### *Co-Design of Robot Mobility, Sensors and Energy Systems*

![Python](https://img.shields.io/badge/Python-3.10%2B-1E3A8A?style=flat-square&logo=python&logoColor=white)
![Pygame](https://img.shields.io/badge/Sim%C3%BClasyon-Pygame%2060%20FPS-059669?style=flat-square)
![Optimization](https://img.shields.io/badge/Optimizasyon-%C3%87ok%20Ama%C3%A7l%C4%B1%20Pareto-BE123C?style=flat-square)
![Course](https://img.shields.io/badge/Ders-Robotik%20Tasar%C4%B1m%20ve%20Uygulamalar%20%7C%20Konu%2025-6D28D9?style=flat-square)

---

## 01. Proje Bilgileri, Grup Üyeleri ve İş Paketleri

- **Proje Adı:** Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı (*Co-Design of Robot Mobility, Sensors and Energy Systems*)
- **Konu Numarası:** Konu 25
- **Ders:** Robotik Tasarım ve Uygulamalar

### Grup Üyeleri ve Mühendislik İş Paketi Dağılımı (4 Kişilik Ekip)

Proje kapsamındaki tüm teorik modelleme, yazılım mimarisi, gerçek zamanlı simülasyon ve deneysel optimizasyon çalışmaları 4 grup üyesi arasında eşdeğer teknik derinlikte **4 ana İş Paketine (İP)** bölünmüştür:

| İş Paketi | Grup Üyesi | Uzmanlık & Sorumluluk Alanı | Geliştirilen Algoritmalar ve Teknik Teslimatlar | Sorumlu Olduğu Dosyalar |
| :---: | :--- | :--- | :--- | :--- |
| **İP-1** | **Yağızhan Burak Yakar** | **Hareketlilik Kinematikleri ve Mekanik Platform Modellemesi** | • Diferansiyel sürüş (*unicycle*, $R_{\min}=0$) ileri/ters kinematiği<br>• Ackermann bisiklet modeli ve $R_{\min} = L/\tan\delta_{\max}$ geometrik kısıtı<br>• 45° makaralı Mecanum 4-teker Jakobiyen matrisi ve kuple hız doyumu<br>• RK2 (orta nokta) poz entegrasyonu ve ivme/direksiyon hızı limitleri | [`src/config.py`](src/config.py)<br>[`src/kinematics.py`](src/kinematics.py)<br>[`cv/`](cv/README.md) |
| **İP-2** | **Yiğit Sağım** | **2B Işın İzleme (Raycasting), Sensör Yerleşimi ve Kör Nokta Fiziği** | • NumPy vektörel *Ray-AABB* (duvar/raf) ve *Ray-Circle* kesişim motoru<br>• 3 sensör paketi (`MINIMAL` 90°, `BALANCED` 180°+Arka, `FULL_360` 360°) FoV geometrisi<br>• Gerçek duvar oklüzyonu, kısa süreli algı belleği ve saha kapsama (%) hesabı<br>• Sabit kerterizli (*constant-bearing*) kavşak kör nokta tehlike tespiti | [`src/sensors.py`](src/sensors.py)<br>[`docs/THEORETICAL_REPORT.md`](docs/THEORETICAL_REPORT.md)<br>[`cv/`](cv/README.md) |
| **İP-3** | **Oğuzhan Malkoç** | **Hareketlilik-Duyarlı Yol Planlama, Kontrol ve Canlı Simülasyon** | • Şişirilmiş `0.25 m` C-uzayı ızgarasında 8-komşuluklu A* küresel planlama<br>• Ackermann çok noktalı ileri-geri **K-dönüşü** ve Mecanum yanal *strafe* denetleyicisi<br>• Yalnızca FoV içindeki engellere dayalı **CPA** öngörülü dinamik yol verme<br>• 60 FPS endüstriyel Pygame görselleştirici ve canlı Türkçe telemetri HUD ekranı | [`src/environment.py`](src/environment.py)<br>[`src/planner.py`](src/planner.py)<br>[`src/visualizer.py`](src/visualizer.py)<br>[`main.py`](main.py), [`simulation/`](simulation/run_simulation.py) |
| **İP-4** | **Mehmet Berke Terzi** | **Eyleyici Boyutlandırma, Enerji Modeli ve Çok Amaçlı Pareto Analizi** | • Kütle + yük ölçekli çekiş, makara kayma verimi ($\eta$), dönüş ve sensör/GPU Watt modeli<br>• Tekerlek başına tepe eyleyici torku (Nm) ve gerçek batarya SoC (%) tükenme fiziği<br>• 180 bölümlük çoklu-tohum deney otomasyonu (`9 Platform × 4 Senaryo × 5 Tohum`)<br>• Çok amaçlı **Pareto Baskınlık** analizi ve 300 DPI akademik grafik üretimi | [`src/energy_model.py`](src/energy_model.py)<br>[`src/metrics.py`](src/metrics.py)<br>[`run_experiments.py`](run_experiments.py)<br>[`results/`](results/) |

---

## 02. Amaç, Problem Tanımı, Teorik Altyapı ve Proje Kapsamı

### Problem Tanımı
Endüstriyel otonom mobil robotların (AMR / AGV) tasarımında şasi hareketliliği (*mobility*), sensör yerleşimi (*Field of View - FoV*) ve enerji/eyleyici boyutu (*actuator sizing & battery budget*) geleneksel olarak birbirinden bağımsız tasarlanır. Ancak gerçek üretim ve depolama tesislerinde bu üç alt sistem **döngüsel kısıtlarla birbirine kenetlenmiştir (*coupled co-design problem*)**:

1. **Çeviklik – Enerji Çelişkisi:** Dar koridorlarda ve sıkışık yükleme ceplerinde gövde döndürmeden yanal (*strafe*) hareket sağlayan **Mecanum** tekerlekler; 45° makara kayma sürtünmesi ($\eta = 0.62$, $\mu_r = 0.052$) ve 4 bağımsız motorun kütlesi nedeniyle enerji sarfiyatını katlar ve ağır yüklerde (`50 kg`) bataryanın görev bitmeden tükenmesine (`BATTERY_DEPLETED`) neden olur.
2. **Aktarma Verimi – Geometrik Manevra Çelişkisi:** Düz koridorlarda en yüksek enerji verimine ($\eta = 0.88$, $\mu_r = 0.023$) sahip **Ackermann** yönlendirmeli şasi; minimum dönüş yarıçapı sınırı ($R_{\min} = L/\tan\delta_{\max} \approx 0.95\text{ m}$) yüzünden dar koridorlarda çok noktalı ileri-geri manevralara zorlanır ve kalabalık kavşaklarda ani yanal kaçınma yapamaz.
3. **Tam Algılama – Menzil ve Maliyet Çelişkisi:** Kör noktaları sıfırlayan **360° LiDAR + Edge GPU** paketi (`65 W` sürekli güç, `4.6 kg` kütle, `$2,950` maliyet); çarpışma riskini minimize ederken aviyonik enerji çekişini `MINIMAL` pakete (`12 W`) kıyasla **5.4 kat** artırarak batarya menzilini kısaltır.

### Projenin Bilimsel Amacı
Bu projenin temel amacı, fizik tabanlı 2B simülasyon ve çok amaçlı optimizasyon kullanarak **tüm endüstriyel görev profillerinde aynı anda üstün gelen tek bir "en iyi" robotun bulunmadığını** deneysel olarak kanıtlamak; farklı tesis ve yük gereksinimleri için **Pareto-optimal** eş-tasarım sınırını ortaya çıkarmaktır.

### Teorik Altyapı ve Literatür Özeti
- **Kinematik Kısıtlar:** Siegwart vd. (2011) ve Lynch & Park (2017) temel alınarak holonomik olmayan Pfaffian kısıtları ($v_y = 0$), Ackermann anlık dönme merkezi ($R_{\min}$) ve holonomik Mecanum Jakobiyen dönüşümleri modellenmiştir.
- **Döngüsel Eş-Tasarım (Co-Design):** Censi (2017) tarafından tanımlanan *fonksiyon–kaynak* döngüsel bağımlılığı çerçevesinde; her alt sistemin sağladığı performans kazancı (çeviklik, görüş açısı), sistemin geri kalanına kütle ($kg$), güç ($W$) ve maliyet ($\$$) yükü olarak geri beslenmiştir.
- **Enerji ve Çok Amaçlı Pareto Optimizasyonu:** Mei vd. (2006) elektromekanik mobil robot güç ayrışımı ile Deb (2001) baskılanmayan Pareto cephesi (*non-dominated sorting*) yöntemleri birleştirilmiştir. *(Ayrıntılı matematiksel türetmeler için [`docs/THEORETICAL_REPORT.md`](docs/THEORETICAL_REPORT.md) ve [`references/REFERENCES.md`](references/REFERENCES.md) dosyalarına bakınız).*

### Proje Kapsamı Matrisi
- **3 Hareketlilik Mimarisi:** `DIFF_DRIVE`, `ACKERMANN`, `MECANUM`
- **3 Sensör ve Hesaplama Paketi:** `MINIMAL` (Ön 90°, 12W), `BALANCED` (Ön 180° + Arka 75°, 28W), `FULL_360` (360° LiDAR+GPU, 65W)
- **3 Faydalı Yük Seviyesi:** `0 kg`, `20 kg`, `50 kg` (ve senaryoya özgü hafif toplama yükleri)
- **4 Endüstriyel Tesis Ortamı:** *Geniş Depo*, *Dar Koridorlar*, *Sıkışık Yükleme Alanı*, *Dinamik Kalabalık Tesis*

---

## 03. Kullanılan Yöntemler ve Algoritmalar

### 3.1. Hareketlilik Kinematik Modelleri (`src/kinematics.py`)
1. **Diferansiyel Sürüş (`DIFF_DRIVE`):** Yanal hız $v_y = 0$ kısıtlı tek-teker (*unicycle*) modeli. Tekerlek hızları $\omega_{L,R} = (v \mp \omega W / 2)/r$ ile hesaplanır; $\omega_L = -\omega_R$ durumunda $R_{\min} = 0$ ile dar köşelerde yerinde döner.
2. **Ackermann Yönlendirme (`ACKERMANN`):** Aks mesafesi $L = 0.56\text{ m}$ ve maksimum direksiyon açısı $\delta_{\max} = 30.5^\circ$ olan kinematik bisiklet modeli:
   $$\dot{x} = v\cos\theta, \quad \dot{y} = v\sin\theta, \quad \dot{\theta} = \frac{v}{L}\tan\delta, \quad R_{\min} = \frac{L}{\tan\delta_{\max}} \approx 0.95\text{ m}$$
3. **Mecanum Tekerlek (`MECANUM`):** 45° açılı çevre makaralarıyla düzlemde tam holonomik $(v_x, v_y, \omega)$ hareket üreten 4 tekerlekli ters kinematik Jakobiyen modeli:
   $$\begin{bmatrix}\omega_{FL} \\ \omega_{FR} \\ \omega_{RL} \\ \omega_{RR}\end{bmatrix} = \frac{1}{r}\begin{bmatrix} 1 & -1 & -(l_x + l_y) \\ 1 & 1 & (l_x + l_y) \\ 1 & 1 & -(l_x + l_y) \\ 1 & -1 & (l_x + l_y) \end{bmatrix}\begin{bmatrix}v_x \\ v_y \\ \omega\end{bmatrix}$$

### 3.2. Vektörel 2B Işın İzleme (Raycasting) ve Kör Nokta Modeli (`src/sensors.py`)
- Her simülasyon adımında ($20\text{ Hz}$) aktif sensör konilerinden yayılan 37 ila 144 ışın için vektörel **Slab (Ray-AABB)** ve analitik **Ray-Circle** kesişimleri `< 0.2 ms` sürede hesaplanır.
- Haritada önceden bilinmeyen zemin paletleri ve dinamik işçiler **yalnızca aktif FoV konisi içine girdiklerinde ve duvar oklüzyonu bulunmadığında** robotun kısa süreli engel belleğine aktarılır. FoV dışında $1.65\text{ m}$ tehlike zarfına giren her engel gerçek zamanlı **Kör Nokta İhlali** olarak kaydedilir.

### 3.3. Hareketlilik-Duyarlı Planlama ve CPA Öngörülü Kontrol (`src/planner.py`)
- **Küresel Planlama:** Robot yarıçapı + güvenlik marjıyla şişirilmiş `0.25 m` çözünürlüklü ızgara üzerinde duvar yakınlık cezalı **8-komşuluklu A*** ve görüş-hattı (*line-of-sight*) rota düzleştirme çalıştırılır.
- **Yerel Hareket Denetleyicileri:** `DIFF_DRIVE` için eşik üstü açı hatasında yerinde dönüş (*pivot*); `ACKERMANN` için *Pure Pursuit* eğrilik takibi + erişilmez $R_{\min}$ dairesi içinde otomatik **ileri-geri K-dönüşü durum makinesi**; `MECANUM` için eşzamanlı $(v_x, v_y, \omega)$ omnidireksiyonel kayma kontrolü uygulanır.
- **Dinamik Çarpışma Kaçınma (CPA):** Algılanan dinamik engellerle robot arasındaki **En Yakın Yaklaşım Noktası (*Closest Point of Approach*)** zamanı $t_{\text{CPA}} \in (0, 2.8\text{ s}]$ ve mesafesi $d_{\text{CPA}}$ hesaplanarak çarpışma rotasında öngörülü hız azaltma ve teğetsel yol verme üretilir.

### 3.4. Eyleyici Boyutlandırma ve Elektromekanik Güç Modeli (`src/energy_model.py`)
Toplam kütle $M = m_{\text{şasi}} + m_{\text{sensör}} + m_{\text{batarya}} + m_{\text{yük}}$ üzerinden her adımda çekilen anlık güç:
$$P_{\text{toplam}} = \underbrace{\frac{\mu_r M g (|v_x| + \kappa_y |v_y|) + M\max(0, a_x v_x) + M\max(0, a_y v_y)}{\eta} + P_{\text{bekleme}}}_{P_{\text{çekiş}}} + P_{\text{dönüş}}(\omega, \alpha, M) + P_{\text{sensör}} + P_{\text{hesaplama}}$$
Görev batarya bütçesi $E_{\text{bat}} = 3.20\text{ Wh}$ tükendiğinde görev `BATTERY_DEPLETED` durumuyla sonlanır.

---

## 04. Yöntem Seçim Gerekçeleri ve Değerlendirilen Alternatifler

Mühendislik tasarım sürecinde her alt sistem için alternatif algoritmalar değerlendirilmiş ve eş-tasarım analizinin doğruluğu ile hızı gözetilerek aşağıdaki seçimler yapılmıştır:

| Alt Sistem | Seçilen Yöntem | Değerlendirilen Alternatifler | Seçim Gerekçesi (Neden Bu Yöntem?) |
| :--- | :--- | :--- | :--- |
| **Fizik & Simülasyon Motoru** | **Özel Vektörel 2B Kinematik & Enerji Simülatörü (Python + Pygame + NumPy)** | ROS 2 + Gazebo / Webots / PyBullet 3B Fizik Motorları | Eş-tasarım optimizasyonunda 9 farklı robotun 180 bölüm boyunca deterministik ve hızlı (~2 dk) koşturulması gerekir. Ağır 3B motorlar hem yüksek hesaplama yükü getirir hem de alt sistem güç/verim ($\eta, \mu_r, P_{\text{GPU}}$) denklemlerinin şeffaf biçimde izole edilmesini zorlaştırır. |
| **Küresel Yol Planlama** | **Engel-Şişirmeli ve Duvar-Cezalı 8-Yön A* + Görüş-Hattı Düzleştirme** | RRT* (*Sampling-based*) / Saf Dijkstra | Endüstriyel depo koridorları yapılandırılmış ve dar geçitlidir (`1.50 m – 1.70 m`). RRT* dar geçitlerde stokastik örnekleme gecikmesi ve her koşuda farklı rota varyansı üretirken; A* deterministik, optimal ve `< 2 ms` sürede tekrarlanabilir rotalar üretir. |
| **Yerel Kontrol & Dinamik Kaçınma** | **Hareketlilik-Özel Kontrolcü (Pivot / Pure Pursuit + K-Turn / Strafe) + CPA** | Standart DWA (*Dynamic Window Approach*) | Standart DWA tek tip `(v, ω)` uzayında örnekleme yaptığından Mecanum'un yanal `vy` serbestliğini ve Ackermann'ın geri K-dönüş zorunluluğunu adil temsil edemez. Hareketliliğe özgü kontrolcüler her şasinin gerçek kinematik kapasitesini ortaya çıkarır. |
| **Sensör Modellemesi** | **Analitik Vektörel Ray-AABB & Ray-Circle Işın İzleme** | Izgara Tabanlı Bresenham Piksel Yürüyüşü / İdeal Dairesel Mesafe | Bresenham ızgara yürüyüşü ayrıklaştırma hatası üretir ve 144 ışında yavaştır; ideal dairesel mesafe ise raf/duvar oklüzyonunu yok sayar. Analitik ışın kesişimi hem tam geometrik doğruluk hem de 60 FPS hız sağlar. |
| **Çok Amaçlı Optimizasyon** | **Baskılanmayan Pareto Cephesi (*Pareto Dominance*) Analizi** | Ağırlıklı Toplam (*Weighted-Sum Scalarization*) | Enerji (Wh), süre (s), kör nokta güvenliği ve maliyet ($) farklı fiziksel birimlere sahiptir. Keyfi ağırlık katsayıları seçmek yanlı sonuç üretir; Pareto cephesi ise tüm baskılanmayan optimal ödünleşim seçeneklerini objektif biçimde sunar. |

---

## 05. Sistem Mimarisi ve Temel Çalışma Akışı

### 5.1. Katmanlı Sistem Mimarisi ve Kapalı-Çevrim Eş-Tasarım Diyagramı

Aşağıdaki mimari şema; üst katmandaki tasarım vektörünün ($\mathbf{d}$), 20 Hz frekansında çalışan kapalı-çevrim otonom robot çekirdeğini, elektromekanik batarya modelini ve iki ayrı çıktı kanalını (canlı 60 FPS simülasyon ile 180 bölümlük Pareto analiz paketi) nasıl beslediğini göstermektedir:

![Sistem Mimarisi ve Eş-Tasarım Akışı](assets/system_architecture.png)

### 5.2. Simülasyon Adımı ($\Delta t = 0.05\text{ s}$) Temel Çalışma Akışı

```mermaid
flowchart LR
    A["Konfigürasyon Seçimi\n(Hareketlilik, Sensör, Yük, Tesis)"] --> B["Dinamik Engel Güncelleme\n(İşçi & Araba Devriyesi)"]
    B --> C["2B Vektörel Raycasting\n(FoV Konileri & Kör Nokta Testi)"]
    C --> D["Algı Belleği Güncelleme\n(Yalnızca Görülen Engeller)"]
    D --> E{"Yeni Engel veya\nSıkışma Var mı?"}
    E -- Evet --> F["Şişirilmiş Izgarada\nA* Küresel Yeniden Planlama"]
    E -- Hayır --> G["Hareketlilik-Özel Yerel Kontrol\n(Diff Pivot / Ack K-Turn / Mec Strafe + CPA)"]
    F --> G
    G --> H["RK2 Kinematik Entegrasyon\n& Tekerlek Hız Doyumu"]
    H --> I["Elektromekanik Güç (W),\nTork (Nm) & Batarya (Wh) Hesabı"]
    I --> J{"Çarpışma, Batarya=0\nveya Hedefe Varış?"}
    J -- Devam --> B
    J -- Sonlandı --> K["Metrik Kaydı (CSV) &\nPareto Cephesi Analizi"]
```

### 5.3. Depo Klasör ve Dosya Düzeni

Proje klasör yapısı ders değerlendirme şablonuyla birebir uyumlu olacak biçimde yapılandırılmıştır:

```text
robotikrpoje_25/
├── README.md                          # Proje tanıtımı, mimari, deneysel sonuçlar ve takip
├── requirements.txt                   # Yazılım bağımlılıkları (pygame, numpy, matplotlib, pandas, scipy)
├── main.py                            # Etkileşimli 60 FPS Pygame simülasyonu ana giriş noktası
├── run_experiments.py                 # 180 bölümlük başlıksız eş-tasarım deney ve Pareto paketi
├── src/                               # Modüler çekirdek kaynak kodlar
│   ├── __init__.py
│   ├── config.py                      # Şasi, eyleyici, sensör, batarya (3.20 Wh) ve maliyet tanımları
│   ├── kinematics.py                  # Diff-Drive, Ackermann (R_min) ve Mecanum kinematik motoru
│   ├── sensors.py                     # 2B Raycasting FoV, duvar oklüzyonu ve kör nokta algılama
│   ├── energy_model.py                # Çekiş, dönüş, sensör/GPU Watt modeli, SoC (%) ve tepe tork
│   ├── environment.py                 # 4 endüstriyel tesis yerleşimi ve dinamik engeller
│   ├── planner.py                     # Şişirilmiş A*, Ackermann K-dönüşü, strafe ve CPA yol verme
│   ├── robot.py                       # Tüm alt sistemleri birleştiren entegre robot ajanı
│   ├── metrics.py                     # Bölüm metrikleri ve çok amaçlı Pareto baskınlık hesabı
│   └── visualizer.py                  # Pygame 60 FPS endüstriyel sahne, FoV ve Türkçe HUD çizici
├── simulation/                        # Çalışan etkileşimli simülasyon başlatıcı modülü
│   ├── run_simulation.py              # Etkileşimli simülasyon çalıştırıcısı
│   └── README.md                      # Canlı demo kontrol kılavuzu
├── assets/                            # Görseller ve mimari çizimler
│   └── system_architecture.png        # 300 DPI sistem mimarisi blok diyagramı
├── docs/                              # Akademik rapor, mimari üretici ve ilerleme kayıtları
│   ├── THEORETICAL_REPORT.md          # Detaylı Türkçe teorik modelleme ve veri analizi raporu
│   ├── PROGRESS_LOG.md                # Haftalık düzenli ilerleme günlüğü
│   ├── generate_architecture_diagram.py
│   └── system_architecture.png
├── results/                           # Otomatik üretilen test çıktıları
│   ├── data/                          # codesign_results.csv (180 koşu) & pareto_front.csv
│   └── plots/                         # 4 adet 300 DPI akademik karşılaştırma grafiği (.png)
├── references/                        # Araştırma kaynakları ve literatür özetleri
│   └── REFERENCES.md                  # Açıklamalı kaynakça ve BibTeX kayıtları
└── cv/                                # Grup üyelerinin özgeçmiş klasörü
    └── README.md                      # 4 ekip üyesinin CV dosya indeks tablosu
```

---

## 06. Geliştirme Araçları, Simülasyon Ortamı ve Canlı Demonstrasyon

### Geliştirme Araçları
- **Programlama Dili:** Python 3.10+ (Tip ipuçları `typing`, veri sınıfları `dataclasses` ve nesne yönelimli modüler mimari)
- **Gerçek Zamanlı Görselleştirme:** `pygame >= 2.5.0` (Alfa kanallı yarı saydam FoV poligon çizimi, 60 FPS sabit zamanlayıcı)
- **Sayısal Hesaplama & Veri Analizi:** `numpy`, `scipy`, `pandas`
- **Akademik Görselleştirme:** `matplotlib` (300 DPI yayın kalitesinde PNG çıktılar)

### Etkileşimli Simülasyon Kontrolleri ve Canlı Sunum Demo Akışı

Simülasyon çalışırken sağ HUD panelinde **Hareketlilik Modu, $R_{\min}$, Aktarma Verimi ($\eta$), Sensör Paketi, Yük ve Toplam Kütle, Batarya %, Anlık Güç (Çekiş vs. Aviyonik W), Tepe Eyleyici Torku (Nm), Saha FoV Kapsama %, Kör Nokta İhlal Sayısı ve Tahmini Maliyet ($)** canlı olarak güncellenir.

| Tuş | İşlev | Canlı Simülasyondaki Etkisi |
| :---: | :--- | :--- |
| `1` / `2` / `3` | **Hareketlilik Seçimi** | `1`: Diferansiyel Sürüş · `2`: Ackermann (yönlendirilebilir ön tekerler) · `3`: Mecanum (45° makaralar) |
| `S` | **Sensör Paketi** | `MINIMAL` (sarı dar 90° koni) $\rightarrow$ `BALANCED` (camgöbeği 180°+arka) $\rightarrow$ `FULL_360` (yeşil 360° LiDAR) |
| `P` | **Faydalı Yük** | `0 kg` $\rightarrow$ `20 kg` $\rightarrow$ `50 kg` (şasi üstü yük kasası büyür, anlık Watt ve tork sıçrar) |
| `L` | **Tesis Yerleşimi** | *Dar Koridorlar* $\rightarrow$ *Sıkışık Yükleme Alanı* $\rightarrow$ *Dinamik Kalabalık Tesis* $\rightarrow$ *Geniş Depo* |
| `F` | **FoV Katmanı** | Gerçek zamanlı ışın izleme (raycasting) poligonunu açar / kapatır |
| `R` / `SPACE` | **Sıfırla / Duraklat** | `R`: Bölümü ve bataryayı sıfırlar · `SPACE`: Fizik adımlarını duraklatır / devam ettirir |

> **Sunum İçin Önerilen 3 Adımlı Canlı Demo Senaryosu:**
> 1. **Dar Koridorda $R_{\min}$ Kısıtı:** Açılış haritasında (`Dar Koridorlar`) önce `2` (*Ackermann*) + `S` (*Minimal*) seçin; dar U-dönüşünde ileri-geri K-dönüşü yaparken zorlanmasını gösterin. Ardından `1` (*Diff-Drive*) ve `3` (*Mecanum*) tuşlarına basarak yerinde dönüş ve yanal kayma farkını canlı gösterin.
> 2. **Ağır Yükte Batarya Tükenmesi:** `L` ile *Geniş Depo* haritasına geçip `P` ile **`50 kg`** yük seçin. `3` (*Mecanum*) + *Full 360°* iken HUD'daki anlık gücün **`~190 W`**'a fırladığını, `2` (*Ackermann*) + *Minimal* seçildiğinde ise aynı yükte gücün **`~55 W`** seviyesine düştüğünü gösterin.
> 3. **Dinamik Tesiste Kör Nokta Çarpışması:** `L` ile *Dinamik Kalabalık Tesis* haritasına geçin. *Minimal (90°)* sensörde yandan kavşağa giren işçilerin kırmızı **`KÖR NOKTA!`** halkasıyla çarpışma yarattığını; `S` ile *Full 360°* seçildiğinde robotun işçileri erkenden görüp CPA ile frenleyerek yol verdiğini gösterin.

---

## 07. Kurulum ve Projeyi Çalıştırma Adımları

```bash
# 1. Gerekli Python kütüphanelerini yükleyin
pip install -r requirements.txt

# 2. Etkileşimli 60 FPS Pygame simülasyonunu başlatın
python main.py
# (Alternatif olarak simulation/ klasörü üzerinden):
python simulation/run_simulation.py

# 3. 180 bölümlük eş-tasarım deney paketini, CSV verilerini ve 300 DPI grafikleri üretin
python run_experiments.py

# 4. (İsteğe bağlı) Başlıksız hızlı doğrulama / duman testi
python main.py --headless-test 120
```

---

## 08. Test Senaryoları, Performans Metrikleri ve Karşılaştırmalı Analizler

### 8.1. Değerlendirilen 4 Endüstriyel Test Senaryosu
1. **`Long_Range_Open_Warehouse` (15 kg yük, ~62 m rota):** Geniş koridorlu, çok istasyonlu uzun mesafe lojistik intikali. Düz hat aktarma verimini ve düşük aviyonik güç tüketimini ödüllendirir.
2. **`Narrow_Aisle_Manipulation` (5 kg yük, 1.70 m koridorlar & 1.50 m yanal cepler):** Keskin 90°/180° raf dönüşleri ve dar makine besleme cepleri. $R_{\min}=0$ ve holonomik *strafe* yeteneğini sınar.
3. **`Heavy_Payload_Transport` (50 kg ağır yük, ~72 m tam vardiya döngüsü):** Maksimum yük altında çekiş verimi, motor tork gereksinimi ve `3.20 Wh` batarya dayanıklılığını test eder.
4. **`Dynamic_Cluttered_Facility` (20 kg yük, kavşakları kesen 6 hareketli işçi/araba + palet):** Sabit kerterizli yan/arka-çeyrek kavşak trafiğinde FoV genişliği ve yanal kaçınma çevikliğini sınar.

### 8.2. Tüm Senaryolar Üzerinden Nicel Eş-Tasarım ve Pareto Sonuç Tablosu

[`results/data/codesign_results.csv`](results/data/codesign_results.csv) ve [`results/data/pareto_front.csv`](results/data/pareto_front.csv) dosyalarından elde edilen 180 simülasyon koşusunun özeti:

| Konfigürasyon (`config_id`) | Genel Başarı (%) | Ort. Süre (s) | Ort. Enerji (Wh) | Hareket / Aviyonik (Wh) | Kalan Batarya (%) | Tepe Tork (Nm) | FoV Kapsama (%) | Ort. Kör Nokta Olayı | Maliyet ($) | Pareto (2B / ÇokB) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`DIFF_DRIVE+MINIMAL`** | **%75.0** | 45.58 | 0.8632 | 0.711 / 0.152 | %73.0 | 11.63 | %67.9 | 4.50 | **$2,650** | **Optimal / Optimal** |
| **`ACKERMANN+MINIMAL`** | %50.0 | **40.80** | **0.6874** | **0.551** / 0.136 | **%78.5** | 31.81 | %61.1 | 3.00 | $2,900 | **Optimal / Optimal** |
| **`DIFF_DRIVE+BALANCED`** | **%75.0** | 55.15 | 1.3007 | 0.872 / 0.429 | %59.4 | 11.83 | %88.8 | 5.45 | $3,470 | Baskılanan / Baskılanan |
| **`ACKERMANN+FULL_360`** | **%75.0** | 53.92 | 1.6802 | 0.707 / 0.974 | %47.5 | 33.24 | %97.3 | 0.35 | $5,470 | Baskılanan / **Optimal** |
| **`ACKERMANN+BALANCED`** | %70.0 | 64.14 | 1.2493 | 0.750 / 0.499 | %61.0 | 32.35 | %91.1 | 5.30 | $3,720 | Baskılanan / Baskılanan |
| **`DIFF_DRIVE+FULL_360`** | %70.0 | 53.21 | 1.8314 | 0.871 / 0.961 | %42.8 | 12.17 | %95.0 | **0.20** | $5,220 | Baskılanan / **Optimal** |
| **`MECANUM+BALANCED`** | %60.0 | 54.76 | 2.1845 | 1.759 / 0.426 | %31.8 | 14.84 | %92.4 | 5.60 | $4,870 | Baskılanan / Baskılanan |
| **`MECANUM+FULL_360`** | %60.0 | 52.04 | 2.6830 | 1.743 / 0.940 | %16.2 | 15.22 | **%98.3** | 0.65 | $6,620 | *Dinamik Tesis Lideri* |
| **`MECANUM+MINIMAL`** | %50.0 | 44.94 | 1.6446 | 1.495 / 0.150 | %48.6 | 14.61 | %66.2 | 3.55 | $4,050 | Baskılanan / Baskılanan |

### 8.3. Karşılaştırmalı Grafikler (300 DPI)

#### 1) Çok Amaçlı Pareto Cephesi (Enerji Tüketimi vs. Etkin Görev Süresi)
![Pareto Enerji vs Süre](results/plots/pareto_energy_vs_time.png)

#### 2) Senaryo Bazlı Görev Başarı Oranı Isı Haritası
![Senaryo Başarı Isı Haritası](results/plots/scenario_success_heatmap.png)

#### 3) Alt Sistem Enerji Tüketimi Ayrışımı (Çekiş/Dönüş vs. Sensör/GPU)
![Enerji Ayrışımı](results/plots/energy_breakdown_stacked.png)

#### 4) Dar Koridor Senaryosunda Yörünge ve Görüş Alanı (FoV) Karşılaştırması
![Yörünge ve FoV Karşılaştırması](results/plots/trajectory_and_fov_comparison.png)

---

## 09. Elde Edilen Sonuçlar, Karşılaşılan Problemler ve Geliştirme Önerileri

### 9.1. Temel Bilimsel Sonuçlar
1. **"Tek Bir En İyi Robot Yoktur" Hipotezi Doğrulandı:** Isı haritasında görüldüğü üzere hiçbir konfigürasyon 4 senaryonun tamamında `%100` başarı elde edememiştir. Uzun menzil ve ağır yükte `ACKERMANN+MINIMAL` (`0.797 Wh` ve `1.540 Wh`, `%100` başarı) açık ara en verimli sistemken, dar koridorlarda `%0` başarıya düşmektedir. Tersine, dinamik kalabalık tesiste `%60` başarıyla lider olan `MECANUM+FULL_360`, 50 kg ağır yük altında bataryasını tamamen tüketerek `%0` kalmaktadır.
2. **Sensör Güç Yükünün Menzil Üzerindeki Kuple Etkisi:** Ağır yük (`50 kg`) senaryosunda aynı `DIFF_DRIVE` şasisi `MINIMAL` (`12 W`) sensörle `%100` başarı (`1.804 Wh`) sağlarken, yalnızca sensör paketi `FULL_360` (`65 W` LiDAR+GPU) olarak değiştirildiğinde toplam enerji `3.048 Wh`'ye çıkmış ve batarya tükenmeleri yüzünden başarı `%60`'a düşmüştür.
3. **Eyleyici Boyutlandırma Ödünleşimi:** Tek tahrik motorlu Ackermann en yüksek enerji verimini sunsa da 50 kg yükte **`33.24 Nm`** tepe tork gerektirirken, çift motorlu Diferansiyel Sürüş **`12.17 Nm`** ile çok daha kompakt redüktör/motor seçimine olanak tanımıştır.

### 9.2. Geliştirme Sürecinde Karşılaşılan Teknik Problemler ve Çözümleri
- **Problem 1 — Dar Koridorlarda Izgara Ayrıklaştırma ve Köşe Kesme (*Corner Cutting*):** İlk prototipte kullanılan `0.40 m` A* ızgarası ve agresif rota düzleştirme, `1.65 m` genişliğindeki koridorlarda robotun 90° raf köşelerine sürtmesine yol açtı. **Çözüm:** Izgara çözünürlüğü `0.25 m`'ye inceltildi, A* maliyet fonksiyonuna duvar yakınlık cezası eklendi ve yerel kontrolcüye kısa menzilli duvar tampon itmesi entegre edildi.
- **Problem 2 — Ackermann $R_{\min}$ Kilitlenmesi ve Geri Manevra Kör Noktası:** Ackermann şasisi dar U-dönüşlerinde hedef nokta $R_{\min}$ dairesi içinde kaldığında sonsuz döngüye giriyordu. **Çözüm:** Gövde koordinatlarında erişilmez dönüş dairesi geometrik olarak tespit edilerek ters direksiyonlu **K-dönüşü durum makinesi** geliştirildi; geri giderken yalnızca arka sensörü olan paketlerin (`BALANCED` / `FULL_360`) arka engel mesafesini okuyabilmesi sağlanarak gerçekçi kör nokta davranışı korundu.
- **Problem 3 — Sabit Kerterizli Dinamik Kavşak Çarpışmaları:** Salt anlık mesafeye dayalı yapay potansiyel alanlar, yandan yüksek hızla gelen dinamik işçilere geç tepki verip robotu koridor duvarına itiyordu. **Çözüm:** Algılanan engellerin bağıl hız vektörlerinden **En Yakın Yaklaşım Noktası (CPA)** hesaplanarak çarpışma rotasında duvarlara savrulmadan öngörülü frenleme ve yol verme sağlandı.
- **Problem 4 — Mecanum Kuple Tekerlek Doyumu:** Eşzamanlı yüksek $v_x, v_y, \omega$ komutları verildiğinde köşe tekerlek hızları fiziksel motor sınırını aşıp yörünge açısını bozuyordu. **Çözüm:** Dört tekerlek açısal hızını birlikte oranlayan kuple hız doyumu (*proportional wheel speed scaling*) eklendi.

### 9.3. Gelecek Geliştirme Önerileri
1. **Doğrusal Olmayan Batarya ve Rejeneratif Frenleme Modeli:** Sabit Wh entegrasyonu yerine akım şiddetine bağlı kapasite düşüşünü modelleyen *Peukert deşarj eğrisi*, batarya termal kayıpları ve yavaşlama anında kısmi rejeneratif enerji geri kazanımı eklenebilir.
2. **Olasılıksal Sensör Gürültüsü ve Aktif SLAM:** Işın izleme ölçümlerine mesafeyle artan Gauss gürültüsü ve konum belirsizliği (EKF-SLAM) eklenerek `MINIMAL` sensörün lokalizasyon kayması (*drift*) üzerindeki etkisi incelenebilir.
3. **Sürekli Tasarım Uzayında Evrimsel Optimizasyon (NSGA-II):** Ayrık 9 konfigürasyon yerine; tekerlek yarıçapı $r$, aks mesafesi $L$, sensör montaj açısı $\phi_s$ ve batarya kütlesi $m_{\text{bat}}$ sürekli değişken olarak tanımlanıp NSGA-II ile yüzlerce noktalı sürekli Pareto yüzeyi çıkarılabilir.
4. **ROS 2 / Gerçek Donanım Doğrulaması:** Elde edilen Pareto-optimal parametreler Gazebo/ROS 2 ortamına veya laboratuvar ölçekli gerçek bir Mecanum / Diff-Drive test platformuna aktarılarak *Sim-to-Real* doğrulaması yapılabilir.

---

## 10. Yol Haritası ve Düzenli İlerleme Günlüğü

Ayrıntılı kayıtlar [`docs/PROGRESS_LOG.md`](docs/PROGRESS_LOG.md) dosyasında tutulmakta olup proje yol haritası özeti aşağıdadır:

| Aşama | Sorumlu Grup Üyesi | Tamamlanan Çalışma | Durum |
| :---: | :--- | :--- | :---: |
| **Hafta 1–2** | **Yağızhan Burak Yakar** & Ekip | Literatür taraması, eş-tasarım parametre uzayı (`config.py`) ve 3 hareketlilik kinematik motorunun (`kinematics.py`) gerçeklenmesi. | Tamamlandı |
| **Hafta 3** | **Yiğit Sağım** | Vektörel 2B ışın izleme (*raycasting*), duvar oklüzyonlu FoV konileri ve kör nokta tespit sisteminin (`sensors.py`) inşası. | Tamamlandı |
| **Hafta 4** | **Mehmet Berke Terzi** | Kütle/yük ölçekli elektromekanik güç, eyleyici tepe torku ve batarya SoC modelinin (`energy_model.py`) doğrulanması. | Tamamlandı |
| **Hafta 5–6** | **Oğuzhan Malkoç** | 4 endüstriyel tesis ortamı, şişirilmiş A*, K-dönüşü, CPA dinamik kaçınma ve 60 FPS Pygame arayüzünün (`planner.py`, `visualizer.py`) tamamlanması. | Tamamlandı |
| **Hafta 7** | **Mehmet Berke Terzi & Yağızhan B. Yakar** | 180 bölümlük çoklu-tohum deney otomasyonu (`run_experiments.py`), Pareto baskınlık hesabı ve 300 DPI grafiklerin üretimi. | Tamamlandı |
| **Hafta 8** | **Tüm Grup Üyeleri** | 300 DPI sistem mimarisi çizimi, teorik rapor (`docs/THEORETICAL_REPORT.md`), referanslar ve canlı sunum demonstrasyon hazırlığı. | Tamamlandı |

---

## 11. Araştırma Kaynakları, Referanslar ve Özgeçmişler

Detaylı literatür incelemesi ve BibTeX kayıtları için [`references/REFERENCES.md`](references/REFERENCES.md), kapsamlı matematiksel rapor için [`docs/THEORETICAL_REPORT.md`](docs/THEORETICAL_REPORT.md) ve grup üyelerinin özgeçmişleri için [`cv/README.md`](cv/README.md) dizinine başvurabilirsiniz.

1. **Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D.** (2011). *Introduction to Autonomous Mobile Robots* (2nd ed.). MIT Press.
2. **Lynch, K. M., & Park, F. C.** (2017). *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press.
3. **Censi, A.** (2017). "A Class of Co-Design Problems with Cyclic Constraints and Their Solution." *IEEE Robotics and Automation Letters (RA-L)*, 2(1), 96–103.
4. **Deb, K.** (2001). *Multi-Objective Optimization Using Evolutionary Algorithms*. John Wiley & Sons.
5. **Coulter, R. C.** (1992). *Implementation of the Pure Pursuit Path Tracking Algorithm*. Carnegie Mellon University (CMU-RI-TR-92-01).
6. **Mei, Y., Lu, Y. H., Hu, Y. C., & Lee, C. S. G.** (2006). "Deployment of Mobile Robots with Energy and Timing Constraints." *IEEE Transactions on Robotics*, 22(3), 507–522.
