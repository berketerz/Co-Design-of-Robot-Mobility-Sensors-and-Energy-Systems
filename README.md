# Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı (Co-Design of Robot Mobility, Sensors and Energy Systems)

**Ders:** Robotik Tasarım ve Uygulamalar — **Konu 25**  
**Dil & Teknoloji Yığını:** Python 3.10+, Pygame (60 FPS Gerçek Zamanlı 2B Fizik & Işın İzleme), NumPy, SciPy, Pandas, Matplotlib (300 DPI)

---

## 1. Proje Amacı ve Problem Tanımı

Endüstriyel otonom mobil robotların (AMR / AGV) tasarımında hareketlilik mekanizması (*mobility*), algılama mimarisi (*sensor placement & Field of View*) ve enerji/eyleyici boyutu (*actuator sizing & battery budget*) genellikle birbirinden bağımsız alt problemler olarak ele alınır. Oysa gerçek bir üretim veya lojistik tesisinde bu üç alt sistem **kuvvetli biçimde birbirine bağlıdır (coupled)**:

- Robotun dar koridorlarda ve yanal yükleme ceplerinde çevikliğini artırmak için **Mecanum (Holonomik)** tekerlek seçilmesi; 45° açılı makaraların kayma sürtünmesi ($\eta \approx 0.62$) ve dört bağımsız motorun ek kütlesi nedeniyle enerji tüketimini dramatik biçimde artırır ve ağır yüklerde bataryanın görev ortasında tükenmesine (`BATTERY_DEPLETED`) yol açar.
- Uzun düz koridorlarda en yüksek aktarma verimine ($\eta \approx 0.88$) sahip **Ackermann Yönlendirmeli** şasi seçilmesi; minimum dönüş yarıçapı kısıtı ($R_{\min} = L / \tan\delta_{\max} \approx 0.95\text{ m}$) yüzünden dar koridorlarda çok noktalı ileri-geri (K-dönüşü) manevralarını zorunlu kılar ve dinamik engeller karşısında yanal kaçınma kabiliyetini ortadan kaldırır.
- Kör noktaları sıfırlamak amacıyla **360° Çok Katmanlı LiDAR + Edge GPU** (`65 W` sürekli güç, `4.6 kg` ek kütle, `$2,950` maliyet) eklenmesi; çarpışma riskini minimize ederken sürekli aviyonik enerji çekişini 5.4 katına çıkararak taşıma menzilini kısaltır.

**Temel Bilimsel Hipotez:** *Endüstriyel mobil robotikte tüm görev profillerini aynı anda domine eden tek bir "en iyi" robot yoktur.* Bir tasarım değişkenindeki iyileştirme (ör. omnidireksiyonel çeviklik veya 360° görüş alanı), zorunlu olarak başka bir performans metriğini (enerji verimliliği, görev menzili, eyleyici torku veya platform maliyeti) kötüleştirir. Bu proje, söz konusu sistem-seviyesi ödünleşimi (*system-level co-design trade-off*) fizik tabanlı 2B simülasyon ve **Çok Amaçlı Pareto Cephesi (Pareto Front)** analiziyle deneysel olarak kanıtlar.

---

## 2. Kapsam ve İş Paketleri (5 Kişilik Ekip Dağılımı)

Proje, üniversite değerlendirme rubriğine uygun olarak 5 eşdeğer mühendislik iş paketine (İP) ayrılmıştır:

| İş Paketi | Sorumlu Ekip Üyesi | Teknik Kapsam ve Teslimatlar | İlgili Modüller |
| :--- | :--- | :--- | :--- |
| **İP-1** | **Üye 1** *(Kinematik & Mekanik)* | Diferansiyel sürüş, Ackermann bisiklet modeli ($R_{\min}$ kısıtı) ve 4 tekerlekli Mecanum holonomik kinematik motoru; tekerlek hız doyumu ve ivme limitleri. | `src/config.py`, `src/kinematics.py` |
| **İP-2** | **Üye 2** *(Algılama & Işın İzleme)* | Vektörel 2B ışın izleme (*Ray-AABB* & *Ray-Circle*), sensör yerleşimi, FoV poligonları, kısa süreli engel belleği ve kör nokta (*blind-spot*) tehlike tespiti. | `src/sensors.py` |
| **İP-3** | **Üye 3** *(Enerji & Eyleyici Boyutlandırma)* | Kütle + faydalı yük ölçekli çekiş gücü, makara/lastik kayma verimi, dönüş kayıpları, sensör/GPU sürekli Watt çekişi, batarya SoC (%) ve tepe tork (Nm) hesabı. | `src/energy_model.py` |
| **İP-4** | **Üye 4** *(Planlama & Etkileşimli Simülasyon)* | Şişirilmiş ızgara üzerinde A* küresel planlama, Ackermann K-dönüşü durum makinesi, CPA öngörülü dinamik kaçınma ve 60 FPS Türkçe Pygame arayüzü. | `src/environment.py`, `src/planner.py`, `src/visualizer.py`, `main.py` |
| **İP-5** | **Üye 5** *(Pareto Optimizasyonu & Akademik Analiz)* | 180 bölümlük çoklu-tohum deney otomasyonu, çok amaçlı Pareto baskınlık hesabı, 300 DPI akademik grafikler ve teorik eş-tasarım raporu. | `src/metrics.py`, `run_experiments.py`, `docs/THEORETICAL_REPORT.md` |

---

## 3. Sistem Mimarisi

```text
+-----------------------------------------------------------------------------------+
|                     EŞ-TASARIM (CO-DESIGN) KONFİGÜRASYON UZAYI                    |
|   [Hareketlilik: DIFF_DRIVE | ACKERMANN | MECANUM]  x  [Sensör: MIN | BAL | 360]  |
|                 x  [Yük: 0 / 20 / 50 kg]  x  [4 Endüstriyel Tesis]                |
+-----------------------------------------+-----------------------------------------+
                                          |
                                          v
+-----------------------------------------------------------------------------------+
|                        ENTEGRE ROBOT AJANI (src/robot.py)                         |
|                                                                                   |
|  +-----------------------+    Algılanan     +----------------------------------+  |
|  |  2B Raycast Sensör    |   Engel Haritası |  Hareketlilik-Duyarlı Planlayıcı |  |
|  |    (src/sensors.py)   +----------------->|         (src/planner.py)         |  |
|  | - FoV Konileri        |   (Kör Noktalar  | - 8-Komşuluklu A* Küresel Rota   |  |
|  | - Duvar Oklüzyonu     |    Gizlidir!)    | - CPA Öngörülü Dinamik Yol Verme |  |
|  | - Kör Nokta Sayacı    |                  | - Pivot / K-Dönüşü / Strafe      |  |
|  +-----------+-----------+                  +-----------------+----------------+  |
|              ^                                                |                   |
|              | Gerçek Dünya Durumu         Kontrol Komutu     | (vx, vy, omega,   |
|              | (Duvarlar & İşçiler)        (Hız & Direksiyon) v  steer_cmd)       |
|  +-----------+-----------+                  +-----------------+----------------+  |
|  | Endüstriyel Tesis     |<-----------------+      Kinematik Fizik Motoru      |  |
|  | (src/environment.py)  |  Yeni Konum      |       (src/kinematics.py)        |  |
|  | - Raflar & Dar Cepler |  (x, y, theta)   | - DiffDrive (vy=0, R_min=0)      |  |
|  | - Dinamik İşçiler     |                  | - Ackermann (R_min=L/tan(delta)) |  |
|  +-----------------------+                  | - Mecanum (4 Teker Jakobiyen)    |  |
|                                             +-----------------+----------------+  |
|                                                               |                   |
|                                                               v                   |
|                                             +-----------------+----------------+  |
|                                             |  Eyleyici & Enerji Sistemi       |  |
|                                             |     (src/energy_model.py)        |  |
|                                             | P_top = P_çekiş + P_dönüş        |  |
|                                             |       + P_sensör + P_hesaplama   |  |
|                                             | -> SoC (%), Enerji (Wh), Tork(Nm)|  |
|                                             +-----------------+----------------+  |
+-----------------------------------+---------------------------+-------------------+
                                    |                           |
                 +------------------+                           +------------------+
                 v                                                                 v
+----------------------------------------+       +----------------------------------+
|  60 FPS Etkileşimli Pygame Simülatörü  |       | Otomatik Deney & Pareto Paketi   |
|     (main.py & src/visualizer.py)      |       | (run_experiments.py & metrics.py)|
| - Canlı FoV Poligonu & Kör Nokta İkazı |       | - 180 Bölüm CSV Veri Kaydı       |
| - Yönlendirilebilir Teker/Makara Çizimi|       | - 2B & Çok Boyutlu Pareto Sınırı |
| - Canlı Türkçe Telemetri HUD Paneli    |       | - 4 Adet 300 DPI Akademik Grafik |
+----------------------------------------+       +----------------------------------+
```

---

## 4. Kullanılan Yöntemler ve Algoritmalar

### 4.1. Hareketlilik Kinematikleri (`src/kinematics.py`)
1. **Diferansiyel Sürüş (`DIFF_DRIVE`):** Holonomik olmayan (*nonholonomic*) yanal kaymasız ($v_y = 0$) tek-teker (*unicycle*) modeli. Sol ve sağ tekerlek açısal hızları $\omega_{L,R} = (v \mp \omega W / 2)/r$ denklemiyle hesaplanır. Minimum dönüş yarıçapı $R_{\min} = 0$ olduğundan dar köşelerde yerinde dönebilir (*in-place pivot*).
2. **Ackermann Yönlendirme (`ACKERMANN`):** Aks mesafesi $L = 0.56\text{ m}$ ve maksimum direksiyon açısı $\delta_{\max} = 30.5^\circ$ olan kinematik bisiklet modeli:
   $$\dot{x} = v \cos\theta, \quad \dot{y} = v \sin\theta, \quad \dot{\theta} = \frac{v}{L}\tan\delta, \quad R_{\min} = \frac{L}{\tan\delta_{\max}} \approx 0.95\text{ m}$$
   Doğrusal hız sıfırken ($v=0$) yönelim değiştiremez ($\dot{\theta}=0$). Hedef nokta $R_{\min}$ erişilmez dönüş dairesi içine düştüğünde yerel planlayıcı otomatik olarak ters direksiyonlu **ileri-geri K-dönüşü** başlatır.
3. **Mecanum Tekerlek (`MECANUM`):** Gövde düzleminde tam 3-DoF holonomik $(v_x, v_y, \omega)$ hareket üreten 45° açılı çevre makaralı dört tekerlek modeli:
   $$\begin{bmatrix}\omega_{FL} \\ \omega_{FR} \\ \omega_{RL} \\ \omega_{RR}\end{bmatrix} = \frac{1}{r}\begin{bmatrix} 1 & -1 & -(l_x + l_y) \\ 1 & 1 & (l_x + l_y) \\ 1 & 1 & -(l_x + l_y) \\ 1 & -1 & (l_x + l_y) \end{bmatrix}\begin{bmatrix}v_x \\ v_y \\ \omega\end{bmatrix}$$

### 4.2. 2B Işın İzleme (Raycasting), FoV ve Kör Nokta Fiziği (`src/sensors.py`)
- Her fizik adımında ($20\text{ Hz}$) vektörel *Slab (Ray-AABB)* ve analitik *Ray-Circle* kesişimi ile gerçek duvar oklüzyonlu görüş alanı hesaplanır.
- **Gerçek Algı-Bağımlı Navigasyon:** Yerel kontrolcü haritada kayıtlı olmayan zemin paletlerini ve hareketli işçileri **yalnızca aktif sensör FoV konisi içine girdiklerinde** algılar ve kısa süreli belleğe kaydeder.
- `MINIMAL` (Ön 90°, `12 W`), `BALANCED` (Ön 180° + Arka 75°, `28 W`) ve `FULL_360` (360° LiDAR + GPU, `65 W`) paketleri arasında sabit kerterizli (*constant-bearing*) kavşak çarpışmaları ve geri manevra kör noktaları doğal olarak ortaya çıkar.

### 4.3. Eyleyici Boyutlandırma ve Elektromekanik Enerji Modeli (`src/energy_model.py`)
Toplam sistem kütlesi $M = m_{\text{şasi}} + m_{\text{sensör}} + m_{\text{batarya}} + m_{\text{yük}}$ olmak üzere her adımda anlık elektriksel güç çekişi:
$$P_{\text{toplam}}(t) = \frac{F_{\text{yuvarlanma}}|v_x| + \kappa_{\text{yanal}}F_{\text{yuvarlanma}}|v_y| + M\max(0, a_x v_x) + M\max(0, a_y v_y)}{\eta_{\text{aktarma}}} + P_{\text{bekleme}} + P_{\text{dönüş}}(\omega, \alpha, M) + P_{\text{sensör}} + P_{\text{hesaplama}}$$
Burada aktarma verimi Ackermann için $\eta = 0.88$, Diferansiyel Sürüş için $\eta = 0.82$ ve makara kaymalı Mecanum için $\eta = 0.62$'dir. Tek görevlik hızlı şarj batarya bütçesi **$E_{\text{bat}} = 3.20\text{ Wh}$** olarak tanımlanmıştır.

### 4.4. Çok Amaçlı Tasarım Optimizasyonu (`src/metrics.py`)
9 eş-tasarım konfigürasyonu üzerinde vektörel amaç fonksiyonu $\mathbf{J}(d) = [E_{\text{ort}}, T_{\text{etkin}}, N_{\text{kör\_nokta}}, C_{\text{maliyet}}, 100 - \text{Başarı}\%]$ minimize edilerek baskılanmayan (*non-dominated*) **Pareto Cephesi** analitik olarak çıkarılır.

---

## 5. Simülasyon Ortamı ve Etkileşimli Kontroller

`python main.py` komutu çalıştırıldığında 60 FPS akıcılığında endüstriyel karanlık temalı simülasyon penceresi açılır. Sağ panelde anlık güç (W), kalan batarya (%), harcanan enerji (Wh), tepe eyleyici torku (Nm), saha FoV kapsama oranı (%), kör nokta ihlalleri ve platform maliyeti ($) canlı olarak izlenir.

| Tuş | İşlev | Açıklama |
| :---: | :--- | :--- |
| `1` | **Diferansiyel Sürüş** | `DIFF_DRIVE` şasisine geçer ($R_{\min}=0$, 2 yan tekerlek, $\eta=82\%$). |
| `2` | **Ackermann Yönlendirme** | `ACKERMANN` şasisine geçer (ön direksiyon açılı tekerlekler, $R_{\min}=0.95\text{ m}$, $\eta=88\%$). |
| `3` | **Mecanum Tekerlek** | `MECANUM` holonomik şasiye geçer (45° diyagonal makaralar, yanal *strafe*, $\eta=62\%$). |
| `S` | **Sensör Paketi Değiştir** | `MINIMAL` (90°, 12W) $\rightarrow$ `BALANCED` (180°+Arka, 28W) $\rightarrow$ `FULL_360` (360°, 65W). |
| `P` | **Faydalı Yük Değiştir** | `0 kg` $\rightarrow$ `20 kg` $\rightarrow$ `50 kg` yük kasası (anlık güç ve tork artışını gözlemleyin). |
| `L` | **Tesis Yerleşimi Değiştir** | *Geniş Depo* $\rightarrow$ *Dar Koridorlar* $\rightarrow$ *Sıkışık Yükleme Alanı* $\rightarrow$ *Dinamik Kalabalık Tesis*. |
| `F` | **FoV Işın Katmanı** | Yarı saydam 2B ışın izleme (raycasting) görüş poligonunu açar/kapatır. |
| `R` | **Bölümü Sıfırla** | Aktif konfigürasyonu başlangıç istasyonuna ve %100 bataryaya sıfırlar. |
| `SPACE` | **Duraklat / Devam** | Fizik motorunu duraklatır veya devam ettirir (`ESC` / `Q`: Çıkış). |

---

## 6. Karşılaştırmalı Deneyler, Pareto Analizi ve Sonuçlar

`run_experiments.py` betiği **9 Platform Konfigürasyonu $\times$ 4 Endüstriyel Senaryo $\times$ 5 Rastgele Tohum = 180 Tam Simülasyon Bölümü** koşturarak ham verileri [`results/data/codesign_results.csv`](results/data/codesign_results.csv) ve Pareto özetini [`results/data/pareto_front.csv`](results/data/pareto_front.csv) dosyalarına kaydetmiştir.

### 6.1. Tüm Senaryolar Üzerinden Eş-Tasarım ve Pareto Özeti (Gerçek Simülasyon Verileri)

| Konfigürasyon (`config_id`) | Genel Başarı (%) | Ort. Süre (s) | Ort. Enerji (Wh) | Hareket / Aviyonik (Wh) | Kalan Batarya (%) | Tepe Tork (Nm) | FoV Kapsama (%) | Ort. Kör Nokta Olayı | Maliyet ($) | Pareto (2B / 4B) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`DIFF_DRIVE+MINIMAL`** | **%75.0** | 45.58 | 0.8632 | 0.711 / 0.152 | %73.0 | 11.63 | %67.9 | 4.50 | **$2,650** | **Evet / Evet** |
| **`ACKERMANN+MINIMAL`** | %50.0 | **40.80** | **0.6874** | **0.551** / 0.136 | **%78.5** | 31.81 | %61.1 | 3.00 | $2,900 | **Evet / Evet** |
| **`DIFF_DRIVE+BALANCED`** | **%75.0** | 55.15 | 1.3007 | 0.872 / 0.429 | %59.4 | 11.83 | %88.8 | 5.45 | $3,470 | Hayır / Hayır |
| **`ACKERMANN+FULL_360`** | **%75.0** | 53.92 | 1.6802 | 0.707 / 0.974 | %47.5 | 33.24 | %97.3 | 0.35 | $5,470 | Hayır / **Evet** |
| **`ACKERMANN+BALANCED`** | %70.0 | 64.14 | 1.2493 | 0.750 / 0.499 | %61.0 | 32.35 | %91.1 | 5.30 | $3,720 | Hayır / Hayır |
| **`DIFF_DRIVE+FULL_360`** | %70.0 | 53.21 | 1.8314 | 0.871 / 0.961 | %42.8 | 12.17 | %95.0 | **0.20** | $5,220 | Hayır / **Evet** |
| **`MECANUM+BALANCED`** | %60.0 | 54.76 | 2.1845 | 1.759 / 0.426 | %31.8 | 14.84 | %92.4 | 5.60 | $4,870 | Hayır / Hayır |
| **`MECANUM+FULL_360`** | %60.0 | 52.04 | 2.6830 | 1.743 / 0.940 | %16.2 | 15.22 | **%98.3** | 0.65 | $6,620 | Hayır / Hayır* |
| **`MECANUM+MINIMAL`** | %50.0 | 44.94 | 1.6446 | 1.495 / 0.150 | %48.6 | 14.61 | %66.2 | 3.55 | $4,050 | Hayır / Hayır |

> *Not:* `MECANUM+FULL_360` genel ortalamada ağır yük batarya tükenmesi nedeniyle baskılansa da **Dinamik Kalabalık Tesis** senaryosunda **%60 başarı** ile tüm diğer platformları (0%–20%) açık ara geride bırakan tek mimaridir.

---

### 6.2. Üretilen Akademik Grafikler ve Deneysel Bulgular

#### 1) Çok Amaçlı Pareto Cephesi: Enerji Tüketimi vs. Etkin Görev Süresi
![Pareto Enerji vs Süre](results/plots/pareto_energy_vs_time.png)
- **Analiz:** Enerji tüketimi ve ceza-düzeltmeli görev süresi düzleminde `ACKERMANN+MINIMAL` (`0.687 Wh`) minimum enerji ucunu, `DIFF_DRIVE+MINIMAL` (`61.83 s` etkin süre, `%75` genel başarı, `$2,650`) ise çeviklik-maliyet dengesini tutarak 2B Pareto sınırını oluşturur. Güvenlik (kör nokta minimizasyonu) ekseni eklendiğinde `DIFF_DRIVE+FULL_360` (`0.20` kör nokta olayı) ve `ACKERMANN+FULL_360` (`0.35` olay) 4B eş-tasarım Pareto cephesine dahil olur.

#### 2) Senaryo Bazlı Başarı Oranı Isı Haritası ("Tek Bir En İyi Robot Yoktur" Kanıtı)
![Senaryo Başarı Isı Haritası](results/plots/scenario_success_heatmap.png)
- **Uzun Menzil Geniş Depo:** `ACKERMANN+MINIMAL` `%100` başarıyı yalnızca **`0.797 Wh`** enerjiyle tamamlarken, `MECANUM+FULL_360` **`2.767 Wh`** (3.47 kat enerji!) harcar ve uzun tohumlarda batarya tükenmesiyle `%80`'e düşer.
- **Dar Koridor & Keskin Manevra:** `ACKERMANN+MINIMAL` minimum dönüş yarıçapı ($R_{\min}=0.95\text{ m}$) ve arka kör nokta yüzünden **`%0`** başarıda kalırken; `DIFF_DRIVE` ve `MECANUM` tüm sensör paketleriyle **`%100`** başarı sağlar (`DIFF_DRIVE+FULL_360` ort. `51.07 s`; sıkışık yanal ceplerde `MECANUM` `33.75 s` ile en hızlı yanaşmayı yapar).
- **Ağır Yük (50 kg) Dayanıklılık:** Mecanum şasinin makara kayma verimsizliği ($\eta=0.62$) 50 kg yükle birleştiğinde **tüm Mecanum konfigürasyonları `%0` (`BATTERY_DEPLETED`, `3.20 Wh`)** olur! Aynı senaryoda `DIFF_DRIVE+MINIMAL` `%100` (`1.804 Wh`) başarılıyken, `65 W` güç çeken `FULL_360` sensörü eklendiğinde (`DIFF_DRIVE+FULL_360`) toplam tüketim `3.048 Wh`'e çıkar ve batarya tükenmeleri nedeniyle başarı **`%60`'a düşer**! `ACKERMANN` yüksek aktarma verimiyle `%80–%100` başarı korur.
- **Dinamik Kalabalık Tesis:** `MINIMAL` (90° FoV) kullanan tüm robotlar kavşaklara yandan ($\pm 52^\circ$) giren dinamik engelleri kör noktada kaçırarak **`%0`** başarıda kalır. Yalnızca holonomik yanal kaçınma ($v_y$) ve geniş görüş alanını birleştiren **`MECANUM+FULL_360` (`%60`)** ve **`MECANUM+BALANCED` (`%40`)** kalabalık dinamik kavşaklarda yüksek sağkalım gösterir.

#### 3) Alt Sistem Enerji Tüketimi Ayrışımı (Hareketlilik vs. Sensör/GPU)
![Enerji Ayrışımı](results/plots/energy_breakdown_stacked.png)
- **Analiz:** `MINIMAL` (`12 W`) paketten `FULL_360` (`65 W`) pakete geçiş, şasi tipi değişmese dahi görev başına aviyonik enerji yükünü **`~0.14 Wh`'den `~0.97 Wh`'ye** (yaklaşık **7 kat**) yükseltir. Mecanum şaside ise doğrusal çekiş ve makara sürtünmesi tek başına `1.50 – 1.76 Wh` yutarak Ackermann çekiş enerjisinin (`0.55 – 0.75 Wh`) 2.5 katına ulaşır.

#### 4) Dar Koridorlarda Yörünge ve Görüş Alanı (FoV) Karşılaştırması
![Yörünge ve FoV Karşılaştırması](results/plots/trajectory_and_fov_comparison.png)
- **Analiz:** Üstten görünümde `Ackermann + Minimal` dar koridor U-dönüşünde $R_{\min}$ sınırı nedeniyle duvara çarparken (`43.5 s`), `Diff-Drive + Balanced` köşelerde yerinde dönerek `1.14 Wh` enerjiyle hedefe ulaşır; `Mecanum + Full 360°` ise dar geçitleri holonomik olarak tamamlar ancak aynı rota için `3.01 Wh` enerji harcar.

---

## 7. Kurulum ve Çalıştırma

### Gereksinimlerin Yüklenmesi
```bash
pip install -r requirements.txt
```

### 1) Etkileşimli 60 FPS Pygame Simülasyonunu Başlatma
```bash
python main.py
```
*(Başlıksız doğrulama / duman testi için: `python main.py --headless-test 120`)*

### 2) Otomatik Eş-Tasarım Deneylerini, CSV Çıktılarını ve 300 DPI Grafikleri Üretme
```bash
python run_experiments.py
```

---

## 8. Ekip ve Özgeçmişler

Projeyi geliştiren 5 ekip üyesinin iş paketi sorumlulukları ve PDF formatındaki özgeçmişleri için [`cvs/`](cvs/README.md) dizinine bakınız. Detaylı matematiksel türetmeler ve görev profili bazlı mühendislik seçim rehberi [`docs/THEORETICAL_REPORT.md`](docs/THEORETICAL_REPORT.md) raporunda, haftalık geliştirme takibi ise [`docs/PROGRESS_LOG.md`](docs/PROGRESS_LOG.md) dosyasında sunulmuştur.

---

## 9. Akademik Kaynaklar

1. **Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D.** (2011). *Introduction to Autonomous Mobile Robots* (2nd ed.). MIT Press. *(Diferansiyel sürüş, Ackermann ve Mecanum tekerlek kinematikleri, sensör algılama modelleri).*
2. **Lynch, K. M., & Park, F. C.** (2017). *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press. *(Holonomik ve nonholonomik hareket kısıtları, omnidireksiyonel tekerlek Jakobiyenleri, hareket planlama).*
3. **Censi, A.** (2017). "A Class of Co-Design Problems with Cyclic Constraints and Their Solution." *IEEE Robotics and Automation Letters (RA-L)*, 2(1), 96–103. *(Robotik sistemlerde mekanik, algı ve enerji kuplajlı eş-tasarım teorisi).*
4. **Deb, K.** (2001). *Multi-Objective Optimization Using Evolutionary Algorithms*. John Wiley & Sons. *(Pareto baskınlık kavramı, çok amaçlı mühendislik ödünleşim sınırları).*
