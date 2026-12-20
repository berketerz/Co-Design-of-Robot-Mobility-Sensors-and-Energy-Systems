# Akademik Teorik Rapor: Robot Hareketliliği, Sensörler ve Enerji Sistemlerinin Eş-Tasarımı (Co-Design)

**Ders:** Robotik Tasarım ve Uygulamalar — **Konu 25**  
**Grup Üyeleri:** Yağızhan Burak Yakar · Yiğit Sağım · Oğuzhan Malkoç · Mehmet Berke Terzi  
**Rapor Türü:** Sistem-Seviyesi Eş-Tasarım (*Co-Design*) Matematiksel Modelleme ve Deneysel Pareto Analizi

---

## 1. Giriş ve Eş-Tasarım (Co-Design) Probleminin Doğası

Geleneksel mobil robot tasarım süreçleri ardışık (*sequential*) bir mühendislik sırası izler: önce mekanik şasi ve tekerlek mimarisi seçilir, ardından üzerine görev sensörleri yerleştirilir, son aşamada ise batarya ve motor sürücüleri boyutlandırılır. Ancak Censi (2017) tarafından formüle edilen **Robotik Eş-Tasarım (Co-Design)** teorisine göre robotun alt sistemleri arasında **döngüsel kısıtlar (cyclic constraints)** bulunur:

1. **Algılama $\rightarrow$ Enerji & Kütle Kuplajı:** Kör noktaları ortadan kaldırmak için seçilen yüksek çözünürlüklü 360° LiDAR ve yerleşik GPU işlemcisi (`65 W`, `4.6 kg`), sürekli güç tüketimini ve taşınan toplam kütleyi artırarak batarya çalışma süresini kısaltır.
2. **Hareketlilik $\rightarrow$ Algılama Kuplajı:** Holonomik olmayan ve minimum dönüş yarıçapı kısıtı ($R_{\min} > 0$) bulunan bir Ackermann şasisi, dar koridorlarda geri manevra (K-dönüşü) yapmak zorundadır. Bu kinematik zorunluluk, arka görüş sensörü bulunmayan (`MINIMAL`) bir algılama paketinde doğrudan arka kör nokta çarpışmalarına yol açar.
3. **Hareketlilik $\rightarrow$ Eyleyici & Enerji Kuplajı:** Holonomik çeviklik sağlayan Mecanum tekerlekler, 45° açılı çevre makaralarındaki kayma sürtünmesi nedeniyle aktarma verimini ($\eta = 0.62$) düşürür; yüksek faydalı yük (`50 kg`) altında çekiş gücü gereksinimini katlayarak sabit batarya bütçesini tüketir.

Bu raporda, söz konusu kuple tasarım uzayı analitik olarak modellenmiş ve 180 bağımsız fizik simülasyonu üzerinden nicel olarak doğrulanmıştır.

---

## 2. Robot Hareketliliği (Mobility) ve Kinematik Modeller

Mobil bir robotun düzlemsel konfigürasyon uzayı $\mathbf{q} = [x, y, \theta]^T \in SE(2)$ ile tanımlanır. Gövde eksen takımındaki (*body frame*) anlık hız vektörü $\mathbf{v}_b = [v_x, v_y, \omega]^T$ ile dünya eksen takımı arasındaki dönüşüm:

$$\begin{bmatrix}\dot{x} \\ \dot{y} \\ \dot{\theta}\end{bmatrix} = \begin{bmatrix}\cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1\end{bmatrix}\begin{bmatrix}v_x \\ v_y \\ \omega\end{bmatrix}$$

Simülasyon motorunda (`src/kinematics.py`), ayrık zaman adımında ($\Delta t = 0.05\text{ s}$) yönelim kaymasını minimize etmek için ikinci mertebeden orta nokta (*Runge-Kutta 2*) entegrasyonu uygulanmıştır.

### 2.1. Diferansiyel Sürüş Kinematiği (`DIFF_DRIVE`)
İki bağımsız tahrik tekerleği (iz genişliği $W = 0.46\text{ m}$, tekerlek yarıçapı $r = 0.09\text{ m}$) ve dengeleyici sarhoş tekerlerden oluşan yapıda yanal kaymama (*no-lateral-slip*) Pfaffian kısıtı geçerlidir:

$$-\dot{x}\sin\theta + \dot{y}\cos\theta = v_y = 0$$

Bu kısıt nedeniyle sistem **holonomik değildir** (*nonholonomic*); yanal (*strafe*) hareket yapamaz. Doğrusal hız $v = v_x$ ve açısal hız $\omega$, sol ve sağ tekerlek açısal hızlarına ($\omega_L, \omega_R$) şu şekilde eşlenir:

$$\omega_L = \frac{v - \frac{W}{2}\omega}{r}, \qquad \omega_R = \frac{v + \frac{W}{2}\omega}{r}, \qquad R_{\text{dönüş}} = \frac{v}{\omega}$$

$\omega_L = -\omega_R$ seçildiğinde $v = 0$ ve $R_{\min} = 0$ elde edilir; yani robot dar koridor köşelerinde ek alan süpürmeden **yerinde dönebilir**.

### 2.2. Ackermann Yönlendirme Kinematiği (`ACKERMANN`)
Otomobil benzeri ön aks yönlendirmeli platform, aks mesafesi $L = 0.56\text{ m}$ ve maksimum direksiyon açısı $|\delta| \le \delta_{\max} = 30.5^\circ$ ($0.532\text{ rad}$) olan **kinematik bisiklet modeli** ile temsil edilir:

$$\dot{x} = v \cos\theta, \qquad \dot{y} = v \sin\theta, \qquad \dot{\theta} = \frac{v}{L}\tan\delta$$

Bu denklemlerden iki kritik fiziksel kısıt doğar:
1. **Minimum Dönüş Yarıçapı:**
   $$R_{\min} = \frac{L}{\tan\delta_{\max}} = \frac{0.56}{\tan(30.5^\circ)} \approx 0.950\text{ m}$$
   Genişliği $2 R_{\min} \approx 1.90\text{ m}$'den dar koridorlarda tek hamlede $180^\circ$ U-dönüşü geometrik olarak imkânsızdır; yerel kontrolcü (`src/planner.py`) ters direksiyon açısıyla ($\delta = -\text{sign}(e_\theta)\delta_{\max}$) çok noktalı ileri-geri **K-dönüşü** yapmak zorundadır.
2. **Sıfır Hızda Sıfır Dönüş:** $v = 0 \implies \dot{\theta} = 0$ olduğundan robot yerinde yönelim değiştiremez. Buna karşın tek tahrik motoru ve saf yuvarlanma geometrisi sayesinde en düşük yuvarlanma sürtünmesine ($\mu_r = 0.023$) ve en yüksek aktarma verimine ($\eta = 0.88$) sahiptir.

### 2.3. Mecanum Tekerlek Kinematiği (`MECANUM`)
Tekerlek çevresine $45^\circ$ açıyla dizilmiş serbest makaralara (*rollers*) sahip dört bağımsız tekerlek ($r = 0.085\text{ m}$, yarı-aks boyları $l_x = 0.25\text{ m}, l_y = 0.24\text{ m}$), düzlemdeki 3 serbestlik derecesini $(v_x, v_y, \omega)$ tam **holonomik** olarak kontrol eder (Lynch & Park, 2017):

$$\begin{bmatrix}\omega_{FL} \\ \omega_{FR} \\ \omega_{RL} \\ \omega_{RR}\end{bmatrix} = \frac{1}{r}\begin{bmatrix} 1 & -1 & -(l_x + l_y) \\ 1 & 1 & (l_x + l_y) \\ 1 & 1 & -(l_x + l_y) \\ 1 & -1 & (l_x + l_y) \end{bmatrix}\begin{bmatrix}v_x \\ v_y \\ \omega\end{bmatrix}$$

Bu yapı sayesinde robot gövdesini hiç döndürmeden ($\omega = 0, v_x = 0, v_y \neq 0$) dar yükleme ceplerine yanal kayarak girebilir ve dinamik engellerden anında yanal kaçış yapabilir. Ancak kuvvet vektörlerinin birbirini sönümleyen iç bileşenleri ve süreksiz makara teması yüzünden yuvarlanma direnci yüksektir ($\mu_r = 0.052$, yanal çarpan $\kappa_{\text{yanal}} = 1.34$) ve aktarma verimi $\eta = 0.62$ seviyesine düşer.

---

## 3. Sensör Yerleşimi Optimizasyonu, Görüş Alanı (FoV) ve Kör Nokta Analizi

Algılama alt sistemi (`src/sensors.py`), gövde üzerinde $(\Delta x_s, \Delta y_s, \phi_s)$ ofsetiyle konumlandırılmış sensör konilerinin birleşiminden oluşur. Her koni $\Theta_{\text{FoV}}$ açısal açıklığa ve $d_{\max}$ menzile sahiptir:

| Sensör Paketi | Konfigürasyon ve Yerleşim | Güç ($P_s + P_c$) | Ek Kütle | Maliyet | Teorik Açısal Kör Nokta |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **`MINIMAL`** | Ön Kamera/Ultrasonik: $\Theta_{\text{FoV}} = 90^\circ$ ($[-45^\circ, +45^\circ]$), $d_{\max}=4.2\text{ m}$ | $4 + 8 = \mathbf{12\text{ W}}$ | $0.8\text{ kg}$ | $\$380$ | **$270^\circ$** (Tüm yanlar ve arka kör) |
| **`BALANCED`** | Ön LiDAR ($180^\circ$, $6.2\text{ m}$) + Arka Yakınlık ($75^\circ$, $2.8\text{ m}$) | $11 + 17 = \mathbf{28\text{ W}}$ | $2.2\text{ kg}$ | $\$1,200$ | **$105^\circ$** (Arka-çeyrek $[\pm 90^\circ, \pm 142.5^\circ]$) |
| **`FULL_360`** | Çok Katmanlı $360^\circ$ LiDAR ($8.2\text{ m}$) + Edge GPU Algı Birimi | $24 + 41 = \mathbf{65\text{ W}}$ | $4.6\text{ kg}$ | $\$2,950$ | **$0^\circ$** (Yalnızca duvar arkası oklüzyon) |

### Sabit Kerterizli (Constant-Bearing) Kavşak Kör Nokta Teoremi
Robot bir kavşağa $v_r \approx 1.0\text{ m/s}$ hızla yaklaşırken dik koridordan $v_o \approx 1.15\text{ m/s}$ hızla gelen dinamik bir işçi/el arabası, robot gövde eksenine göre sabit bir bağıl kerteriz açısıyla ($\beta$) yaklaşır:

$$\beta = \arctan\left(\frac{v_o}{v_r}\right) = \arctan\left(\frac{1.15}{1.00}\right) \approx 49^\circ > 45^\circ$$

Bu geometrik gerçek nedeniyle, $\pm 45^\circ$ görüş sınırına sahip `MINIMAL` sensör paketi, dik kavşaktan gelen dinamik engeli **çarpışma anına kadar hiçbir zaman FoV içinde göremez**. Buna karşın $\pm 90^\circ$ ön kapsama sunan `BALANCED` paketi dikey kesicileri erkenden yakalayarak En Yakın Yaklaşım Noktası (*Closest Point of Approach - CPA*) algoritmasıyla yol verir; diyagonal arka-çeyrekten ($\pm 115^\circ$) yaklaşan hızlı çekicileri ise yalnızca `FULL_360` algılayabilir.

---

## 4. Eyleyici Boyutlandırma (Actuator Sizing) ve Enerji Modellemesi

Toplam kütle $M = m_{\text{şasi}} + m_{\text{sensör}} + m_{\text{batarya}} + m_{\text{yük}}$ için (`src/energy_model.py`):

1. **Çekiş Gücü ($P_{\text{çekiş}}$):**
   $$F_{\text{yuv},x} = \mu_r M g, \qquad F_{\text{yuv},y} = \kappa_{\text{yanal}} \mu_r M g$$
   $$P_{\text{çekiş}} = \frac{F_{\text{yuv},x}|v_x| + F_{\text{yuv},y}|v_y| + M\max(0, a_x v_x) + M\max(0, a_y v_y)}{\eta} + P_{\text{bekleme}}$$
2. **Dönüş ve Yönlendirme Gücü ($P_{\text{dönüş}}$):** Gövde atalet momenti $I_{zz} = \frac{1}{12}M(L_r^2 + W_r^2)$ ve tekerlek/makara yanal sürüklenme katsayısı $k_{\text{scrub}}$ üzerinden:
   $$P_{\text{dönüş}} = \frac{k_{\text{scrub}} |\omega| (M / 35) + I_{zz}\max(0, \alpha \omega)}{\eta}$$
3. **Eyleyici Başına Tepe Tork Boyutlandırması ($\tau_{\text{motor}}$):**
   $$\tau_{\text{teker}} = \frac{F_{\text{toplam\_çekiş}} \cdot r}{N_{\text{motor}} \cdot \eta}$$
   Deneysel sonuçlarımızda `50 kg` ağır yük altında tek tahrik motorlu ($N_{\text{motor}}=1$) Ackermann şasisi **`33.24 Nm`** tekerlek torku gerektirirken, iki motorlu ($N_{\text{motor}}=2$) Diferansiyel Sürüş **`12.17 Nm`**, dört motorlu ($N_{\text{motor}}=4$) Mecanum ise düşük verime rağmen yük paylaşımı sayesinde motor başına **`15.22 Nm`** tepe tork gerektirmiştir. Bu bulgu, eyleyici sayısının tork/kütle/maliyet boyutlandırmasındaki doğrudan etkisini gösterir.
4. **Batarya Enerji Bütçesi:** Görev enerjisi $E(T) = \frac{1}{3600}\int_0^T (P_{\text{çekiş}} + P_{\text{dönüş}} + P_{\text{sensör}} + P_{\text{hesaplama}})\,dt$ olarak entegre edilir ve $E(T) \ge E_{\text{bat}} = 3.20\text{ Wh}$ olduğunda görev `BATTERY_DEPLETED` hatasıyla başarısız olur.

---

## 5. Deneysel Veri Analizi: Neden Bir Değişkeni İyileştirmek Diğerini Bozar?

`results/data/codesign_results.csv` dosyasındaki 180 simülasyon koşusundan elde edilen somut sayısal ödünleşimler:

### Ödünleşim 1: Çeviklik (Mecanum) vs. Ağır Yük Enerji Dayanıklılığı
- **Dar Koridorlar (`5 kg` yük):** `MECANUM+BALANCED` `%100` başarı sağlar ve sıkışık yanal ceplerde yanal *strafe* sayesinde dönüş süresini minimuma indirir.
- **Ağır Yük Taşıma (`50 kg` yük, `~72 m` rota):** Toplam kütle `94.3 kg`'a çıktığında Mecanum'un $\eta=0.62$ verimi ve $\mu_r=0.052$ makara direnci ortalama güç çekişini **`188.2 W`** seviyesine taşır. Üç Mecanum konfigürasyonunun tamamı (`MINIMAL`, `BALANCED`, `FULL_360`) hedefe ulaşamadan `3.20 Wh` bataryayı tüketerek **`%0.0` başarıda** kalır. Aynı `50 kg` yükü `ACKERMANN+MINIMAL` yalnızca **`1.540 Wh`** enerjiyle (`%51.9` batarya arttrarak!) **`%100` başarıyla** taşır.

### Ödünleşim 2: Tam Görüş Alanı (`FULL_360`) vs. Görev Menzili ve Maliyet
- **Dinamik Kalabalık Tesis:** `MECANUM+MINIMAL` (`12 W`, `$4,050`) yan kör noktalar yüzünden ortalama `1.44 s` içinde çarpışarak **`%0.0`** başarı alırken; `MECANUM+FULL_360` (`65 W`, `$6,620`) saha kapsamasını `%5.5`'ten **`%93.5`'e** çıkarır ve dinamik kavşak başarısını **`%60.0`'a** yükselterek tüm platformlar arasında birinci olur.
- **Karşı Bedel:** Aynı `FULL_360` sensör paketi `DIFF_DRIVE` şasisine **Ağır Yük (`50 kg`)** görevinde takıldığında, `DIFF_DRIVE+MINIMAL` ile **`1.804 Wh` (`%100` başarı)** olan tüketimi **`3.048 Wh`'ye** taşır; uzun tohumlarda batarya tükenmesine yol açarak görev başarısını **`%100`'den `%60`'a düşürür** ve platform maliyetini `$2,650`'den `$5,220`'ye (`+%97` artış) çıkarır.

### Ödünleşim 3: Düz Hat Verimi (Ackermann) vs. Geometrik Manevra Kısıtı ($R_{\min}$)
- **Uzun Menzil Geniş Depo:** `ACKERMANN+MINIMAL` **`0.797 Wh`** ile tüm tasarım uzayının en düşük enerji tüketimini gerçekleştirir (`MECANUM+FULL_360`'tan **3.47 kat daha verimli**).
- **Dar Koridorlar:** $R_{\min} = 0.95\text{ m}$ kısıtı nedeniyle Ackermann keskin U-dönüşlerini tek seferde alamaz. `ACKERMANN+MINIMAL` geri K-dönüşü sırasında arka sensörü olmadığı için **`%0.0`** başarıda kalır; arka sensörlü `ACKERMANN+BALANCED` `%100` başarıya ulaşsa da çok noktalı ileri-geri manevralar yüzünden tamamlama süresi **`74.05 s`**'ye uzar (`DIFF_DRIVE+BALANCED`: **`52.83 s`**).

---

## 6. Çok Amaçlı Pareto Optimizasyonu ve Endüstriyel Görev Seçim Rehberi

`results/data/pareto_front.csv` analizine göre:
- **2-Amaçlı (Enerji - Etkin Süre) Pareto-Optimal Çözümler:** `ACKERMANN+MINIMAL` (`0.687 Wh` genel ort.) ve `DIFF_DRIVE+MINIMAL` (`0.863 Wh`, `%75` genel başarı, `61.83 s` etkin süre).
- **Çok Boyutlu Eş-Tasarım (Enerji, Süre, Kör Nokta Güvenliği, Maliyet, Başarı) Pareto Cephesi:** Yukarıdaki iki çözüme ek olarak güvenlik/algılama uçlarını domine eden `DIFF_DRIVE+FULL_360` (`0.20` ort. kör nokta ihlali) ve `ACKERMANN+FULL_360` (`0.35` ihlal, ağır yükte `%100` güvenli taşıma) baskılanmayan (*non-dominated*) Pareto sınırını oluşturur.

### Endüstriyel Görev Profillerine Göre Mühendislik Platform Seçim Matrisi

| Endüstriyel Görev Profili | Önerilen Eş-Tasarım Seçimi | Mühendislik Gerekçesi |
| :--- | :--- | :--- |
| **1. Geniş Koridorlu Lojistik Depo & Ağır Palet Taşıma (50+ kg, Uzun Menzil)** | **`ACKERMANN + BALANCED`** *(veya izole hatlarda `ACKERMANN + MINIMAL`)* | $\eta=0.88$ aktarma verimi ve düşük yuvarlanma sürtünmesiyle ağır yüklerde batarya ömrünü maksimize eder; insan trafiği az olduğundan `65 W` GPU yüküne gerek yoktur. |
| **2. Yüksek Yoğunluklu Dar Raf Koridorları (Keskin 90°/180° Dönüşler, Orta Yük)** | **`DIFF_DRIVE + BALANCED`** | $R_{\min}=0$ yerinde dönüş yeteneğiyle dar koridorları K-dönüşüne gerek kalmadan hızlı (`~52.8 s`) ve ekonomik (`1.00 Wh`, `$3,470`) tamamlar. |
| **3. İnsan-Robot Ortak Çalışma Alanı & Sıkışık Makine Besleme Cepleri** | **`MECANUM + FULL_360`** *(Kısa görev döngüsü + sık fırsat şarjı ile)* | Holonomik yanal kaçınma ($v_y$) ve $360^\circ$ sıfır kör noktalı algılama sayesinde dinamik kalabalık kavşaklarda en yüksek çarpışmasız sağkalımı sağlar; yüksek güç çekişi (`188 W`) istasyon içi kablosuz hızlı şarj ile dengelenmelidir. |
| **4. Bütçe Kısıtlı Genel Amaçlı Fabrika İçi Kurye Robotu** | **`DIFF_DRIVE + MINIMAL / BALANCED`** | En düşük yatırım maliyeti (`$2,650 – $3,470`), düşük motor başına tork gereksinimi (`~11.8 Nm`) ve tüm senaryolar ortalamasında en yüksek genel görev başarısı (`%75`). |

---

## 7. Sonuç

Bu çalışma, mobil robot tasarımında hareketlilik kinematiği, sensör görüş alanı (FoV) ve batarya enerji bütçesinin birbirinden ayrı optimize edilemeyeceğini göstermiştir. Elde edilen Pareto cephesi ve senaryo başarı ısı haritası, **evrensel olarak en iyi tek bir robot konfigürasyonunun bulunmadığını**; optimal robot mimarisinin ancak hedef tesisin koridor geometrisi, dinamik engel yoğunluğu, taşınacak faydalı yük kütlesi ve batarya enerji bütçesi birlikte (*Co-Design*) çözüldüğünde belirlenebileceğini kanıtlamaktadır.
