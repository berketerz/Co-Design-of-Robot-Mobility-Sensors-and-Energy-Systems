# Mobil robotta hareket, sensör ve enerji ortak tasarımı

**Robot Tasarımı ve Uygulamaları · 2026–2027**

**Grup 4 (G04) · Katalog konusu 25 · 20 Aralık 2026**

*Co-Design of Robot Mobility, Sensors and Energy Systems*

**Grup üyeleri** · Yiğit Sağım, Yağızhan Burak Yakar, Mehmet Berke Terzi ve Oğuzhan Malkoç.

## Özet

Bu proje, aynı endüstriyel yük taşıma görevinde diferansiyel, Ackermann ve Mecanum sürüşlerini karşılaştırır. Python ile geliştirilen 2B simülasyonda robot yükü alır, 90° koridordan geçer ve teslim istasyonuna ulaşmaya çalışır. Dar geçitte hareket serbestliği, sensör yerleşiminin kör bölgelere etkisi ve batarya bütçesi görev başarısını birlikte belirler.

Beş koridor genişliği, üç yük, dört sensör düzeni, üç batarya bütçesi ve üç sürüş modeliyle 540 deterministik koşu yapıldı. 272 koşu teslimatla sonuçlandı. Diferansiyel sürüş 108/180, Mecanum 88/180 ve Ackermann 76/180 teslimat tamamladı. Model ivmeyi, durma noktalarını, tepe tekerlek torkunu, sensörleri işleyen bilgisayarın gücünü ve sensörlerin kütlesi ile fiyatını içerir. 120 mWh bütçede, 0,75 m genişlikte yüksüz Mecanum teslimatı 0,90 s kısalttı; diferansiyel aynı görevde 6,53 mWh daha az enerji harcadı. Ackermann, arka sensör taşıdığında dar köşeden geri manevrayla geçebildi ve art arda teslimatta dönüş yolunu geri giderek kısalttı: 1 Wh ile 1,00 m koridorda 8 teslimat yaptı, diğer iki sürüş 6 teslimatta kaldı.

Zamanlı engel deneyinde yan sensör engeli 8,00. saniyede, yalnız ön sensörlü robot 10,15. saniyede algıladı. Bulgular, kullanılan geometriye, seçilen kontrol stratejilerine ve simülasyon enerji ve fiyat katsayılarına bağlıdır.

**Anahtar kelimeler** · Mobil robot, kinematik, görüş alanı, enerji bütçesi ve Pareto baskınlığı.

<!-- pagebreak -->

## 1. Problem, kapsam ve sistem mimarisi

Endüstriyel tesiste robotun yük alması, sınırlı genişlikte manevra yapması ve mevcut enerjiyle teslimatı tamamlaması gerekir. Proje, görev koşulları değiştiğinde sürüş ve sensör alternatiflerinin hangi üstünlükleri sağladığını katalogdaki ortak tasarım problemi olarak inceler [1].

Censi [8], robotik ortak tasarımda görev kabiliyetleri ile enerji ve maliyet gibi kaynakların birbirini kısıtladığını gösterir. Bu projede bu bağımlılık, aynı görevde sürüş ve sensör seçeneklerini birlikte değiştirip teslimat, süre, enerji, maliyet ve kör açı sonuçlarını karşılaştırarak incelenir.

### Görev geometrisi

10 × 7 m haritada başlangıç (1,00; 2,40) m, yük alma istasyonu (2,00; 2,40) m, köşe (6,00; 2,40) m ve teslim istasyonu (6,00; 6,00) m noktalarındadır. Koridor genişliği, merkez çizgisi ve istasyonlar sabit tutularak değiştirilir. Üç tasarım da 0,28 m yarıçaplı dairesel çarpışma ayak iziyle temsil edilir. Yük alma ve teslim istasyona varışla gerçekleşir. Teslimde gövde yönü serbesttir.

![Dar köşe, istasyonlar ve zamanlı engelin konumu](figures/dar_kose.svg)

*Şekil 1. 1,00 m genişlikte dar köşe görev haritası. Zamanlı engel yalnız algılama deneyinde kullanılır.*

### Yürütme akışı

| Bileşen | Sorumluluk | Dosya |
|---|---|---|
| Senaryo | Harita, istasyonlar, duvarlar ve zamanlı engel | `src/scenario.py` |
| Kontrol ve kinematik | Ara nokta veya dönüş yayı, tekerlek ve poz hesabı | `src/simulator.py`, `src/robot.py` |
| Çevre denetimi | Süpürülen ayak izi ve görüş ışınları | `src/geometry.py`, `src/sensors.py` |
| Enerji | Hareket, sensör ve işlemci harcamaları, tepe tork, kalan bütçe | `src/energy.py` |
| Deney ve çıktı | 2B pencere, toplu deney, özet CSV ve Pareto | `simulation/` |

Her 0,05 s adımında bir aday hareket hesaplanır. Hız, 0,5 m/s² ivme sınırıyla artar ve robot her ara noktada ve istasyonda durabilecek şekilde $v \le \sqrt{2a\,d_{\text{kalan}}}$ ile yavaşlar. Çarpışma ve enerji denetimleri izin verirse poz ve görev durumu güncellenir. Zamanlı engel varsa görüş taraması güncellenen pozda ilk görünür isabeti kaydeder. Sabit engelde robot durur. Hareketli engelde robot yol verir ve engel bir saniye boyunca görülmeyince devam eder. Tkinter penceresi ve toplu deneyler aynı hareket motorunu kullanır.

<!-- pagebreak -->

## 2. Hareket mekanizmaları ve kinematik

Poz (x, y, θ) dünya koordinatlarındadır. Gövde ekseninde ileri hız vₓ, sola doğru hız vᵧ ve saat yönünün tersine açısal hız Ω olarak tanımlanır. Model, adım boyunca sabit hız kabul ederek doğrusal hareketi veya dönüş yayını analitik olarak bütünler [2, 3].

> dx/dt = vₓ cos θ − vᵧ sin θ
> dy/dt = vₓ sin θ + vᵧ cos θ
> dθ/dt = Ω

### Diferansiyel sürüş

Tekerlek yarıçapı r = 0,09 m, iz genişliği b = 0,42 m’dir. Sağ ve sol açısal hızların ortalaması ileri hareketi, farkı dönüşü belirler. Yanal hız sıfırdır. Eşit ve ters tekerlek hızlarıyla robot yerinde döner. Deneyde robot önce ara noktaya yönelir, ardından düz ilerler [2].

> vₓ = r(ωR + ωL)/2,  Ω = r(ωR − ωL)/b,  vᵧ = 0
> ωL = (vₓ − bΩ/2)/r,  ωR = (vₓ + bΩ/2)/r

### Ackermann sürüşü

Kinematik bisiklet modeli, ön ve arka tekerlek çiftlerini birer sanal tekerlekle temsil eder. Poz arka aksa bağlıdır. L = 0,24 m dingil mesafesi ve |δ| ≤ 15° sınırı yaklaşık 0,896 m minimum dönüş yarıçapı verir. Yay köşeye sığarsa robot ileri hareketle koridor merkez çizgilerine teğet 90° yay izler. Sığmazsa ve robot arka sensör taşıyorsa, köşede durup ileri-sol ve geri-sağ yaylarla çok noktalı dönüş yapar; her yayda duvara 0,02 m pay kalana kadar ilerler. Direksiyon 60°/s ile döner ve yön değişiminde robot durur. Arka sensör olmadan geri hareket yapılmaz. Art arda teslimatta Ackermann dönüş yolunu geri giderek kat eder; bunun için de arka sensör gerekir [3].

> vᵧ = 0,  Ω = vₓ tan δ / L,  Rmin = L / tan 15°

### Mecanum sürüşü

X düzenindeki dört tekerleğin yarıçapı 0,09 m’dir. Gövde merkezinden aksa ve tekerlek çizgisine uzaklıklar 0,15’er m, toplamları k = 0,30 m’dir. Aşağıda FL ön sol, FR ön sağ, RL arka sol ve RR arka sağ tekerlektir. Doğrudan modelde dört hızın toplamı ileri bileşeni, işaretli toplamları yanal ve açısal bileşenleri verir. Deneyde Ω = 0 tutulur ve gövde dönmeden yana kayar [2].

> rωFL = vₓ − vᵧ − kΩ      rωFR = vₓ + vᵧ + kΩ
> rωRL = vₓ + vᵧ − kΩ      rωRR = vₓ − vᵧ + kΩ
> vₓ = r(ωFL + ωFR + ωRL + ωRR)/4
> vᵧ = r(−ωFL + ωFR + ωRL − ωRR)/4
> Ω = r(−ωFL + ωFR − ωRL + ωRR)/(4k)

Diferansiyel ve Mecanum modelleri, 9 rad/s tekerlek sınırında tüm tekerlek komutlarını aynı katsayıyla ölçekler. Üç modelin yüksüz doğrusal hız üst sınırı 0,70 m/s, ivme sınırı 0,5 m/s²’dir.

<!-- pagebreak -->

## 3. Sensör yerleşimi ve görünürlük

Kaveti ve çalışma arkadaşları [9], algılayıcı sayısı ve konumunun etkisini SLAM doğruluğu üzerinden değerlendirir. Bizim görevimizde dört ayrık yerleşim, nominal kör açı ve zamanlı engeli ilk algılama süresi üzerinden karşılaştırılır. Nominal kör açı gövdeye göre sensör yönlerini özetler. Duvarların görüşü kesmesi ışın modelinde ayrıca hesaplanır.

Dört yerleşim denendi: yalnız ön, ön + arka, ön + sol + sağ ve dört yön. Her sensör gövde referansından 0,20 m ötede konumlanır. Sensör başına görüş açısı 90°, menzil 2,50 m, güç 1,50 W, kütle 0,30 kg ve fiyat 180 $ kabul edilir. Sensörleri işleyen bilgisayar 0,40 kg ve 120 $ olup 1 W taban ve sensör başına 0,5 W çeker.

| Yerleşim | Bakış yönleri | Sensör + işlemci gücü | Ek kütle | Kör açı | Geometrik etkisi |
|---|---|---:|---:|---:|---|
| Ön | 0° | 3,0 W | 0,70 kg | 270° | İleri geçit taranır. Yanda ve arkada kör alan kalır. |
| Ön + arka | 0°, 180° | 5,0 W | 1,00 kg | 180° | Geri hareket güvenle yapılabilir. |
| Ön + yan | 0°, +90°, −90° | 7,0 W | 1,30 kg | 90° | Yanal kapsama artar. Arka kör kalır. |
| Dört yön | 0°, ±90°, 180° | 9,0 W | 1,60 kg | 0° | Tüm yönler taranır. |

Sensör başına 1° aralıklı 91 ışın üretilir. Dünya koordinatlarına döndürülen ışın, en yakın duvar, engel veya harita sınırında kesilir. Görünür alan ışın uçlarından çizilir. Engel, en az bir ışının ilk isabeti olduğunda algılanır. Işın modeli, mesafe sensörlerinin haritaya göre modellenmesine dayanır [4]. Bu uygulamada gürültü, yansıma, kalibrasyon hatası ve iletişim gecikmesi hesaba katılmaz.

### Zamanlı engel deneyi

1,00 m koridorda diferansiyel robotla yapılan dört ayrı koşuda engel, çıkış kolunda 6,50. saniyede belirdi. Algılama anında robot durdu. Gecikme, engelin görünür olduğu ilk örneğin zamanı ile görünme zamanı arasındaki farktır. Ölçüm aralığı 0,05 s’dir.

| Yerleşim | İlk algılama | Gecikme | İlk gören |
|---|---:|---:|---|
| Ön | 10,15 s | 3,65 s | Ön |
| Ön + arka | 10,15 s | 3,65 s | Ön |
| Ön + yan | 8,00 s | 1,50 s | Sol |
| Dört yön | 8,00 s | 1,50 s | Sol |

Sol sensör köşenin çıkış kolunu gövde henüz dönmeden taradı ve engeli ön sensörden 2,15 s önce gördü. Ön sensör, gövdenin dönüşü sırasında engeli gördü. Arka sensör bu engel için katkı sağlamadı; katkısı geri manevrada ortaya çıkar. Sonuç bu engel konumu ve yörünge için geçerlidir. Yan sensörler sensör ve işlemciyle birlikte 4 W ek güç ister.

Kapsama karşılaştırması görsel görüş alanları ve bu iki algılama ölçümüyle sınırlıdır. Alan oranı gerekiyorsa görev için belirlenen serbest bölge örneklenebilir ve en az bir sensörün gördüğü hücrelerin oranı hesaplanabilir. Bu ölçü, farklı sensör yükseklikleri veya engel yerleşimleri için ayrı doğrulama gerektirir.

### Ek gösterim: T-kavşakta yol verme

1,00 m T-kavşakta, yalnız ön sensörlü diferansiyel robot yandan gelen aracı algılayamadan 9,95 s'de çarpışma sınırına ulaştı. Ön ve yan sensörlü robot aracı 8,05 s'de algıladı, yol verdi ve 25,00 s'de teslim etti. Bu hareketli engel karşılaştırması ve S-koridor gösterimi, tek köşedeki 540 koşuluk matristen ayrı yürütüldü.

<!-- pagebreak -->

## 4. Yük, enerji modeli ve aktüatör boyutlandırma

Gövde kütlesi 18 kg’dır. Enerji hesabında sensör ve işlemci kütleleri ile taşınan yük gövde kütlesine eklenir. Yük istasyonda alındıktan sonra hız sınırı √(18/(18 + m_yük)) katsayısıyla azalır. Diferansiyel modelin yerinde dönüş hızına da aynı katsayı uygulanır. Bu katsayı, yükle birlikte hareketin yavaşlamasını temsil eden bir simülasyon varsayımıdır.

### Adım başına tüketim

Sabit katsayılı yuvarlanma yaklaşımında düz zeminde direnç kuvveti Crr·m·g ile modellenir [5]. Bu projede Crr = 0,035 ve g = 9,81 m/s² alınır. Dönüş ve yanal harekete eklenen eşdeğer mesafeler model katsayılarıdır. d hareket mesafesi, dᵧ yanal mesafe büyüklüğü, |Δθ| açı değişimi, η sürüş verimi ve n açık sensör sayısıdır.

> d_eş = d + (λ − 1)dᵧ + kθ|Δθ|
> E_ivme = max(0, ½·m·(v₂² − v₁²))
> E_hareket = 6 W·Δt + (Crr·m·g·d_eş + E_ivme)/η
> E_sensör = n·1,50 W·Δt
> E_işlemci = (1 W + n·0,50 W)·Δt, n > 0 için. Sensörsüz koşuda 0 J.
> E_kalan = E_başlangıç − Σ(E_hareket + E_sensör + E_işlemci)

| Sürüş | Verim η | Dönüş kθ (m/rad) | Yanal çarpan λ |
|---|---:|---:|---:|
| Diferansiyel | 0,72 | 0,21 | 1,00 |
| Ackermann | 0,78 | 0,05 | 1,00 |
| Mecanum | 0,60 | 0,20 | 1,40 |

Enerji adım içinde joule, sonuçlarda Wh veya mWh olarak tutulur. 1 Wh = 3.600 J’dir. Kalan bütçe bir sonraki adıma yetmezse hareket uygulanmadan sonlandırılır. Bu nedenle az miktarda batarya bakiyesi kalabilir. Hareket kalemi 6 W sürüş elektroniği taban gücünü, sensör kalemi açık sensörlerin sabit gücünü, işlemci kalemi sensör verisini işleyen bilgisayarı içerir. Frenlemede enerji geri kazanılmaz.

### Aktüatör için ön boyutlandırma

Gerçek motor seçimi için tekerlek hızı, sürekli ve tepe torku, ivme ve görev döngüsü birlikte değerlendirilir [6]. Simülasyon her adımda çekiş kuvvetini F = (E_yuvarlanma + E_ivme)/d ile bulur ve tekerlek torkunu τ = F·r/(η·N_motor) olarak hesaplar. Diferansiyelde iki, Ackermann'da bir (arka aks), Mecanum'da dört tahrik motoru vardır. Koşunun en yüksek değeri tepe tork olarak kaydedilir.

| 120 mWh, ön + yan sensör | Diferansiyel | Ackermann | Mecanum |
|---|---:|---:|---:|
| 0 kg tepe tork | 1,01 N·m | 1,90 N·m | 0,70 N·m |
| 10 kg tepe tork | 1,52 N·m | 2,88 N·m | 1,06 N·m |
| 25 kg tepe tork | 2,30 N·m | 4,34 N·m | 1,61 N·m |

Tek tahrik motorlu Ackermann aynı yükte yaklaşık iki kat tork ister; Mecanum yükü dört motora böler. Bu değerler dişli kayıpları ve emniyet katsayısı eklenmeden önceki ön hesaptır. Simülasyon motor ısınmasını ve batarya gerilim eğrisini çözmez.

<!-- pagebreak -->

## 5. Deney protokolü ve 540 koşunun sonuçları

Üç sürüş modelinin tüm faktör düzeyleri tam faktöriyel olarak tarandı. Her birleşim bir kez çalıştırıldı. Simülasyon deterministiktir. Yüzdeler, seçilen test matrisindeki teslimat oranlarını gösterir. Koşular ortak başlangıç, istasyonlar, ayak izi ve adım süresini kullanır. Zamanlı engel kapalıdır. Böylece sensör düzeni, toplu deneyde görüş kararından bağımsız olarak enerji bütçesini etkiler.

| Faktör | Seviyeler |
|---|---|
| Sürüş | Diferansiyel, Ackermann, Mecanum |
| Koridor genişliği | 0,50 / 0,75 / 0,90 / 1,00 / 1,30 m |
| Yük | 0 / 10 / 25 kg |
| Sensör | Ön / ön + arka / ön + yan / dört yön |
| Kullanılabilir batarya | 100 / 120 / 150 mWh |

Başarı, yük alma olayı sonrasında teslim konumuna ulaşılmasıdır. Süre, mesafe, hareket, sensör ve işlemci enerjisi, toplam tüketim, kalan batarya, toplam kütle, tepe tork, platform maliyeti, kör açı ve yön değişimi sayısı kaydedildi. Başarısız koşularda bu değerler durma anına kadar olan yürütmeyi kapsar. Dairesel ayak izi ile temas, simülasyonda çarpışma denetimi tarafından reddedilir.

| Sürüş | Teslimat / 180 | Başarı | Başlangıçta sığmadı | Çarpışma sınırı | Bütçe yetersiz |
|---|---:|---:|---:|---:|---:|
| Diferansiyel | 108/180 | %60,00 | 36 | 0 | 36 |
| Ackermann | 76/180 | %42,22 | 36 | 36 | 32 |
| Mecanum | 88/180 | %48,89 | 36 | 0 | 56 |
| Toplam | 272/540 | %50,37 | 108 | 36 | 124 |

| Koridor | Diferansiyel | Ackermann | Mecanum |
|---|---:|---:|---:|
| 0,50 m | 0/36 | 0/36 | 0/36 |
| 0,75 m | 27/36 | 5/36 | 22/36 |
| 0,90 m | 27/36 | 9/36 | 22/36 |
| 1,00 m | 27/36 | 31/36 | 22/36 |
| 1,30 m | 27/36 | 31/36 | 22/36 |

0,50 m koridor, 0,56 m ayak izi çapından küçük olduğu için tüm tasarımları başlangıçta eler. 0,75 ve 0,90 m’de Ackermann’ın yayı köşeye sığmaz. Arka sensörsüz düzenler (ön, ön + yan) köşede durur; arka sensörlü düzenler geri manevrayla döner ve enerji yeterse teslim eder (0,75 m’de 5, 0,90 m’de 9 teslimat). 1,00 ve 1,30 m’de Ackermann diğer iki modelden daha çok teslimat tamamlar. En uzun koşu 28,70 s sürdü; hiçbir koşu 60 s zaman sınırına ulaşmadı.

<!-- pagebreak -->

## 6. Yük, sensör ve batarya etkileri

Aşağıdaki sayılar aynı faktör düzeyindeki koşuların toplamıdır. Koridorlar, sensör düzenleri ve batarya bütçeleri eşit ağırlıkla taranır. Sonuçların gerçek tesise genellenmesi için tesisin görev ve koridor dağılımıyla yeniden ağırlıklandırma gerekir.

| Faktör düzeyi | Diferansiyel | Ackermann | Mecanum |
|---|---:|---:|---:|
| 0 kg | 48/60 | 32/60 | 44/60 |
| 10 kg | 40/60 | 26/60 | 32/60 |
| 25 kg | 20/60 | 18/60 | 12/60 |
| Ön | 32/45 | 18/45 | 28/45 |
| Ön + arka | 28/45 | 26/45 | 24/45 |
| Ön + yan | 24/45 | 16/45 | 24/45 |
| Dört yön | 24/45 | 16/45 | 12/45 |
| 100 mWh | 24/60 | 17/60 | 16/60 |
| 120 mWh | 36/60 | 26/60 | 28/60 |
| 150 mWh | 48/60 | 33/60 | 44/60 |

Yük artışı, yuvarlanma ve hızlanma işini yükseltirken hız sınırını düşürür. Görev süresinin uzaması, sensörlerin, işlemcinin ve sürüş elektroniğinin daha uzun süre güç çekmesine yol açar. 100 mWh bütçede 57, 120 mWh’de 90 ve 150 mWh’de 125 teslimat gerçekleşti.

Ön düzen 78/135, ön + arka 78/135, ön + yan 64/135 ve dört yön 52/135 teslimat verdi. Zamanlı engel kapalıyken her ek sensör 2 W (sensör ve işlemci payı) ve 0,30 kg getirir. Ackermann için durum farklıdır: arka sensör 18 olan teslimatı 26’ya çıkarır, çünkü dar köşede geri manevrayı mümkün kılar. Sensör seçimi burada yalnız algılamayı değil hareket kabiliyetini de belirler.

### Görev yoğunluğu

Ayrı bir deneyde robot 10 kg yükle, 1 Wh bütçeyle en çok 20 tur yaptı; her turda yük alma istasyonuna döndü.

| Koridor · sensör | Diferansiyel | Ackermann | Mecanum |
|---|---:|---:|---:|
| 0,75 m · ön | 7 | 0 (köşede durdu) | 7 |
| 0,75 m · ön + arka | 6 | 5 (49 yön değişimi) | 6 |
| 1,00 m · ön | 7 | 1 (geri gidemedi) | 7 |
| 1,00 m · ön + arka | 6 | 8 | 6 |

Geniş koridorda arka sensörlü Ackermann yeniden yön almadan geri gittiği için tur başına daha az süre ve enerji harcar ve en çok teslimatı yapar. Dar koridorda her turdaki geri manevra bu üstünlüğü ortadan kaldırır.

### Kontrol ve maliyet açısından tasarım kararı

| Sürüş | Kontrol gereksinimi | Donanım ve maliyet etkisi |
|---|---|---|
| Diferansiyel | İki tekerleğin hız eşlemesi, dar yerde yerinde dönüş | İki tahrik kanalıyla basit yapı. Dönüş sıklığı ve zemin kayması enerji ve bakım yükünü etkileyebilir. |
| Ackermann | İleri hız ve direksiyon, eğrilik sınırına uygun rota | Direksiyon mekanizması ve kalibrasyon gerekir. Yeterli dönüş alanında kesintisiz ilerleme sağlar. |
| Mecanum | Dört tekerleğin eşgüdümü ve yanal komut | Dört tahrik kanalı ve makaralı tekerlekler. Yanal hareketin enerji ve bakım etkisi zemine bağlıdır. |

Platform maliyeti karşılaştırma için seçilen yuvarlak varsayımlarla hesaplandı: diferansiyel gövde 1200 $, Ackermann 1100 $, Mecanum 1900 $; sensör başına 180 $ ve işlemci 120 $. Bakım maliyeti ve fiziksel motor ölçümleri deney verisinde yer almaz.

<!-- pagebreak -->

## 7. Pareto analizi ve karar örnekleri

Her genişlik, yük ve batarya bütçesi üçlüsü için sürüş ve sensör bileşimleri karşılaştırıldı. Önce teslimat başarısı kısıt olarak uygulandı. Başarılı bir aday, başka bir aday hem en az onun kadar hızlı hem en az onun kadar az enerji tüketiyorsa ve en az bir ölçütte kesin üstünse baskılanır. Süre ve toplam enerji birlikte en aza indirilir [7]. Her panelde en çok on iki aday bulunduğundan doğrudan ikili karşılaştırma yeterlidir.

Toplam 45 panelin 34’ünde en az bir başarılı aday vardı. Bu panellerde 48 koşu süre–enerji Pareto sınırına girdi; hepsi ön sensörlüydü, çünkü engel kapalıyken ek sensörün yalnız bedeli görünür. Ortak tasarım için hedeflere platform maliyeti ve kör açı da eklendi. Bu dört hedefli karşılaştırmada 174 koşu sınırdadır: 48 ön, 52 ön + arka, 40 ön + yan ve 34 dört yön. Ek sensör maliyeti ve enerjiyi artırırken kör açıyı azaltır; hangisinin seçileceği görevin engel riskine bağlıdır.

### 120 mWh, yüksüz ve yalnız ön sensörle örnekler

| Koridor | Sürüş | Teslimat süresi | Toplam tüketim | Pareto |
|---|---|---:|---:|---|
| 0,75 m | Diferansiyel | 17,05 s | 70,05 mWh | Evet |
| 0,75 m | Mecanum | 16,15 s | 76,58 mWh | Evet |
| 1,00 m | Diferansiyel | 17,05 s | 70,05 mWh | Hayır |
| 1,00 m | Ackermann | 14,80 s | 61,16 mWh | Evet |
| 1,00 m | Mecanum | 16,15 s | 76,58 mWh | Hayır |

0,75 m’de Mecanum 0,90 s kazanırken 6,53 mWh daha fazla enerji kullanır. Yalnız ön sensörlü Ackermann bu görevde köşede durdu; arka sensörle 23,90 s ve 103,47 mWh’de teslim etti. 1,00 m’de Ackermann, diferansiyele göre 2,25 s ve 8,89 mWh kazandırarak bu koşuldaki diğer iki tasarımı baskılar. Sonuç, koridor genişliği değişince uygun platformun da değişebildiğini gösterir.

### Sonuç ve sınırlar

İncelenen koridorların tümü birlikte değerlendirildiğinde diferansiyel sürüş en çok teslimatı tamamladı. Sık dar dönüşler ve süre önceliğinde Mecanum’un yanal manevrası değerlendirilebilir. Koridor, Ackermann’ın dönüşüne izin verdiğinde veya görev art arda teslimat içerdiğinde arka sensörlü Ackermann süre ve enerji açısından avantaj sağlar; buna karşılık tek tahrik motoru en yüksek torku ister. Dinamik engel olasılığı yüksek bir görevde yan sensörün ölçülen erken algılama katkısı ve enerji maliyeti birlikte değerlendirilmelidir.

Çalışma düz zemin, ideal kinematik ve sabit ayak izi varsayımlarına dayanır. Tekerlek kayması, motor dinamiği, yüklü manevrada gövde biçimi, farklı hareketli engel senaryoları, planlanmış (açgözlü olmayan) geri manevra ve gerçek batarya davranışı ileri doğrulama konularıdır. Model verimleri donanım üzerinde kalibre edilmelidir.

Pareto grafiklerinin üç batarya sayfası [tam ölçekli grafik dosyasındadır](../results/batch_pareto.pdf).

![120 mWh bütçede süre ve enerji Pareto grafiği](figures/pareto_120mwh.png)

<!-- pagebreak -->

## 8. Yeniden üretme ve kaynaklar

Python 3.10 veya üzeri ile ölçümler çalıştırılabilir. Görsel simülasyon Tkinter, PDF grafik üretimi ReportLab kullanır. Komutlar proje kökünden yürütülür.

```powershell
python -m pip install -r requirements-plot.txt
python -m simulation --batch --output results/batch_comparison.csv --pareto results/batch_pareto.pdf
python -m simulation --compare-sensors --output results/sensor_comparison.csv
python -m simulation --compare-trips --output results/trip_comparison.csv
python -m unittest discover -s tests -v
```

| Depo yolu | İçerik |
|---|---|
| `README.md` | Proje kimliği, kurulum, deney komutları ve ilerleme günlüğü |
| `src/`, `simulation/`, `tests/` | Modeller, çalışan demo, toplu deney ve 55 otomatik test |
| `results/batch_comparison.csv` | 540 koşunun ölçümleri ve iki Pareto işareti |
| `results/batch_comparison_summary.csv` | Sürüş ve faktör düzeylerine göre başarı ve durma nedenleri |
| `results/sensor_comparison.csv` | Zamanlı engel deneyinin algılama zamanları |
| `results/trip_comparison.csv` | Görev yoğunluğu deneyi |
| `results/batch_pareto.pdf` | 100, 120 ve 150 mWh için vektör grafikler |

### Kaynakça

[1] Robot Tasarımı ve Uygulamaları 2026–2027 Grup Proje Kayıt Formu. Proje Kataloğu, konu 25, satır 28. GitHub Rehberi, satır 4–16. Ders içi çalışma kitabı.

[2] Lynch, K. M. ve Park, F. C. (2017). *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press. [Bölüm 13: Wheeled Mobile Robots](https://modernrobotics.northwestern.edu/chapters/chapter13/).

[3] Snider, J. M. (2009). *Automatic Steering Methods for Autonomous Automobile Path Tracking*. Carnegie Mellon University, CMU-RI-TR-09-08. [Bölüm 3.1: Kinematic Bicycle Model](https://publications.ri.cmu.edu/storage/publications/pub_files/2009/2/Automatic_Steering_Methods_for_Autonomous_Automobile_Path_Tracking.pdf#page=25).

[4] Thrun, S., Burgard, W. ve Fox, D. (2005). *Probabilistic Robotics*. MIT Press. [Bölüm 6.3: Beam Models of Range Finders](https://mitpress.mit.edu/9780262201629/probabilistic-robotics/).

[5] MathWorks. *Rolling Resistance*. [Sabit katsayı parametrelemesi](https://www.mathworks.com/help/sdl/ref/rollingresistance.html).

[6] Oriental Motor. *Motor Sizing Calculations*. [Yük torku, ivme torku ve hız](https://www.orientalmotor.com/technology/motor-sizing-calculations.html).

[7] Deb, K., Pratap, A., Agarwal, S. ve Meyarivan, T. (2002). A Fast and Elitist Multiobjective Genetic Algorithm: NSGA-II. *IEEE Transactions on Evolutionary Computation*, 6(2), 182–197. [Makale](https://doi.org/10.1109/4235.996017).

[8] Censi, A. (2017). A Class of Co-Design Problems With Cyclic Constraints and Their Solution. *IEEE Robotics and Automation Letters*, 2(1), 96–103. [Makale](https://doi.org/10.1109/LRA.2016.2535127).

[9] Kaveti, P., Giamou, M., Singh, H. ve Rosen, D. M. (2024). OASIS: Optimal Arrangements for Sensing in SLAM. *IEEE International Conference on Robotics and Automation (ICRA)*, 13818–13824. [Makale](https://doi.org/10.1109/ICRA57147.2024.10611644).

## Ek A. Pareto grafikleri

[100, 120 ve 150 mWh bütçelerin tam ölçekli grafikleri](../results/batch_pareto.pdf). Dolu işaretler baskılanmayan başarılı koşuları, boş işaretler diğer başarılı koşuları gösterir. Renk sürüş modelini, işaret biçimi sensör yerleşimini ayırır. PDF raporuna üç sayfa vektör olarak eklendi.
