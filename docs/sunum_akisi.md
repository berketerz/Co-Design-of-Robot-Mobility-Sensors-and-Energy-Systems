# Grup 4 · Sınıf sunumu

**Konu 25 · Yaklaşık 8 dakika + teknik soru-cevap**

Sunuma şu soruyla başlayın. **Bir robot düz koridora sığıyorsa köşeyi de dönebilir mi?** Sınıftan tahmin alın ve aynı Ackermann'ın koridorunu canlı olarak genişletin. Ardından T-kavşakta yan görüşün yol vermeyi, dar köşede arka görüşün geri manevrayı nasıl mümkün kıldığını gösterin.

## Konuşmacılar ve canlı akış

| Hedef süre | Konuşmacı | Ekranlar | Ana konu |
|---|---|---|---|
| 0:00–2:15 | **Oğuzhan Malkoç** | **0 → 1 → 2** | Problem, sürüş kinematiği ve canlı genişlik deneyi |
| 2:15–4:15 | **Yiğit Sağım** | **3 → 4** | Simülasyon mimarisi, ağır yük ve T-kavşakta yol verme |
| 4:15–6:15 | **Yağızhan Burak Yakar** | **5 → 6 → 7** | Sensör tüketimi, geri manevra ve boş dönüş |
| 6:15–8:00 | **Mehmet Berke Terzi** | **8 → 9 → Ö** | Toplu deney, karşılaştırmalı analiz, sonuç ve sınırlar |

### Oğuzhan · 0–2

- **0 · Açılış.** “Robot yükü alıp bir köşeyi geçerek sınırlı enerjiyle teslim edecek. Koridora, yüke ve çevreye göre hangi sürüşü, sensörü ve bataryayı seçmeliyiz?” Başarıyı teslim noktasına ulaşmakla ölçtüğümüzü, ayrıca süreyi ve tüketimi karşılaştırdığımızı söyle.
- **1 · Dar koridor.** 0,75 m'de üç robotu **2×** başlat. Diferansiyelin yerinde döndüğünü, Mecanum'un yana kaydığını ve Ackermann'ın bir yay izlediğini göster. Ackermann **8,90 s**'de durunca iç köşeyi işaret et. $R_{min}=L/\tan\delta_{max}$ yaklaşık **0,90 m**. Lynch–Park'ın tekerlekli robot kinematiğini ve Snider'ın bisiklet modelini an.
- **2 · Geniş koridor.** “Aynı Ackermann koridoru 1,00 m yapınca teslim eder mi?” Tahmini aldıktan sonra **1** açıkken **Koşulları değiştir → 1,00 m → Uygula → Başlat**. Canlı koşuda yalnız genişliği değiştir. Ardından **2**'yi açıp üç robotu birlikte göster. Üçü de teslim eder ve Ackermann **14,80 s** ile en hızlıdır.

**Yiğit'e geçiş.** “Yüksüzken geniş köşede üçü de teslim etti. Aynı bataryayla 25 kilo taşımalarını istersek ne olur?”

### Yiğit · 3–4

- **3 · Ağır yük.** Üç robotu **2×** başlat. **1,00 m**, **120 mWh** ve ön + yan sensörler sabit, yük **0 → 25 kg**. Koşu sürerken yöntemi anlat. “Simülasyon her 0,05 saniyede bir aday hareket hesaplıyor, çarpışma ve enerji denetiminden geçiriyor. Canlı demo ve toplu deneyler aynı motoru kullanıyor.” Önce Mecanum, ardından diferansiyel batarya sınırında durur. Ackermann **19,90 s**'de **0,42 mWh** payla teslim eder, fakat **4,34 N·m** ile en yüksek tepe torkunu ister. [Raporun sistem mimarisi](proje_raporu.md#1-problem-kapsam-ve-sistem-mimarisi)
- **4 · T-kavşak.** “Sağdan gelen aracı hangi düzen görür?” **4** doğrudan T-kavşakta açılır. Thrun–Burgard–Fox'tan aldığımız ışın tabanlı algılama fikrini belirt ve görüş alanlarını göster. Araç **6,00 s**'de çıkar. Yalnız ön sensörlü robota **9,95 s**'de çarpar. Yan sensörlü robot **8,05 s**'de algılar, yol verir ve **25,00 s**'de teslim eder.

**Yağızhan'a geçiş.** “Yandan görebilmek çarpışmayı önledi. Peki bu sensörlerin enerjiye ve manevraya etkisi ne?”

### Yağızhan · 5–7

- **5 · Sensörün enerji bedeli.** Aynı Mecanum, **10 kg** yük ve **100 mWh** bütçeyle iki sensör düzeninde çalışır. Ön + yan düzeni sensör ve işlemci için **4 W** ek güç çeker. Yalnız ön sensörlü koşu **18,30 s**'de teslim ederken ön + yan sensörlü koşu **15,60 s**'de batarya sınırına gelir.
- **6 · Arka sensör ve geri manevra.** 0,75 m'de ön sensörlü Ackermann köşede durur. Ön + arka sensörlü aynı robot **4** yön değişimiyle geri manevra yapar ve **23,90 s**'de teslim eder. Direksiyon sınırı aynıdır. Arka görüş simülasyonda geri hareketi mümkün kılar.
- **7 · İlk teslimattan sonra boş dönüş.** “İkinci yükü almak için kim daha hızlı geri döner?” **8×** kullan ve **Boş dönüş** satırına işaret et. Üçü de iki teslimatı bitirir. Ackermann arka görüşle U dönüşü yapmadan geri sürer. Boş dönüşü **11,65 s**, Mecanum'un **13,45 s**, diferansiyelin **16,10 s** sürer.

**Berke'ye geçiş.** “Bu örneklerde koşul değişince avantaj da değişti. Şimdi toplu deneyde hangi seçeneklerin öne çıktığına bakalım.”

### Berke · 8–9–Ö

- **8 · Pareto grafiği.** 3 sürüş × 5 genişlik × 3 yük × 4 sensör düzeni × 3 batarya bütçesiyle **540 koşu**, **272 teslimat**. **120 mWh, 0,75 m, 0 kg, ön sensör** koşulunu işaret et. Mecanum **16,15 s / 76,58 mWh**, diferansiyel **17,05 s / 70,05 mWh**. “Yaklaşık bir saniye kazanmak için ek enerji harcar mıydınız?” İki nokta da sınırda, çünkü biri daha hızlı, diğeri daha az tüketiyor.
- **9 · Sonuç haritası.** **120 mWh** bütçeyle yapılan **180 koşudan 90'ının** teslimatla bittiğini göster. Örnek olarak yüksüz koşuda **0,75 m** ile **1,00 m** sütunlarını karşılaştır. Hücredeki sayı teslimat süresini, çerçeve sütundaki en hızlı teslimatı gösteriyor. Dar köşede Ackermann'ın arka görüşle geri manevra yaptığını hatırlat.
- **Ö · Kapanış.** Aşağıdaki kısa kapanışla tasarım seçimini bağla. Ardından geliştirme önerisini ver. “Aynı rotayı gerçek bir robotta çalıştırıp enerji tüketimi ve tepe tork tahminimizi ölçerek doğrulamak istiyoruz.”

> Tek bir en iyi robot yok. Dar köşede yerinde dönmek yeterliyse diferansiyel, yana kaymak gerekiyorsa Mecanum seçeriz. Dönüşe alan varsa Ackermann durup yeniden yön almadan ilerleyebilir. Projenin ana fikri, sürüşü, sensörleri ve bataryayı göreve göre birlikte seçmek.

**Süre 6 dakikaysa** görev dağılımını ve tuş sırasını koruyun. **1**'deki tahminden sonra canlı düzenleme yerine doğrudan **2**'ye geçin. Karşılaştırmaları **4×**, **7**'yi **8×** oynatın. Her ekranda tek bir çıkarım söyleyin ve **8**'de yalnız iki Pareto noktasını, **9**'da yalnız genişlik değişimini işaret edin.

### Teknik soru-cevapta görev paylaşımı

- **Oğuzhan** · Üç sürüşün kinematiği, dingil mesafesi, direksiyon sınırı ve genişlik deneyi.
- **Yiğit** · Simülasyonun adım sırası, tepe tork, görüş ışınları ve hareketli engele yol verme.
- **Yağızhan** · Sensör ve işlemci tüketimi, batarya sınırı, geri manevra ve boş dönüş ölçümü.
- **Berke** · 540 koşunun tasarımı, başarı ve süre tanımı, Pareto baskınlığı ve gerçek robotta doğrulama.

**Sunumdan önce** hocanın resmî takviminden haftayı ve grup listesini teyit edin. Sunum bilgisayarında dört konuşmacıyla **0 → 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8 → 9 → Ö** sırasını prova edin. [120 mWh Pareto görseli](figures/pareto_120mwh.png) ve [rapor](proje_raporu.md) çevrimdışı açılabilir.

## Canlı demo

Proje klasöründe çalıştırın:

~~~powershell
python -m simulation --showcase
~~~

Sunum modu ilk ayarı hazır bekletir. Soldaki **Koşulları değiştir** düğmesi sürüş modeli, koridor genişliği, sensör düzeni, yük, batarya ve zamanlı engelin konumu ile çıkış zamanını düzenler. Enerji modeli açıkken **Gelişmiş enerji varsayımları** satırına tıklayınca taban güç (rapor: 6 W) ve sensör başına güç (rapor: 1,5 W) alanları açılır. Rapordan farklı bir değerle yapılan koşu başlıkta ve sonuç kartında turuncu “Rapor dışı varsayım” notuyla işaretlenir; 1–7 tuşları rapor varsayımına döner. Ondalık sayılar için virgül veya nokta kullanabilirsiniz. Engel koordinatlarında X soldan, Y alttan ölçülür. **Uygula** yeni koşuyu hazırlar. **Başlat** ile çalıştırın.

Pencere ekranı kaplayarak ve açılış ekranıyla başlar. **F11** tam ekrana geçer, **Esc** tam ekrandan çıkar. **0** açılış ekranını, **1–7** hazır senaryoları, **8** Pareto grafiğini, **9** sonuç haritasını, **Ö** özet ekranını açar. Soldaki **Koridor ve yük (1–3)**, **Sensörler ve manevra (4–6)** ve **Art arda teslimat (7)** başlıklarına tıklayarak grupları açıp kapatabilirsiniz. Sayı tuşları ilgili grubu da açar. Her hazır sahne kendi sunum haritasını yükler. **4** T-kavşakta, diğer sahneler dar köşe haritasında başlar. **H** ile açık sahnede haritayı değiştirebilirsiniz.

Yedi sahnede de robotlar yan yana aynı anda yola çıkar. Her haritanın altında sonuç, süre ve varsa enerji tüketimi ile kalan batarya görünür. Batarya çubuğunda mavi kısım hareketin, sarı kısım sensör ve işlemcinin harcadığı enerjidir. **Boşluk** başlatır veya duraklatır. **R** mevcut ayarlarla koşuyu başa alır. **1× → 2× → 4× → 8× → 0,5×** düğmesi ekrandaki oynatma hızını değiştirir. 7. sahne için **8×** kullanabilirsiniz. Ölçülen simülasyon süreleri aynı kalır.

Robot haritada sürüş tipine göre çizilir: diferansiyelde iki tekerlek, Ackermann'da dönen ön tekerlekler, Mecanum'da makaralı dört tekerlek. Çevresindeki kesikli daire, çarpışma denetiminde kullanılan 0,28 m yarıçaplı ayak izidir. Koşu bitince haritanın altında sonuç kartı çıkar: teslimat veya durma nedeni, süre, yol, varsa harcanan enerji, tepe tork, yön değişimi sayısı ya da algılama gecikmesi. Hazır bir senaryo değiştirilmeden bittiğinde **Ne görüyoruz?** notu o sahnenin dersini yazar: karşılaştırmalarda haritaların altında, tek robotlu sahnelerde haritanın sol üstündeki boş duvar bloğunda. Kartı ve kutuyu gizlemek için haritaya tıklayın. Aynı sürüş tipiyle yeni bir koşu başlatıldığında, biten önceki koşunun yolu soluk kesikli çizgiyle kalır; durduğu yer etiketlenir ve gösterge satırının sağında özeti yazar. **C** bu izi temizler. Pareto ve sonuç haritası her açılışta `results/batch_comparison.csv` dosyasından yeniden çizilir.

## Soru gelirse

- **Ackermann neden durdu?** Direksiyon ±15° ile sınırlı; en küçük dönüş yarıçapı 0,90 m. Sensörsüz veya yalnız ön sensörlü robot geri gitmeyi güvenli bulmuyor, yay köşeye sığmayınca duruyor. 6. sahne aynı robotun arka sensörle geri manevra yaptığını gösteriyor.
- **Geri manevra neden bu kadar uzun?** İleri-sol ve geri-sağ yaylar açgözlü seçiliyor, her yön değişiminde robot duruyor ve direksiyonu 60°/s ile çeviriyor. Daha iyi planlanmış bir manevra daha kısa sürebilir.
- **Tepe tork neyi gösteriyor?** Yuvarlanma ve 0,5 m/s² hızlanma kuvvetinin tahrik motorlarına bölünmüş hâli. Ackermann tek arka motorla, diferansiyel iki, Mecanum dört motorla çekiyor; aynı yükte motor seçimi buna göre değişir.
- **Neden bir robotu genel kazanan ilan etmediniz?** Dar koridorda Mecanum daha hızlı, diferansiyel daha az enerji harcıyor. Geniş köşede Ackermann süre ve enerji açısından öne çıkıyor. Ağır yük onu en yüksek tepe tork isteyen tasarım yapıyor. Bu sonuçlar seçilen koşullara bağlı.
- **Ackermann'ı tek başına ve canlı genişlik değişimiyle görebilir miyiz?** **1** → **Koşulları değiştir** → Ackermann ayarıyla çalıştırın. Ardından yalnız genişliği 1,00 m yapıp yeniden çalıştırın. Aynı robot **14,80 s**'de teslim ediyor ve 0,75 m koşusunun durduğu yer haritada etiketleniyor.
- **Yan sensörler neden süre–enerji Pareto'sunda öne çıkmıyor?** Toplu deneyde zamanlı engel kapalı; ek sensörün yalnız bedeli görünüyor. Maliyet ve kör açıyı da hedef sayan `pareto_codesign` sütununda ek sensörlü tasarımlar da sınırda.
- **Sensörler daha az güç çekseydi?** **5**'i seçin, **Koşulları değiştir** (ön + yan sensörlü Mecanum ile açılır) → **Gelişmiş enerji varsayımları** → sensör başına gücü 0,5 W yapıp çalıştırın: tek başına yetmiyor, batarya 17,65 s'de bitiyor. Taban gücü de 5 W yapınca teslim ediyor (18,30 s). Sonucun rapor varsayımı dışında olduğunu not edin.
- **100 / 120 mWh gerçek robot bataryası mı?** Koşuya ayrılan kullanılabilir simülasyon bütçesi. Sürüş verimleri, enerji katsayıları ve fiyatlar model varsayımları.
- **Fiyatlar nereden?** Karşılaştırma için seçilmiş yuvarlak varsayımlar: gövde 1100–1900 $, sensör 180 $, işlemci 120 $.

## Canlı demo açılmazsa

[Deney koşulları paneli](figures/sunum_kosullar.png) · [Mecanum yanal geçiş ekranı](figures/sunum_mecanum.png) · [Sol sensörün engeli algıladığı ekran](figures/sunum_sensor.png)

[Güncel 120 mWh Pareto görseli](figures/pareto_120mwh.png) · [Üç batarya bütçesinin PDF grafikleri](../results/batch_pareto.pdf) · [Proje raporu (PDF)](grup_04_proje_raporu.pdf) · [Proje raporu (Markdown)](proje_raporu.md)

Yedek ekran görüntüleri ilk modelden kalmadır; süre ve enerji değerleri güncel sonuçlardan farklıdır.
