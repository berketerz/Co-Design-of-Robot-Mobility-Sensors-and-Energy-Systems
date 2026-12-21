# Grup 4 · Sınıf sunumu

**Konu 25 · Yaklaşık 8 dakika + teknik soru-cevap**

Sunuma şu soruyla başlayın. **Bir robot düz koridora sığıyorsa köşeyi de dönebilir mi?** Sınıftan tahmin alın. Aynı Ackermann'ın koridorunu canlı olarak genişletin. Sonra dar koridoru geri getirip arka sensörün kararı nasıl değiştirdiğini gösterin.

## Konuşmacılar ve canlı akış

Bu görev dağılımı rapordaki dört üye için bir öneridir. İsimleri ekipteki gerçek katkılara göre takas edebilirsiniz. Sunum süresi ayrıca bildirildiyse akışı ona göre kısaltın.

| Süre | Konuşmacı | Anlatım ve ekranda yapılacak |
|---|---|---|
| 0:00–1:15 | **Yiğit Sağım** · Problem ve amaç | **0** ile açın, ardından [görev haritasını](figures/dar_kose.svg) gösterin. “Robot yükü alacak, 90° köşeyi geçecek ve sınırlı enerjiyle teslim edecek. Hangi tasarımı seçmemiz gerektiğini ölçmek istedik.” Üç sürüşü ve teslimat başarısı, süre, tüketim metriklerini tanıtın. |
| 1:15–3:15 | **Yağızhan Burak Yakar** · Teori ve canlı genişlik deneyi | “Diferansiyel yerinde dönebilir, Mecanum yana kayabilir. Ackermann için $R_{min}=L/\tan\delta_{max}$ yaklaşık 0,90 m.” Lynch–Park'ın tekerlekli robot kinematiğini ve Snider'ın bisiklet modelini anın. **1** ile üç robotu 0,75 m'de çalıştırın. Genişliği değiştirmeden önce sınıfa sorun. “Aynı Ackermann 1,00 m'de teslim eder mi?” Aşağıdaki adımlarla tek değişkeni oynatın. |
| 3:15–5:15 | **Mehmet Berke Terzi** · Yöntem, mimari ve sensör | [Rapordaki yürütme akışını](proje_raporu.md#1-problem-kapsam-ve-sistem-mimarisi) bir cümlede anlatın. “Her 0,05 s'de hareketi hesaplıyoruz, gövde çarpışmasını ve enerjiyi denetliyoruz, sensör ışınını en yakın engele kadar izliyoruz.” Işın tabanlı algılama için Thrun–Burgard–Fox'u anın. **6** öncesi “Arka sensör motoru değiştirmiyorsa teslimata nasıl yardım eder?” diye sorun. Ön sensörlü ve ön + arka sensörlü Ackermann'ı yan yana çalıştırın. |
| 5:15–8:00 | **Oğuzhan Malkoç** · Deney, sonuç ve sınırlar | **8** ile Pareto grafiğini açın. 5 genişlik × 3 yük × 4 sensör düzeni × 3 bütçe × 3 sürüş = **540 koşu**, **272 teslimat**. 120 mWh, 0,75 m, 0 kg, ön sensör panelinde iki noktayı karşılaştırın. **Ö** ile bitirin. “Dar koridorda hız önceliğiyle Mecanum, enerji önceliğiyle diferansiyel seçilebilir. Arka sensör geri manevrayı mümkün kılıyor. Enerji katsayılarını ve tepe torku gerçek bir araçta ölçüp doğrulamak sonraki adımımız.” |

### Etkileşim, ilk tahminden ölçüme

1. **1** ile 0,75 m dar köşeyi çalıştırın. Ackermann 8,90 s'de durduğunda kesikli ayak izi ve duvarı işaret edin. Gövde çapı 0,56 m, fakat dönüş yayı iç köşeyi kesiyor.
2. **Koşulları değiştir** düğmesine basın. Panel 1. sahnenin Ackermann ayarıyla açılır. Sınıftan tahmin aldıktan sonra yalnızca **0,75 → 1,00 m** yapın. **Uygula → Başlat**. Ackermann **14,80 s**'de teslim eder. Sürüş, yük ve batarya ayarları korunur.
3. **6** ile 0,75 m'ye dönün. Ön sensörlü Ackermann durur. Arka sensörlü Ackermann 4 yön değişimiyle **23,90 s**'de teslim eder. Sensör, robotun kullanabileceği manevrayı değiştirir. Direksiyon sınırı aynıdır.
4. **8**'de sınıfa “Bir saniyeye yakın kazanmak için ek enerji harcar mısınız?” diye sorun. Mecanum **16,15 s / 76,58 mWh**, diferansiyel **17,05 s / 70,05 mWh**. İkisi de aynı görevde Pareto sınırında.

**Süre 6 dakikaysa** dört konuşmacıyı koruyun. Açılışı 40 saniyeye indirin, canlı koşuları **2×** oynatın ve **1 → canlı değişiklik → 6 → 8** dışında sahne açmayın. **4** algılama gecikmesi, **5** enerji, **7** art arda teslimat sorusu gelirse hazır dursun.

### Teknik soru-cevapta görev paylaşımı

- **Yiğit:** 270 yerine neden 540 koşu var, hangi girdiler sabit, başarı ve süre nasıl tanımlandı?
- **Yağızhan:** Dingil mesafesi ve direksiyon sınırı dönüş yarıçapını nasıl belirler, diferansiyel ve Mecanum neden köşede farklı hareket eder?
- **Mehmet Berke:** Görüş ışınları, kör alan, arka sensörün geri manevrayı açması ve hareket/enerji denetiminin sırası.
- **Oğuzhan:** Batarya hesabı, Pareto baskınlığı, test sonuçları ve model sınırları. Her üye diğer üç başlığın birer cümlelik özetini de bilsin.

**Sunumdan önce** hocanın resmî takviminden haftayı ve grup listesini teyit edin. Sunum bilgisayarında komutu çalıştırıp **1 → Koşulları değiştir → 6 → 8** geçişini deneyin. İnternet bağlantısı olmasa da güncel [120 mWh Pareto görseli](figures/pareto_120mwh.png) ve [rapor](proje_raporu.md) yerelden açılabilir.

## Canlı demo

Proje klasöründe çalıştırın:

~~~powershell
python -m simulation --showcase
~~~

Sunum modu ilk ayarı hazır bekletir. Soldaki **Koşulları değiştir** düğmesi sürüş modeli, koridor genişliği, sensör düzeni, yük, batarya ve zamanlı engelin konumu ile çıkış zamanını düzenler. Enerji modeli açıkken **Gelişmiş enerji varsayımları** satırına tıklayınca taban güç (rapor: 6 W) ve sensör başına güç (rapor: 1,5 W) alanları açılır. Rapordan farklı bir değerle yapılan koşu başlıkta ve sonuç kartında turuncu “Rapor dışı varsayım” notuyla işaretlenir; 1–7 tuşları rapor varsayımına döner. Ondalık sayılar için virgül veya nokta kullanabilirsiniz. Engel koordinatlarında X soldan, Y alttan ölçülür. **Uygula** yeni koşuyu hazırlar. **Başlat** ile çalıştırın.

Pencere ekranı kaplayarak ve açılış ekranıyla başlar. **F11** tam ekrana geçer, **Esc** tam ekrandan çıkar. Pencere büyüdükçe yazılar da büyür. **0** açılış ekranını, **1–7** hazır senaryoları, **8** Pareto grafiğini, **9** sonuç haritasını, **Ö** özet ekranını açar. Aynı sayfalar kenar çubuğundaki düğmelerde de var. Yedi senaryonun hepsi karşılaştırma sahnesidir: robotlar küçük haritalarda yan yana aynı anda yola çıkar, her haritanın altında sonuç, sıra, süre, harcanan enerji ve kalan batarya yazar. Batarya çubuğunda mavi kısım hareketin, sarı kısım sensör ve işlemcinin harcadığı enerjidir. Pencere kısa kaldığında (projektör çözünürlüğü veya enerji satırları açıkken) senaryo düğmeleri tek satıra iner; 1280×720 ve 1024×768'de tüm ekranlar sığıyor. **Boşluk** yürütmeyi başlatır veya duraklatır, **R** mevcut ayarları koruyarak koşuyu başa alır. **1× → 2× → 4× → 0,5×** düğmesi yalnız ekrandaki yürütmeyi hızlandırır; 7. sahne için 4× önerilir. Ölçülen simülasyon süreleri aynı kalır.

Robot haritada sürüş tipine göre çizilir: diferansiyelde iki tekerlek, Ackermann'da dönen ön tekerlekler, Mecanum'da makaralı dört tekerlek. Çevresindeki kesikli daire, çarpışma denetiminde kullanılan 0,28 m yarıçaplı ayak izidir. Koşu bitince haritanın altında sonuç kartı çıkar: teslimat veya durma nedeni, süre, yol, varsa harcanan enerji, tepe tork, yön değişimi sayısı ya da algılama gecikmesi. Hazır bir senaryo değiştirilmeden bittiğinde **Ne görüyoruz?** notu o sahnenin dersini yazar: karşılaştırmalarda haritaların altında, tek robotlu sahnelerde haritanın sol üstündeki boş duvar bloğunda. Kartı ve kutuyu gizlemek için haritaya tıklayın. Aynı sürüş tipiyle yeni bir koşu başlatıldığında, biten önceki koşunun yolu soluk kesikli çizgiyle kalır; durduğu yer etiketlenir ve gösterge satırının sağında özeti yazar. **C** bu izi temizler. Pareto ve sonuç haritası her açılışta `results/batch_comparison.csv` dosyasından yeniden çizilir.

### Tüm hazır sahneler

Ana akışın dışında kalan sahneler, hoca ek bir karşılaştırma isterse kullanılabilir. Aşağıdaki süreler tüm sahneleri sırayla açan kısa turun referansıdır.

| Referans süre | Gösterilecek | Konuşma notu |
|---|---|---|
| 0:00–0:30 | **0** · Açılış ekranı: soru ve üç sürüş | “Aynı sanal tesiste hareket biçimi, sensör yerleşimi ve batarya bütçesini birlikte değerlendirdik.” |
| 0:30–1:10 | **1** · Dar koridor, üç sürüş birlikte | Üç robot 0,75 m koridorda aynı anda yola çıkıyor. Mecanum yana kayarak **16,15 s** ile birinci, diferansiyel yerinde dönerek **17,05 s** ile ikinci. Ackermann'ın dönüş yayı köşeye sığmıyor: **8,90 s**'de duruyor. “Peki koridor genişlerse?” |
| 1:10–1:45 | **2** · Geniş koridor, üç sürüş birlikte | 1,00 m'de kazanan değişiyor: Ackermann hem en hızlı (**14,80 s**) hem en az enerjiyi harcayan (**47,92 mWh**). “Yani cevap koridora bağlı.” |
| 1:45–2:20 | **3** · Ağır yük, üç sürüş birlikte | 2. sahnedeki **1,00 m** ve **120 mWh** koşulunda yükü **0 → 25 kg** çıkarıyoruz. Üç robot teslim ediyor. Ackermann **19,90 s** ve **79,33 mWh** ile en hızlı ve en az tüketen, ancak tek tahrik motoru **4,21 N·m** ile en yüksek tepe torku istiyor. **2×** ile hızlandırabilirsiniz. |
| 2:20–2:50 | **4** · Sensör yerleşimi | Engel **6,50 s**'de çıkıyor. Yan sensör **8,00 s**'de, tek ön sensör köşeyi dönünce **10,15 s**'de görüyor: **2,15 s** fark. Yeşil görüş alanına ve taralı kör bölgeye işaret edin. |
| 2:50–3:20 | **5** · Sensörün enerji bedeli | Aynı Mecanum, aynı 10 kg, 100 mWh: yalnız ön sensörle teslim ediyor (**18,30 s, 96,27 mWh**); yan sensörler ve işlemcisi 4 W daha çekiyor, batarya **15,60 s**'de bitiyor. “Erken algılama bedelsiz değil.” |
| 3:20–3:55 | **6** · Arka sensör, Ackermann | 0,75 m'de arka sensörsüz Ackermann geri gidemiyor, **8,90 s**'de duruyor. Arka sensörlü aynı robot **4** kez yön değiştirerek dönüyor ve **23,90 s**'de teslim ediyor. “Sensör seçimi hareket kabiliyetini de değiştiriyor: ortak tasarım bu.” |
| 3:55–4:35 | **7** · Görev yoğunluğu, iki teslimat | **4×** hızla oynatın. Ackermann dönüşte geri gidiyor, yeniden yön almadığı için öne geçiyor (**42,85 s**); Mecanum **47,35 s**, diferansiyel **54,40 s**. 1 Wh ile Ackermann 8, diğerleri 6 teslimat yapıyor (README tablosu). |
| 4:35–5:05 | **8** · Pareto grafiği | 540 koşunun 272'si teslimatla bitti. 0,75 m ve 0 kg panelinde diferansiyel **17,05 s / 70,05 mWh**, Mecanum **16,15 s / 76,58 mWh**; ikisi de dolu işaretle sınırda. Kare işaretli turuncu nokta, arka sensörlü Ackermann'ın geri manevrayla yaptığı teslimat. |
| 5:05–5:30 | **9** · Sonuç haritası | 120 mWh'deki 180 koşu tek tabloda. Çerçeveli hücreler en hızlı teslimatı gösterir: 0,75 ve 0,9 m'de Mecanum, 1 m ve üstünde Ackermann. Ackermann dar köşede yalnız arka sensörlü düzenlerle teslim edebiliyor. “Tek bir satır her sütunda yeşil değil.” |
| 5:30–6:00 | **Ö** · Özet ekranı; sorular boyunca ekranda kalsın | “Dar köşede hareket serbestliği, geniş köşede süre ve enerji, ağır yükte verim ve tork, çok turda geri gidebilmek farklı robotları öne çıkarıyor. Süre, enerji, maliyet ve kör açıyı birlikte sayınca 174 tasarım sınırda kalıyor.” |

## Soru gelirse

- **Ackermann neden durdu?** Direksiyon ±15° ile sınırlı; en küçük dönüş yarıçapı 0,90 m. Sensörsüz veya yalnız ön sensörlü robot geri gitmeyi güvenli bulmuyor, yay köşeye sığmayınca duruyor. 6. sahne aynı robotun arka sensörle geri manevra yaptığını gösteriyor.
- **Geri manevra neden bu kadar uzun?** İleri-sol ve geri-sağ yaylar açgözlü seçiliyor, her yön değişiminde robot duruyor ve direksiyonu 60°/s ile çeviriyor. Daha iyi planlanmış bir manevra daha kısa sürebilir.
- **Tepe tork neyi gösteriyor?** Yuvarlanma ve 0,5 m/s² hızlanma kuvvetinin tahrik motorlarına bölünmüş hâli. Ackermann tek arka motorla, diferansiyel iki, Mecanum dört motorla çekiyor; aynı yükte motor seçimi buna göre değişir.
- **Neden bir robotu genel kazanan ilan etmediniz?** Dar koridorda Mecanum daha hızlı, diferansiyel daha az enerji harcıyor. Geniş köşede Ackermann süre ve enerji açısından öne çıkıyor. Ağır yük onu en yüksek tepe tork isteyen tasarım yapıyor. Bu sonuçlar seçilen koşullara bağlı.
- **Ackermann'ı tek başına ve canlı genişlik değişimiyle görebilir miyiz?** **Koşulları değiştir** → sürüş Ackermann, genişlik 0,75, sensör kapalı → çalıştırın; ardından genişliği 1,00 yapıp yeniden çalıştırın. Aynı robot **14,80 s**'de teslim ediyor; 0,75 m koşusunun durduğu yer “Önceki · durdu 8,90 s” etiketiyle haritada kalıyor.
- **Yan sensörler neden süre–enerji Pareto'sunda öne çıkmıyor?** Toplu deneyde zamanlı engel kapalı; ek sensörün yalnız bedeli görünüyor. Maliyet ve kör açıyı da hedef sayan `pareto_codesign` sütununda ek sensörlü tasarımlar da sınırda.
- **Sensörler daha az güç çekseydi?** **5**'i seçin, **Koşulları değiştir** (ön + yan sensörlü Mecanum ile açılır) → **Gelişmiş enerji varsayımları** → sensör başına gücü 0,5 W yapıp çalıştırın: tek başına yetmiyor, batarya 17,65 s'de bitiyor. Taban gücü de 5 W yapınca teslim ediyor (18,30 s). Sonucun rapor varsayımı dışında olduğunu not edin.
- **100 / 120 mWh gerçek robot bataryası mı?** Koşuya ayrılan kullanılabilir simülasyon bütçesi. Sürüş verimleri, enerji katsayıları ve fiyatlar model varsayımları.
- **Fiyatlar nereden?** Karşılaştırma için seçilmiş yuvarlak varsayımlar: gövde 1100–1900 $, sensör 180 $, işlemci 120 $.

## Canlı demo açılmazsa

[Deney koşulları paneli](figures/sunum_kosullar.png) · [Mecanum yanal geçiş ekranı](figures/sunum_mecanum.png) · [Sol sensörün engeli algıladığı ekran](figures/sunum_sensor.png)

[Güncel 120 mWh Pareto görseli](figures/pareto_120mwh.png) · [Üç batarya bütçesinin PDF grafikleri](../results/batch_pareto.pdf) · [Proje raporu (PDF)](grup_04_proje_raporu.pdf) · [Proje raporu (Markdown)](proje_raporu.md)

Yedek ekran görüntüleri ilk modelden kalmadır; süre ve enerji değerleri güncel sonuçlardan farklıdır.
